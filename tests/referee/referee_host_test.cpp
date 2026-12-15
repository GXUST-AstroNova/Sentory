// Host-side regression tests for the Referee protocol and RefereeService.
//
// Build/run from the repository root (MinGW g++ or any C++20 host compiler):
//   g++ -std=c++20 -O2 -Wall -Wextra -I tests/referee/host_stubs
//       -I Service/Referee tests/referee/referee_host_test.cpp
//       Service/Referee/referee_protocol.cpp Service/Referee/referee_service.cpp
//       -o build/referee-host/referee_host_test.exe
//   build/referee_host_test.exe
//
// The host stubs implement only the HAL/uBSP surface consumed by
// RefereeService; they are never part of the firmware build.

#include "referee_protocol.hpp"
#include "referee_service.hpp"
#include "uart_bsp.h"

#include <algorithm>
#include <array>
#include <cstdint>
#include <iostream>
#include <span>
#include <string_view>
#include <vector>

UART_HandleTypeDef huart8;
UART_HandleTypeDef huart9;

namespace {

std::uint32_t g_tick = 0U;
uart_bsp::Port g_port{};
bool g_port_valid = false;
std::uint8_t* g_rx_buffer = nullptr;
std::uint16_t g_rx_size = 0U;
int g_rx_arm_result = HAL_OK;
int g_tx_result = HAL_OK;
int g_abort_tx_count = 0;
int g_abort_rx_count = 0;
int g_rx_arm_attempts = 0;
std::vector<std::vector<std::uint8_t>> g_tx_frames;

int g_pass = 0;
int g_fail = 0;

void check(bool condition, std::string_view what) {
    if (condition) {
        ++g_pass;
    } else {
        ++g_fail;
        std::cerr << "FAIL: " << what << '\n';
    }
}

void resetStubs() {
    g_tick = 0U;
    g_port = uart_bsp::Port{};
    g_port_valid = false;
    g_rx_buffer = nullptr;
    g_rx_size = 0U;
    g_rx_arm_result = HAL_OK;
    g_tx_result = HAL_OK;
    g_abort_tx_count = 0;
    g_abort_rx_count = 0;
    g_rx_arm_attempts = 0;
    g_tx_frames.clear();
    huart8 = UART_HandleTypeDef{};
    huart8.Init.BaudRate = 115200U;
    huart8.hdmarx = reinterpret_cast<void*>(0x1);
    huart8.hdmatx = reinterpret_cast<void*>(0x2);
    huart9 = UART_HandleTypeDef{};
    huart9.Init.BaudRate = 921600U;
    huart9.hdmarx = reinterpret_cast<void*>(0x3);
    huart9.hdmatx = reinterpret_cast<void*>(0x4);
}

std::uint8_t refCrc8(std::span<const std::uint8_t> bytes) {
    std::uint8_t crc = 0xFFU;
    for (const auto byte : bytes) {
        crc = static_cast<std::uint8_t>(crc ^ byte);
        for (unsigned bit = 0; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U ? static_cast<std::uint8_t>((crc >> 1U) ^ 0x8CU)
                                   : static_cast<std::uint8_t>(crc >> 1U);
        }
    }
    return crc;
}

std::uint16_t refCrc16(std::span<const std::uint8_t> bytes) {
    std::uint16_t crc = 0xFFFFU;
    for (const auto byte : bytes) {
        crc = static_cast<std::uint16_t>(crc ^ byte);
        for (unsigned bit = 0; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U ? static_cast<std::uint16_t>((crc >> 1U) ^ 0x8408U)
                                   : static_cast<std::uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

std::uint16_t refCrc16CcittFalse(std::span<const std::uint8_t> bytes) {
    std::uint16_t crc = 0xFFFFU;
    for (const auto byte : bytes) {
        crc ^= static_cast<std::uint16_t>(static_cast<std::uint16_t>(byte) << 8U);
        for (unsigned bit = 0; bit < 8U; ++bit) {
            crc = (crc & 0x8000U) != 0U
                ? static_cast<std::uint16_t>((crc << 1U) ^ 0x1021U)
                : static_cast<std::uint16_t>(crc << 1U);
        }
    }
    return crc;
}

void appendU16(std::vector<std::uint8_t>& out, std::uint16_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
}

void appendU32(std::vector<std::uint8_t>& out, std::uint32_t value) {
    out.push_back(static_cast<std::uint8_t>(value & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 8U) & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 16U) & 0xFFU));
    out.push_back(static_cast<std::uint8_t>((value >> 24U) & 0xFFU));
}

std::vector<std::uint8_t> makeRefFrame(std::uint16_t cmd_id, std::uint8_t sequence,
                                       std::span<const std::uint8_t> data) {
    std::vector<std::uint8_t> frame;
    frame.reserve(9U + data.size());
    frame.push_back(0xA5U);
    appendU16(frame, static_cast<std::uint16_t>(data.size()));
    frame.push_back(sequence);
    frame.push_back(refCrc8(std::span<const std::uint8_t>(frame).first(4U)));
    appendU16(frame, cmd_id);
    frame.insert(frame.end(), data.begin(), data.end());
    const auto crc = refCrc16(frame);
    appendU16(frame, crc);
    return frame;
}

void setBits(std::array<std::uint8_t, 21>& frame, std::size_t bit_offset,
             unsigned width, std::uint32_t value) {
    for (unsigned i = 0; i < width; ++i) {
        if (((value >> i) & 1U) != 0U) {
            const std::size_t bit = bit_offset + i;
            frame[bit / 8U] = static_cast<std::uint8_t>(frame[bit / 8U] |
                                                        (1U << (bit % 8U)));
        }
    }
}

struct RemoteFields {
    unsigned ch0{}, ch1{}, ch2{}, ch3{}, wheel{};
    unsigned switch_pos{}, pause{}, left_fn{}, right_fn{}, trigger{};
    int mouse_x{}, mouse_y{}, mouse_z{};
    unsigned mouse_left{}, mouse_right{}, mouse_mid{};
    unsigned keyboard{};
};

std::array<std::uint8_t, 21> makeVtmFrame(const RemoteFields& f) {
    std::array<std::uint8_t, 21> frame{};
    setBits(frame, 0U, 8U, 0xA9U);
    setBits(frame, 8U, 8U, 0x53U);
    setBits(frame, 16U, 11U, f.ch0);
    setBits(frame, 27U, 11U, f.ch1);
    setBits(frame, 38U, 11U, f.ch2);
    setBits(frame, 49U, 11U, f.ch3);
    setBits(frame, 60U, 2U, f.switch_pos);
    setBits(frame, 62U, 1U, f.pause);
    setBits(frame, 63U, 1U, f.left_fn);
    setBits(frame, 64U, 1U, f.right_fn);
    setBits(frame, 65U, 11U, f.wheel);
    setBits(frame, 76U, 1U, f.trigger);
    setBits(frame, 80U, 16U, static_cast<std::uint16_t>(f.mouse_x));
    setBits(frame, 96U, 16U, static_cast<std::uint16_t>(f.mouse_y));
    setBits(frame, 112U, 16U, static_cast<std::uint16_t>(f.mouse_z));
    setBits(frame, 128U, 2U, f.mouse_left);
    setBits(frame, 130U, 2U, f.mouse_right);
    setBits(frame, 132U, 2U, f.mouse_mid);
    setBits(frame, 136U, 16U, f.keyboard);
    setBits(frame, 152U, 16U, refCrc16CcittFalse(
        std::span<const std::uint8_t>(frame).first(19U)));
    return frame;
}

struct CapturedFrame {
    std::uint16_t cmd_id{};
    std::uint8_t sequence{};
    std::vector<std::uint8_t> data;
    bool crc_ok{};
    bool header_ok{};
};

CapturedFrame parseCaptured(const std::vector<std::uint8_t>& frame) {
    CapturedFrame out{};
    if (frame.size() < 9U) return out;
    out.header_ok = frame[0] == 0xA5U &&
                    refCrc8(std::span<const std::uint8_t>(frame).first(4U)) == frame[4] &&
                    static_cast<std::size_t>(frame[1] | (frame[2] << 8U)) + 9U == frame.size();
    out.sequence = frame[3];
    out.cmd_id = static_cast<std::uint16_t>(frame[5] | (frame[6] << 8U));
    out.data.assign(frame.begin() + 7, frame.end() - 2);
    const auto expected = refCrc16(std::span<const std::uint8_t>(frame).first(frame.size() - 2U));
    const auto received = static_cast<std::uint16_t>(frame[frame.size() - 2U] |
                                                     (frame[frame.size() - 1U] << 8U));
    out.crc_ok = expected == received;
    return out;
}

void simulateRx(std::span<const std::uint8_t> bytes, UART_HandleTypeDef* uart) {
    check(g_rx_buffer != nullptr, "RX DMA buffer captured");
    if (g_rx_buffer == nullptr || bytes.size() > g_rx_size) return;
    std::copy(bytes.begin(), bytes.end(), g_rx_buffer);
    g_port.rx_event(g_port.ctx, uart, static_cast<std::uint16_t>(bytes.size()));
}

void completeTx(UART_HandleTypeDef* uart) {
    check(g_port_valid && g_port.tx_complete != nullptr, "TX complete callback registered");
    if (g_port_valid && g_port.tx_complete != nullptr) {
        // HAL restores gState to READY in UART_EndTransmit_IT before invoking
        // the TX complete callback.
        uart->gState = HAL_UART_STATE_READY;
        g_port.tx_complete(g_port.ctx, uart);
    }
}

void testReferenceVectors() {
    const std::array<std::uint8_t, 9> text{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    check(refCrc16CcittFalse(text) == 0x29B1U, "CRC-16/CCITT-FALSE check vector");
    const std::array<std::uint8_t, 1> one{0x01};
    check(refCrc16CcittFalse(one) == 0xF1D1U, "CRC-16/CCITT-FALSE 0x01 vector");
}

void testProtocolRoundtrip() {
    // encodeFrame golden bytes against independent reference builder.
    const std::array<std::uint8_t, 5> payload{0x00, 0x01, 0x02, 0x03, 0xFE};
    std::array<std::uint8_t, 32> out{};
    const auto encoded = referee::encodeFrame(0x0201U, 0x7EU, payload, out);
    const auto expected = makeRefFrame(0x0201U, 0x7EU, payload);
    check(encoded == expected.size(), "encodeFrame length");
    check(std::equal(out.begin(), out.begin() + encoded, expected.begin()), "encodeFrame bytes");
    check(referee::encodeFrame(0x0201U, 0U, payload, std::span<std::uint8_t>(out).first(8U)) == 0U,
          "encodeFrame rejects short output");
    std::vector<std::uint8_t> too_long(301U, 0U);
    check(referee::encodeFrame(0x0310U, 0U, too_long, out) == 0U,
          "encodeFrame rejects >300 data");

    // Graphic encode/decode is a bit-exact roundtrip.
    referee::Graphic graphic{};
    graphic.name = {0x41, 0x42, 0x43};
    graphic.operate_type = 2U;
    graphic.figure_type = 4U;
    graphic.layer = 9U;
    graphic.color = 8U;
    graphic.details_a = 0x1ABU;
    graphic.details_b = 0x1CDU;
    graphic.width = 0x3AAU;
    graphic.start_x = 0x5ABU;
    graphic.start_y = 0x6CDU;
    graphic.details_c = 0x2ABU;
    graphic.details_d = 0x3CDU;
    graphic.details_e = 0x4EFU;
    std::array<std::uint8_t, 15> graphic_bytes{};
    check(referee::encodeGraphic(graphic, graphic_bytes), "encodeGraphic valid");
    referee::Graphic bad = graphic;
    bad.layer = 10U;
    std::array<std::uint8_t, 15> bad_bytes{};
    check(!referee::encodeGraphic(bad, bad_bytes), "encodeGraphic rejects layer >9");
    bad = graphic;
    bad.width = 0x400U;
    check(!referee::encodeGraphic(bad, bad_bytes), "encodeGraphic rejects width >10bit");

    // 0x0301 0x0101 variable-length (8/21 bytes total data).
    std::vector<std::uint8_t> interaction;
    appendU16(interaction, 0x0101U);
    appendU16(interaction, 1U);
    appendU16(interaction, 0x0101U);
    interaction.insert(interaction.end(), graphic_bytes.begin(), graphic_bytes.end());
    check(interaction.size() == 21U, "0x0101 interaction data is 21 bytes");
    auto frame = makeRefFrame(0x0301U, 1U, interaction);
    referee::FrameParser parser(referee::LinkMode::Standard);
    referee::FrameView view{};
    parser.feed(frame, &view, [](void* ctx, const referee::FrameView& f) noexcept {
        *static_cast<referee::FrameView*>(ctx) = f;
        // The referenced data lives in the caller's frame vector during feed.
    });
    referee::RefereeData data{};
    auto result = referee::decode(view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::Accepted, "0x0301 0x0101 accepted");
    check(data.has_interaction && data.interaction.kind == referee::InteractionKind::DrawFigures &&
              data.interaction.figure_count == 1U && data.interaction.payload_length == 15U,
          "0x0101 metadata");
    const auto& figure = data.interaction.figures[0];
    check(figure.name == graphic.name && figure.operate_type == graphic.operate_type &&
              figure.figure_type == graphic.figure_type && figure.layer == graphic.layer &&
              figure.color == graphic.color && figure.details_a == graphic.details_a &&
              figure.details_b == graphic.details_b && figure.width == graphic.width &&
              figure.start_x == graphic.start_x && figure.start_y == graphic.start_y &&
              figure.details_c == graphic.details_c && figure.details_d == graphic.details_d &&
              figure.details_e == graphic.details_e,
          "0x0101 graphic roundtrip");

    // 0x0110: 6-byte header + 45-byte content = 51 bytes total data (no inner IDs).
    std::vector<std::uint8_t> character_interaction;
    appendU16(character_interaction, 0x0110U);
    appendU16(character_interaction, 0x0101U);  // red hero client
    appendU16(character_interaction, 1U);       // red hero robot
    character_interaction.insert(character_interaction.end(), graphic_bytes.begin(),
                                 graphic_bytes.end());
    for (std::uint8_t i = 0; i < 30U; ++i) character_interaction.push_back(i);
    check(character_interaction.size() == 51U, "0x0110 interaction data is 51 bytes");
    data = {};
    auto character_frame = makeRefFrame(0x0301U, 2U, character_interaction);
    parser.reset();
    parser.feed(character_frame, &view, [](void* ctx, const referee::FrameView& f) noexcept {
        *static_cast<referee::FrameView*>(ctx) = f;
    });
    result = referee::decode(view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::Accepted, "0x0301 0x0110 accepted");
    check(data.has_interaction &&
              data.interaction.kind == referee::InteractionKind::CustomCharacter &&
              data.interaction.payload_length == 45U, "0x0110 metadata");
    check(data.interaction.character_graphic.name == graphic.name &&
              data.interaction.character_graphic.layer == graphic.layer &&
              data.interaction.character_graphic.details_e == graphic.details_e,
          "0x0110 graphic");
    bool char_ok = true;
    for (std::uint8_t i = 0; i < 30U; ++i) {
        char_ok = char_ok && data.interaction.character_data[i] == i;
    }
    check(char_ok, "0x0110 character bytes");
    check(data.interaction.sender_id == 0x0101U && data.interaction.receiver_id == 1U,
          "0x0110 outer IDs");

    // Legacy fixed 118-byte padded interaction data is also accepted.
    std::array<std::uint8_t, 118> padded{};
    padded[0] = 0x00;
    padded[1] = 0x01;
    padded[2] = 0x01;
    padded[3] = 0x00;
    padded[4] = 0x01;
    padded[5] = 0x01;
    padded[6] = 1U;  // delete layer
    padded[7] = 7U;
    data = {};
    auto padded_frame = makeRefFrame(0x0301U, 3U, padded);
    parser.reset();
    parser.feed(padded_frame, &view, [](void* ctx, const referee::FrameView& f) noexcept {
        *static_cast<referee::FrameView*>(ctx) = f;
    });
    result = referee::decode(view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::Accepted &&
              data.interaction.kind == referee::InteractionKind::LayerDelete &&
              data.interaction.delete_type == 1U && data.interaction.layer == 7U &&
              data.interaction.payload_length == 112U,
          "0x0301 padded 118-byte frame accepted");

    // Robot-to-robot and unknown open subcommands.
    std::vector<std::uint8_t> r2r;
    appendU16(r2r, 0x0201U);
    appendU16(r2r, 3U);
    appendU16(r2r, 4U);
    for (std::uint8_t i = 0; i < 10U; ++i) r2r.push_back(static_cast<std::uint8_t>(0x10U + i));
    data = {};
    referee::FrameView r2r_view{4U, 0x0301U, r2r};
    result = referee::decode(r2r_view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::Accepted &&
              data.interaction.kind == referee::InteractionKind::RobotToRobot &&
              data.interaction.payload_length == 10U && data.interaction.raw_payload[9] == 0x19U,
          "0x0301 robot-to-robot variable payload");

    std::vector<std::uint8_t> unknown;
    appendU16(unknown, 0x0199U);
    appendU16(unknown, 1U);
    appendU16(unknown, 2U);
    unknown.insert(unknown.end(), {1, 2, 3, 4, 5});
    data = {};
    referee::FrameView unknown_view{5U, 0x0301U, unknown};
    result = referee::decode(unknown_view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::Accepted &&
              data.interaction.kind == referee::InteractionKind::Unknown &&
              data.interaction.payload_length == 5U,
          "0x0301 unknown open subcommand accepted");

    // Invalid content lengths are rejected.
    data = {};
    // Build actual malformed 0x0100 with only 1 content byte (data = 7 bytes).
    std::vector<std::uint8_t> bad_delete;
    appendU16(bad_delete, 0x0100U);
    appendU16(bad_delete, 1U);
    appendU16(bad_delete, 1U);
    bad_delete.push_back(1U);
    referee::FrameView bad_delete_view{6U, 0x0301U, bad_delete};
    result = referee::decode(bad_delete_view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::InvalidLength, "0x0100 short content rejected");

    std::vector<std::uint8_t> bad_character = character_interaction;
    bad_character.pop_back();
    data = {};
    referee::FrameView bad_character_view{7U, 0x0301U, bad_character};
    result = referee::decode(bad_character_view, referee::LinkMode::Standard, data);
    check(result == referee::DecodeResult::InvalidLength, "0x0110 short content rejected");

    // Video 0x0311 still requires exactly 60 bytes and only in Video mode.
    std::array<std::uint8_t, 60> video{};
    for (std::uint8_t i = 0; i < 60U; ++i) video[i] = i;
    referee::FrameView video_view{8U, 0x0311U, video};
    data = {};
    check(referee::decode(video_view, referee::LinkMode::Video, data) ==
                  referee::DecodeResult::Accepted &&
              data.has_video_command && data.video_command.data == video,
          "0x0311 Video accepted 60 bytes");
    check(referee::decode(video_view, referee::LinkMode::Standard, data) ==
              referee::DecodeResult::Unsupported,
          "0x0311 rejected in Standard mode");
}

struct CallbackSink {
    std::vector<std::vector<std::uint8_t>> frames;
    std::vector<referee::RemoteControlState> remotes;
};

void onFrameCb(void* ctx, const referee::FrameView& frame) noexcept {
    auto* sink = static_cast<CallbackSink*>(ctx);
    sink->frames.emplace_back(frame.data.begin(), frame.data.end());
}

void onRemoteCb(void* ctx, const referee::RemoteControlState& remote) noexcept {
    static_cast<CallbackSink*>(ctx)->remotes.push_back(remote);
}

RemoteFields sampleRemote() {
    RemoteFields f{};
    f.ch0 = 1024U;
    f.ch1 = 400U;
    f.ch2 = 1684U;
    f.ch3 = 364U;
    f.wheel = 1500U;
    f.switch_pos = 2U;
    f.pause = 1U;
    f.left_fn = 1U;
    f.right_fn = 0U;
    f.trigger = 1U;
    f.mouse_x = -1234;
    f.mouse_y = 32767;
    f.mouse_z = -32768;
    f.mouse_left = 1U;
    f.mouse_right = 0U;
    f.mouse_mid = 1U;
    f.keyboard = 0xA5C3U;
    return f;
}

void checkRemote(const referee::RemoteControlState& remote, const RemoteFields& f,
                 std::string_view tag) {
    check(remote.right_horizontal_raw == f.ch0 && remote.right_vertical_raw == f.ch1 &&
              remote.left_vertical_raw == f.ch2 && remote.left_horizontal_raw == f.ch3 &&
              remote.wheel_raw == f.wheel && remote.switch_pos == f.switch_pos &&
              remote.pause == (f.pause != 0U) && remote.custom_left == (f.left_fn != 0U) &&
              remote.custom_right == (f.right_fn != 0U) &&
              remote.trigger == (f.trigger != 0U),
          std::string(tag) + " channels/buttons");
    check(remote.keyboard_mouse.mouse_x == f.mouse_x &&
              remote.keyboard_mouse.mouse_y == f.mouse_y &&
              remote.keyboard_mouse.mouse_z == f.mouse_z &&
              remote.keyboard_mouse.left_button_down == (f.mouse_left != 0U) &&
              remote.keyboard_mouse.right_button_down == (f.mouse_right != 0U) &&
              remote.keyboard_mouse.middle_button_down == (f.mouse_mid != 0U) &&
              remote.keyboard_mouse.keyboard_value == f.keyboard,
          std::string(tag) + " keyboard/mouse");
}

void testVideoParser() {
    const auto fields = sampleRemote();
    const auto vtm = makeVtmFrame(fields);
    std::array<std::uint8_t, 60> video_payload{};
    for (std::uint8_t i = 0; i < 60U; ++i) video_payload[i] = static_cast<std::uint8_t>(0x80U + i);
    const auto ref_frame = makeRefFrame(0x0311U, 9U, video_payload);
    const std::array<std::uint8_t, 3> noise{0x00, 0x11, 0x22};
    std::vector<std::uint8_t> stream;
    stream.insert(stream.end(), noise.begin(), noise.end());
    stream.insert(stream.end(), vtm.begin(), vtm.end());
    stream.insert(stream.end(), ref_frame.begin(), ref_frame.end());

    referee::FrameParser parser(referee::LinkMode::Video);
    CallbackSink sink;
    const auto first_chunk = std::span<const std::uint8_t>(stream).first(10U);
    const auto rest = std::span<const std::uint8_t>(stream).subspan(10U);
    parser.feed(first_chunk, &sink, onFrameCb, onRemoteCb);
    check(sink.frames.empty() && sink.remotes.empty(), "Video parser waits for split frame");
    parser.feed(rest, &sink, onFrameCb, onRemoteCb);
    check(sink.frames.size() == 1U && sink.frames[0].size() == 60U, "Video parser referee frame");
    check(sink.remotes.size() == 1U, "Video parser remote frame");
    if (!sink.remotes.empty()) checkRemote(sink.remotes[0], fields, "VT03 remote");
    const auto stats = parser.stats();
    check(stats.frames == 1U && stats.remote_frames == 1U && stats.remote_crc_errors == 0U &&
              stats.header_crc_errors == 0U && stats.frame_crc_errors == 0U &&
              stats.resync_bytes == noise.size(),
          "Video parser stats with leading noise");

    // Corrupt remote CRC is rejected, followed by a valid referee frame.
    auto bad_vtm = vtm;
    bad_vtm[12] ^= 0x01U;  // payload bit, not CRC
    const auto ref_frame2 = makeRefFrame(0x0311U, 10U, video_payload);
    std::vector<std::uint8_t> stream2(bad_vtm.begin(), bad_vtm.end());
    stream2.insert(stream2.end(), ref_frame2.begin(), ref_frame2.end());
    CallbackSink sink2;
    // Parser stats are cumulative; use a fresh parser for clean counters.
    referee::FrameParser parser2(referee::LinkMode::Video);
    parser2.feed(stream2, &sink2, onFrameCb, onRemoteCb);
    check(sink2.remotes.empty() && sink2.frames.size() == 1U,
          "bad remote CRC rejected, following referee frame recovered");
    check(parser2.stats().remote_crc_errors == 1U && parser2.stats().frames == 1U,
          "bad remote CRC counted separately");

    // Standard parser ignores 0xA9 0x53 remote frames.
    referee::FrameParser standard(referee::LinkMode::Standard);
    CallbackSink sink3;
    std::vector<std::uint8_t> stream3(vtm.begin(), vtm.end());
    stream3.insert(stream3.end(), ref_frame.begin(), ref_frame.end());
    standard.feed(stream3, &sink3, onFrameCb, onRemoteCb);
    check(sink3.remotes.empty() && sink3.frames.size() == 1U &&
              standard.stats().remote_frames == 0U,
          "Standard parser does not decode VTM remote frames");
}

void testServiceStandard() {
    resetStubs();
    g_tick = 1000U;
    referee::RefereeService svc{referee::RefereePortBinding{&huart8, referee::LinkMode::Standard}};
    check(svc.init(), "Standard service init");
    auto probe = svc.probe();
    check(probe.ready && probe.registered && probe.mode == referee::LinkMode::Standard &&
              probe.uart == &huart8,
          "Standard service probe after init");
    check(g_rx_buffer != nullptr && g_rx_size == referee::RefereeService::kRxBufferSize,
          "Standard RX armed with 512-byte buffer");

    // RX: 0x0201 RobotStatus followed by a short variable-length 0x0301 drawing frame.
    std::vector<std::uint8_t> status_payload;
    status_payload.push_back(1U);
    status_payload.push_back(3U);
    appendU16(status_payload, 500U);
    appendU16(status_payload, 600U);
    appendU16(status_payload, 10U);
    appendU16(status_payload, 20U);
    appendU16(status_payload, 100U);
    appendU32(status_payload, 0x41A00000U);  // 20.0f
    status_payload.push_back(0x07U);
    check(status_payload.size() == 17U, "RobotStatus payload length");
    const auto status_frame = makeRefFrame(0x0201U, 1U, status_payload);

    std::vector<std::uint8_t> interaction;
    appendU16(interaction, 0x0100U);
    appendU16(interaction, 1U);
    appendU16(interaction, 0x0101U);
    interaction.push_back(1U);
    interaction.push_back(4U);
    const auto drawing_frame = makeRefFrame(0x0301U, 2U, interaction);

    std::vector<std::uint8_t> rx_std;
    rx_std.insert(rx_std.end(), status_frame.begin(), status_frame.end());
    rx_std.insert(rx_std.end(), drawing_frame.begin(), drawing_frame.end());
    simulateRx(rx_std, &huart8);
    probe = svc.probe();
    check(probe.data.has_robot_status && probe.data.robot_status.robot_id == 1U &&
              probe.data.robot_status.current_hp == 500U &&
              probe.data.robot_status.bullet_speed_limit == 20.0f &&
              probe.data.robot_status.power_management_outputs == 0x07U,
          "Standard RX RobotStatus fields");
    check(probe.data.has_interaction &&
              probe.data.interaction.kind == referee::InteractionKind::LayerDelete &&
              probe.data.interaction.layer == 4U && probe.decoder.accepted == 2U &&
              probe.parser.frames == 2U && probe.last_rx_ms == 1000U,
          "Standard RX short 0x0301 drawing frame");
    check(svc.online(100U), "Standard online within timeout");
    g_tick = 1200U;
    check(!svc.online(100U), "Standard online expires");

    // TX: 0x0301 delete layer golden check.
    const referee::InteractionTarget target{1U, 0x0101U};
    g_tick = 2000U;
    check(svc.deleteLayer(target, 4U), "deleteLayer enqueued");
    check(g_tx_frames.size() == 1U, "deleteLayer started DMA immediately");
    if (!g_tx_frames.empty()) {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.header_ok && captured.crc_ok && captured.cmd_id == 0x0301U &&
                  captured.sequence == 0U && captured.data.size() == 8U,
              "deleteLayer frame header/cmd/seq");
        const std::array<std::uint8_t, 8> expected_data{0x00, 0x01, 0x01, 0x00, 0x01, 0x01, 1, 4};
        check(captured.data == std::vector<std::uint8_t>(expected_data.begin(), expected_data.end()),
              "deleteLayer frame data bytes");
    }
    // Rate limit (0x0301 max 30Hz => 34ms).
    check(!svc.deleteAllLayers(target), "deleteAllLayers rate limited");
    check(svc.probe().tx.rate_limited == 1U, "rate_limited counted");
    completeTx(&huart8);
    check(svc.probe().tx.sent == 1U, "tx.sent after completion");
    g_tick += 34U;
    check(svc.deleteAllLayers(target), "deleteAllLayers after rate interval");
    completeTx(&huart8);
    probe = svc.probe();
    if (!g_tx_frames.empty()) {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.sequence == 1U && captured.data.size() == 8U &&
                  captured.data[6] == 2U && captured.data[7] == 0U,
              "deleteAllLayers frame");
    }

    // TX: draw one figure (0x0101, data 21 bytes).
    g_tick += 34U;
    referee::Graphic figure{};
    figure.name = {1U, 2U, 3U};
    figure.operate_type = 1U;
    figure.figure_type = 0U;
    figure.layer = 2U;
    figure.color = 1U;
    figure.width = 2U;
    figure.start_x = 100U;
    figure.start_y = 200U;
    figure.details_c = 300U;
    figure.details_d = 400U;
    figure.details_e = 500U;
    const std::array<referee::Graphic, 1> one_figure{figure};
    check(svc.drawFigures(target, one_figure), "drawFigures(1) enqueued");
    check(g_tx_frames.size() == 3U, "drawFigures started DMA");
    completeTx(&huart8);
    if (g_tx_frames.size() >= 3U) {
        const auto captured = parseCaptured(g_tx_frames[2]);
        check(captured.crc_ok && captured.cmd_id == 0x0301U && captured.data.size() == 21U &&
                  captured.data[0] == 0x01U && captured.data[1] == 0x01U &&
                  captured.data[6] == figure.name[0] &&
                  captured.data[7] == figure.name[1] &&
                  captured.data[8] == figure.name[2] &&
                  captured.data[9] == 0x81U &&
                  captured.data[10] == 0x04U &&
                  captured.data[11] == 0x00U,
              "drawFigures 0x0101 frame");
    }

    // TX: five figures selects 0x0103 with 75-byte content.
    g_tick += 34U;
    std::array<referee::Graphic, 5> five_figures{};
    for (auto& g : five_figures) g = figure;
    check(svc.drawFigures(target, five_figures), "drawFigures(5) enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.data.size() == 81U &&
                  captured.data[0] == 0x03U && captured.data[1] == 0x01U,
              "drawFigures 0x0103 frame");
    }
    // Invalid figure counts / fields.
    std::array<referee::Graphic, 3> three_figures{};
    check(!svc.drawFigures(target, three_figures), "drawFigures(3) rejected");
    g_tick += 34U;
    const std::array<referee::Graphic, 1> bad_figures{referee::Graphic{.layer = 10U}};
    check(!svc.drawFigures(target, bad_figures), "drawFigures with invalid graphic rejected");
    check(svc.probe().tx.invalid >= 2U, "invalid TX counted");

    // TX: draw character (data = 6 + 45 = 51 bytes, full frame 60 bytes like PDF).
    g_tick += 34U;
    std::array<std::uint8_t, 30> text{};
    for (std::uint8_t i = 0; i < 30U; ++i) text[i] = static_cast<std::uint8_t>(i + 1U);
    check(svc.drawCharacter(target, figure, std::span<const std::uint8_t>(text).first(6U)),
          "drawCharacter enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.data.size() == 51U && g_tx_frames.back().size() == 60U &&
                  captured.data[0] == 0x10U && captured.data[1] == 0x01U &&
                  captured.data[6] == 1U && captured.data[7] == 2U &&
                  captured.data[8] == 3U && captured.data[21] == 1U &&
                  captured.data[26] == 6U && captured.data[50] == 0U,
              "drawCharacter 0x0110 frame");
    }
    g_tick += 34U;
    check(svc.drawCharacter(target, figure, text), "drawCharacter accepts exactly 30 bytes");
    completeTx(&huart8);
    g_tick += 34U;
    const std::array<std::uint8_t, 31> too_much_text{};
    check(!svc.drawCharacter(target, figure, too_much_text),
          "drawCharacter rejects >30 bytes");

    // TX: sentry / radar / robot-to-robot.
    g_tick += 34U;
    check(svc.sendSentryCommand(target, 0x80000001U), "sendSentryCommand enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.data.size() == 10U &&
                  captured.data[0] == 0x20U && captured.data[1] == 0x01U &&
                  captured.data[6] == 0x01U && captured.data[9] == 0x80U,
              "sentry command frame");
    }
    g_tick += 34U;
    referee::RadarCommandData radar{};
    radar.radar_cmd = 1U;
    radar.password_command = 2U;
    radar.password = {1, 2, 3, 4, 5, 6};
    radar.armor_fortify_command = 1U;
    radar.fortify_center_x = 0x1234U;
    radar.fortify_center_y = 0x5678U;
    check(svc.sendRadarCommand(target, radar), "sendRadarCommand enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.data.size() == 19U &&
                  captured.data[0] == 0x21U && captured.data[1] == 0x01U &&
                  captured.data[6] == 1U && captured.data[7] == 2U &&
                  captured.data[8] == 1U && captured.data[13] == 6U &&
                  captured.data[14] == 1U && captured.data[15] == 0x34U &&
                  captured.data[16] == 0x12U && captured.data[17] == 0x78U &&
                  captured.data[18] == 0x56U,
              "radar command frame");
    }
    g_tick += 34U;
    const std::array<std::uint8_t, 4> r2r_payload{9, 8, 7, 6};
    check(svc.sendRobotToRobot(target, 0x02ABU, r2r_payload), "sendRobotToRobot enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.data.size() == 10U &&
                  captured.data[0] == 0xABU && captured.data[1] == 0x02U &&
                  captured.data[6] == 9U && captured.data[9] == 6U,
              "robot-to-robot frame");
    }
    check(!svc.sendRobotToRobot(target, 0x0300U, r2r_payload), "r2r rejects sub_id outside 0x0200..0x02FF");
    const std::vector<std::uint8_t> oversized_r2r(113U, 0U);
    check(!svc.sendRobotToRobot(target, 0x0200U, oversized_r2r), "r2r rejects payload >112");

    // TX: map robot data 0x0305, map path 0x0307, custom message 0x0308.
    g_tick += 1000U;
    referee::MapRobotData map{};
    map.opponent_heavyengineer_x = 1U;
    map.opponent_heavyengineer_y = 2U;
    map.opponent_infantry_3_x = 3U;
    map.opponent_infantry_3_y = 4U;
    map.opponent_infantry_4_x = 5U;
    map.opponent_infantry_4_y = 6U;
    map.opponent_sentry_x = 7U;
    map.opponent_sentry_y = 8U;
    map.ally_heavy_x = 9U;
    map.ally_heavy_y = 10U;
    map.ally_infantry_3_x = 11U;
    map.ally_infantry_3_y = 12U;
    map.ally_infantry_4_x = 13U;
    map.ally_infantry_4_y = 14U;
    map.ally_sentry_x = 15U;
    map.ally_sentry_y = 16U;
    check(svc.sendMapRobotData(map), "sendMapRobotData enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.cmd_id == 0x0305U && captured.data.size() == 48U &&
                  captured.data[0] == 1U && captured.data[1] == 0U &&
                  captured.data[2] == 2U && captured.data[3] == 0U &&
                  captured.data[32] == 11U && captured.data[33] == 0U &&
                  captured.data[44] == 15U && captured.data[45] == 0U &&
                  captured.data[46] == 16U && captured.data[47] == 0U,
              "map robot data frame");
    }
    referee::MapPathData path{};
    path.intention = 2U;
    path.start_x = 0x1234U;
    path.start_y = 0x5678U;
    path.delta_x[0] = -1;
    path.delta_x[48] = 49;
    path.delta_y[0] = -49;
    path.delta_y[48] = 1;
    path.sender_id = 7U;
    check(svc.sendMapPath(path), "sendMapPath enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.cmd_id == 0x0307U && captured.data.size() == 105U &&
                  captured.data[0] == 2U && captured.data[1] == 0x34U &&
                  captured.data[2] == 0x12U && captured.data[3] == 0x78U &&
                  captured.data[4] == 0x56U && captured.data[5] == 0xFFU &&
                  captured.data[54] == 0xCFU && captured.data[102] == 0x01U &&
                  captured.data[103] == 7U && captured.data[104] == 0U,
              "map path frame");
    }
    referee::MapPathData bad_path = path;
    bad_path.intention = 0U;
    check(!svc.sendMapPath(bad_path), "map path rejects intention 0");

    std::array<std::uint8_t, 6> custom_text{0x41, 0x00, 0x42, 0x00, 0x43, 0x00};
    g_tick += 1000U;
    check(svc.sendCustomMessage(1U, 0x0101U, custom_text), "sendCustomMessage enqueued");
    completeTx(&huart8);
    {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.cmd_id == 0x0308U && captured.data.size() == 34U &&
                  captured.data[0] == 1U && captured.data[1] == 0U &&
                  captured.data[2] == 0x01U && captured.data[3] == 0x01U &&
                  captured.data[4] == 0x41U && captured.data[8] == 0x43U &&
                  captured.data[9] == 0U && captured.data[10] == 0U &&
                  captured.data[33] == 0U,
              "custom message frame");
    }
    check(!svc.sendCustomMessage(1U, 0x0101U, std::array<std::uint8_t, 31>{}),
          "custom message rejects >30 bytes");

    // Link rejection and queue full behaviour.
    const std::array<std::uint8_t, 2> video_payload{1, 2};
    check(!svc.sendVideoCustomData(video_payload), "Standard service rejects 0x0310");
    check(svc.probe().tx.link_rejected == 1U, "link_rejected counted");
    g_tick += 2000U;
    g_tx_frames.clear();
    check(svc.sendMapRobotData(map), "queue slot 1 (map)");
    check(svc.sendMapPath(path), "queue slot 2 (path)");
    check(svc.sendCustomMessage(1U, 0x0101U, custom_text), "queue slot 3 (custom)");
    check(svc.deleteAllLayers(target), "queue slot 4 (interaction)");
    g_tick += 2000U;
    check(!svc.sendMapRobotData(map), "queue full drops newest");
    const auto full_probe = svc.probe();
    check(full_probe.tx.queue_full == 1U && g_tx_frames.size() == 1U,
          "queue_full counted while only first frame in flight");
    for (int i = 0; i < 4; ++i) completeTx(&huart8);
    check(svc.probe().tx.sent == 16U, "queued frames all completed (sent == 16)");

    // RX-line error while TX DMA is in flight must not abort TX or drop its queue.
    const auto sent_before_rx_error = svc.probe().tx.sent;
    const auto tx_errors_before = svc.probe().tx.errors;
    g_tick += 1000U;
    g_tx_frames.clear();
    check(svc.sendMapRobotData(map), "send map before RX error");
    check(svc.sendMapPath(path), "queue path behind in-flight map frame");
    check(huart8.gState == HAL_UART_STATE_BUSY_TX, "stub marks TX busy");
    g_port.on_error(g_port.ctx, &huart8);  // RX ORE/FE/NE/PE: gState stays BUSY_TX
    check(svc.probe().uart_errors >= 1U, "RX uart error counted");
    svc.poll();
    check(g_abort_tx_count == 0U, "RX error does not abort in-flight TX");
    check(svc.probe().tx.errors == tx_errors_before,
          "RX error does not count TX error or drop queued frames");
    check(g_abort_rx_count >= 1, "RX error poll aborts and re-arms receiver");
    check(huart8.gState == HAL_UART_STATE_BUSY_TX, "TX remains busy after RX error poll");
    completeTx(&huart8);
    completeTx(&huart8);
    check(svc.probe().tx.sent == sent_before_rx_error + 2U && g_tx_frames.size() == 2U,
          "both queued TX frames complete after RX-line error");

    // TX-path error: HAL ends TX (gState READY) before invoking ErrorCallback.
    g_tick += 1000U;
    g_tx_frames.clear();
    check(svc.sendMapRobotData(map), "send map before simulated TX error");
    huart8.gState = HAL_UART_STATE_READY;
    g_port.on_error(g_port.ctx, &huart8);
    svc.poll();
    check(g_abort_tx_count == 1U, "TX error poll aborts in-flight TX");
    check(svc.probe().tx.errors == tx_errors_before + 1U, "TX error counted and queue reset");
    g_tick += 1000U;
    g_tx_frames.clear();
    check(svc.sendMapRobotData(map), "send after TX error recovery");
    completeTx(&huart8);
    check(svc.probe().tx.sent == sent_before_rx_error + 3U && g_tx_frames.size() == 1U,
          "TX works after TX error recovery");

    // Failed RX re-arm after an error is retried by poll until it succeeds.
    const auto rearm_before = svc.probe().rearm_errors;
    const auto arm_before = g_rx_arm_attempts;
    g_rx_arm_result = HAL_ERROR;
    g_port.on_error(g_port.ctx, &huart8);
    svc.poll();
    check(svc.probe().rearm_errors == rearm_before + 1U,
          "failed RX re-arm counted after error");
    g_rx_arm_result = HAL_OK;
    g_tick += 10U;
    svc.poll();
    check(svc.probe().rearm_errors == rearm_before + 1U,
          "successful RX retry adds no rearm error");
    check(g_rx_arm_attempts == arm_before + 2, "poll retries RX re-arm after failure");
    std::array<std::uint8_t, 1> result_payload{2U};
    const auto result_frame = makeRefFrame(0x0002U, 4U, result_payload);
    simulateRx(result_frame, &huart8);
    check(svc.probe().data.has_game_result && svc.probe().data.game_result.winner == 2U,
          "RX resumes after poll re-arm retry");
}

void testServiceVideo() {
    resetStubs();
    g_tick = 3000U;
    referee::RefereeService svc{referee::RefereePortBinding{&huart9, referee::LinkMode::Video}};
    check(svc.init(), "Video service init");
    check(g_rx_buffer != nullptr && g_rx_size == referee::RefereeService::kRxBufferSize,
          "Video RX armed");

    const auto fields = sampleRemote();
    const auto vtm = makeVtmFrame(fields);
    std::array<std::uint8_t, 60> video_payload{};
    for (std::uint8_t i = 0; i < 60U; ++i) video_payload[i] = static_cast<std::uint8_t>(i + 1U);
    const auto video_frame = makeRefFrame(0x0311U, 5U, video_payload);
    std::vector<std::uint8_t> stream{0x00, 0xAA};
    stream.insert(stream.end(), vtm.begin(), vtm.end());
    stream.insert(stream.end(), video_frame.begin(), video_frame.end());
    simulateRx(stream, &huart9);

    auto probe = svc.probe();
    check(probe.data.has_remote_control && probe.parser.remote_frames == 1U &&
              probe.parser.frames == 1U && probe.parser.resync_bytes == 2U,
          "Video service RX counts");
    checkRemote(probe.data.remote_control, fields, "service remote");
    check(probe.data.has_video_command && probe.data.video_command.data == video_payload &&
              probe.decoder.accepted == 1U && probe.last_rx_ms == 3000U &&
              probe.remote_last_rx_ms == 3000U,
          "Video service 0x0311 + remote timestamps");
    check(svc.online(100U) && svc.remoteOnline(100U), "Video online both within timeout");
    g_tick = 3130U;
    check(!svc.online(100U) && !svc.remoteOnline(100U), "Video online both expire");
    // Further split feed: a remote frame split across two DMA events.
    const auto vtm2 = makeVtmFrame(RemoteFields{.ch0 = 1024U, .keyboard = 0x0001U});
    const auto mid = vtm2.begin() + 9;
    simulateRx(std::span<const std::uint8_t>(vtm2).first(9U), &huart9);
    simulateRx(std::span<const std::uint8_t>(mid, vtm2.end()), &huart9);
    probe = svc.probe();
    check(probe.parser.remote_frames == 2U && probe.remote_last_rx_ms == 3130U &&
              probe.data.remote_control.keyboard_mouse.keyboard_value == 1U &&
              probe.data.remote_control.right_horizontal_raw == 1024U,
          "Video service split remote frame across RX events");

    // TX: 0x0310 custom data, 300 bytes zero-padded; rate limited at 20ms.
    g_tx_frames.clear();
    const std::array<std::uint8_t, 5> custom{1, 2, 3, 4, 5};
    check(svc.sendVideoCustomData(custom), "sendVideoCustomData enqueued");
    check(g_tx_frames.size() == 1U, "sendVideoCustomData DMA started");
    if (!g_tx_frames.empty()) {
        const auto captured = parseCaptured(g_tx_frames.back());
        check(captured.crc_ok && captured.cmd_id == 0x0310U && captured.data.size() == 300U &&
                  captured.data[0] == 1U && captured.data[4] == 5U && captured.data[5] == 0U &&
                  captured.data[299] == 0U,
              "0x0310 frame format");
    }
    completeTx(&huart9);
    check(!svc.sendVideoCustomData(custom), "0x0310 rate limited before 20ms");
    g_tick += 20U;
    g_tx_frames.clear();
    check(svc.sendVideoCustomData(custom), "0x0310 after 20ms");
    completeTx(&huart9);
    check(!svc.sendVideoCustomData(std::span<const std::uint8_t>{}), "0x0310 rejects empty data");
    const std::array<std::uint8_t, 301> oversized_video{};
    check(!svc.sendVideoCustomData(oversized_video), "0x0310 rejects >300 bytes");
    check(!svc.deleteLayer(referee::InteractionTarget{1U, 0x0101U}, 1U),
          "Video service rejects 0x0301");
    const auto rejected = svc.probe();
    check(rejected.tx.link_rejected == 1U, "Video link_rejected counted");
    check(svc.probe().tx.sent == 2U, "Video tx.sent");
}

}  // namespace

extern "C" {
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef* uart, std::uint8_t* data, std::uint16_t size) {
    (void)uart;
    ++g_rx_arm_attempts;
    if (g_rx_arm_result != HAL_OK) return g_rx_arm_result;
    g_rx_buffer = data;
    g_rx_size = size;
    return HAL_OK;
}

int HAL_UART_Transmit_DMA(UART_HandleTypeDef* uart, std::uint8_t* data, std::uint16_t size) {
    if (uart->gState != HAL_UART_STATE_READY) return HAL_BUSY;
    if (g_tx_result != HAL_OK) return g_tx_result;
    uart->gState = HAL_UART_STATE_BUSY_TX;
    g_tx_frames.emplace_back(data, data + size);
    return HAL_OK;
}

int HAL_UART_AbortReceive(UART_HandleTypeDef* uart) {
    (void)uart;
    ++g_abort_rx_count;
    return HAL_OK;
}

int HAL_UART_AbortTransmit(UART_HandleTypeDef* uart) {
    ++g_abort_tx_count;
    if (uart->gState == HAL_UART_STATE_BUSY_TX) {
        uart->gState = HAL_UART_STATE_READY;
    }
    return HAL_OK;
}

int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef* uart) {
    (void)uart;
    return HAL_UART_RXEVENT_IDLE;
}

std::uint32_t HAL_GetTick(void) {
    return g_tick;
}
}

namespace uart_bsp {
int8_t Register(Port port) noexcept {
    g_port = port;
    g_port.id = 0U;
    g_port_valid = true;
    return 0;
}

void Unregister(void* ctx) noexcept {
    if (g_port_valid && g_port.ctx == ctx) {
        g_port = Port{};
        g_port_valid = false;
    }
}
}  // namespace uart_bsp

int main() {
    testReferenceVectors();
    testProtocolRoundtrip();
    testVideoParser();
    testServiceStandard();
    testServiceVideo();
    std::cout << "passed=" << g_pass << " failed=" << g_fail << '\n';
    return g_fail == 0 ? 0 : 1;
}
