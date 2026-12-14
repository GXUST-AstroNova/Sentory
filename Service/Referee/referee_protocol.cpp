#include "referee_protocol.hpp"

#include <algorithm>
#include <bit>

namespace referee {
namespace {

std::uint16_t u16(std::span<const std::uint8_t> data, std::size_t offset) noexcept {
    return static_cast<std::uint16_t>(data[offset]) |
           static_cast<std::uint16_t>(static_cast<std::uint16_t>(data[offset + 1U]) << 8U);
}

std::uint32_t u32(std::span<const std::uint8_t> data, std::size_t offset) noexcept {
    return static_cast<std::uint32_t>(data[offset]) |
           (static_cast<std::uint32_t>(data[offset + 1U]) << 8U) |
           (static_cast<std::uint32_t>(data[offset + 2U]) << 16U) |
           (static_cast<std::uint32_t>(data[offset + 3U]) << 24U);
}

std::uint64_t u64(std::span<const std::uint8_t> data, std::size_t offset) noexcept {
    return static_cast<std::uint64_t>(u32(data, offset)) |
           (static_cast<std::uint64_t>(u32(data, offset + 4U)) << 32U);
}

float f32(std::span<const std::uint8_t> data, std::size_t offset) noexcept {
    return std::bit_cast<float>(u32(data, offset));
}

std::int16_t i16(std::span<const std::uint8_t> data, std::size_t offset) noexcept {
    return std::bit_cast<std::int16_t>(u16(data, offset));
}

bool decodeGraphic(std::span<const std::uint8_t> data, std::size_t offset,
                   Graphic& graphic) noexcept {
    if (offset + 15U > data.size()) return false;
    std::copy_n(data.begin() + static_cast<std::ptrdiff_t>(offset), 3U, graphic.name.begin());
    const std::uint32_t config1 = u32(data, offset + 3U);
    const std::uint32_t config2 = u32(data, offset + 7U);
    const std::uint32_t config3 = u32(data, offset + 11U);
    graphic.operate_type = static_cast<std::uint8_t>(config1 & 0x07U);
    graphic.figure_type = static_cast<std::uint8_t>((config1 >> 3U) & 0x07U);
    graphic.layer = static_cast<std::uint8_t>((config1 >> 6U) & 0x0FU);
    graphic.color = static_cast<std::uint8_t>((config1 >> 10U) & 0x0FU);
    graphic.details_a = static_cast<std::uint16_t>((config1 >> 14U) & 0x1FFU);
    graphic.details_b = static_cast<std::uint16_t>((config1 >> 23U) & 0x1FFU);
    graphic.width = static_cast<std::uint16_t>(config2 & 0x03FFU);
    graphic.start_x = static_cast<std::uint16_t>((config2 >> 10U) & 0x07FFU);
    graphic.start_y = static_cast<std::uint16_t>((config2 >> 21U) & 0x07FFU);
    graphic.details_c = static_cast<std::uint16_t>(config3 & 0x03FFU);
    graphic.details_d = static_cast<std::uint16_t>((config3 >> 10U) & 0x07FFU);
    graphic.details_e = static_cast<std::uint16_t>((config3 >> 21U) & 0x07FFU);
    return true;
}

bool decodeInteraction(std::span<const std::uint8_t> data, InteractionData& out) noexcept {
    if (data.size() != kInteractionDataLength) return false;
    InteractionData value{};
    value.subcommand = u16(data, 0U);
    value.sender_id = u16(data, 2U);
    value.receiver_id = u16(data, 4U);
    value.payload_length = static_cast<std::uint8_t>(kMaxInteractionPayload);
    std::copy_n(data.begin() + 6, kMaxInteractionPayload, value.raw_payload.begin());
    const auto payload = data.subspan(6U);

    switch (value.subcommand) {
    case 0x0100:
        value.kind = InteractionKind::LayerDelete;
        value.delete_type = payload[0];
        value.layer = payload[1];
        break;
    case 0x0101:
    case 0x0102:
    case 0x0103:
    case 0x0104: {
        value.kind = InteractionKind::DrawFigures;
        value.figure_count = value.subcommand == 0x0101 ? 1U :
                             value.subcommand == 0x0102 ? 2U :
                             value.subcommand == 0x0103 ? 5U : 7U;
        for (std::uint8_t i = 0U; i < value.figure_count; ++i) {
            if (!decodeGraphic(payload, static_cast<std::size_t>(i) * 15U, value.figures[i])) {
                return false;
            }
        }
        break;
    }
    case 0x0110:
        value.kind = InteractionKind::CustomCharacter;
        if (u16(payload, 0U) != 0x0110U) return false;
        value.character_sender_id = u16(payload, 2U);
        value.character_receiver_id = u16(payload, 4U);
        if (!decodeGraphic(payload, 6U, value.character_graphic)) return false;
        std::copy_n(payload.begin() + 21, value.character_data.size(),
                    value.character_data.begin());
        break;
    case 0x0120:
        value.kind = InteractionKind::SentryCommand;
        value.sentry_command = u32(payload, 0U);
        break;
    case 0x0121:
        value.kind = InteractionKind::RadarCommand;
        value.radar_command = payload[0];
        value.password_command = payload[1];
        std::copy_n(payload.begin() + 2, value.password.size(), value.password.begin());
        value.armor_fortify_command = payload[8];
        value.fortify_center_x = u16(payload, 9U);
        value.fortify_center_y = u16(payload, 11U);
        break;
    default:
        if (value.subcommand >= 0x0200U && value.subcommand <= 0x02FFU) {
            value.kind = InteractionKind::RobotToRobot;
        }
        break;
    }
    out = value;
    return true;
}

template <typename T>
DecodeResult exact(std::span<const std::uint8_t> payload, std::size_t expected,
                   T& target, T (*decode_value)(std::span<const std::uint8_t>)) noexcept {
    if (payload.size() != expected) return DecodeResult::InvalidLength;
    target = decode_value(payload);
    return DecodeResult::Accepted;
}

GameStatus gameStatus(std::span<const std::uint8_t> p) noexcept {
    return {static_cast<std::uint8_t>(p[0] & 0x0FU),
            static_cast<std::uint8_t>((p[0] >> 4U) & 0x0FU),
            u16(p, 1U), u64(p, 3U)};
}

GameResult gameResult(std::span<const std::uint8_t> p) noexcept { return {p[0]}; }

GameRobotHp gameRobotHp(std::span<const std::uint8_t> p) noexcept {
    return {u16(p, 0U), u16(p, 2U), u16(p, 4U), u16(p, 6U), i16(p, 8U),
            u16(p, 10U), u16(p, 12U), u16(p, 14U), u16(p, 16U), u16(p, 18U),
            u16(p, 20U), u16(p, 22U)};
}

EventData eventData(std::span<const std::uint8_t> p) noexcept {
    return {u32(p, 0U), u32(p, 4U)};
}

RefereeWarning warning(std::span<const std::uint8_t> p) noexcept {
    return {p[0], p[1], p[2]};
}

DartInfo dartInfo(std::span<const std::uint8_t> p) noexcept {
    return {p[0], u16(p, 1U)};
}

RobotStatus robotStatus(std::span<const std::uint8_t> p) noexcept {
    return {p[0], p[1], u16(p, 2U), u16(p, 4U), u16(p, 6U), u16(p, 8U),
            u16(p, 10U), f32(p, 12U), p[16]};
}

PowerHeatData powerHeat(std::span<const std::uint8_t> p) noexcept {
    return {u16(p, 0U), u16(p, 2U), f32(p, 4U), u16(p, 8U),
            u16(p, 10U), u16(p, 12U)};
}

RobotPosition robotPosition(std::span<const std::uint8_t> p) noexcept {
    return {f32(p, 0U), f32(p, 4U), f32(p, 8U)};
}

Buff buff(std::span<const std::uint8_t> p) noexcept {
    return {p[0], u16(p, 1U), p[3], p[4], u16(p, 5U)};
}

HurtData hurt(std::span<const std::uint8_t> p) noexcept {
    return {static_cast<std::uint8_t>(p[0] & 0x0FU),
            static_cast<std::uint8_t>(p[0] >> 4U),
            u16(p, 1U), i16(p, 3U), i16(p, 5U)};
}

ShootData shoot(std::span<const std::uint8_t> p) noexcept {
    return {p[0], p[1], p[2], f32(p, 3U)};
}

ProjectileAllowance projectileAllowance(std::span<const std::uint8_t> p) noexcept {
    return {u16(p, 0U), u16(p, 2U), u16(p, 4U), u16(p, 6U)};
}

RfidStatus rfidStatus(std::span<const std::uint8_t> p) noexcept {
    return {u32(p, 0U), u16(p, 4U)};
}

DartClientCommand dartClientCommand(std::span<const std::uint8_t> p) noexcept {
    return {p[0], p[1], u16(p, 2U), u16(p, 4U)};
}

GroundRobotPosition groundRobotPosition(std::span<const std::uint8_t> p) noexcept {
    return {f32(p, 0U), f32(p, 4U), f32(p, 8U), f32(p, 12U),
            f32(p, 16U), f32(p, 20U), f32(p, 24U), f32(p, 28U),
            f32(p, 32U), f32(p, 36U)};
}

RadarMarkData radarMarkData(std::span<const std::uint8_t> p) noexcept {
    return {u16(p, 0U)};
}

SentryInfo sentryInfo(std::span<const std::uint8_t> p) noexcept {
    return {u32(p, 0U), u16(p, 4U), u64(p, 6U)};
}

RadarInfo radarInfo(std::span<const std::uint8_t> p) noexcept {
    return {p[0], p[1], u16(p, 2U), u16(p, 4U), u16(p, 6U)};
}

MapInteraction mapInteraction(std::span<const std::uint8_t> p) noexcept {
    return {f32(p, 0U), f32(p, 4U), p[8], p[9], u16(p, 10U)};
}

bool standardCommand(std::uint16_t command) noexcept {
    switch (command) {
    case 0x0001: case 0x0002: case 0x0003:
    case 0x0101: case 0x0104: case 0x0105:
    case 0x0201: case 0x0202: case 0x0203: case 0x0204:
    case 0x0206: case 0x0207: case 0x0208: case 0x0209: case 0x020A:
    case 0x020B: case 0x020C: case 0x020D: case 0x020E:
    case 0x0301: case 0x0303:
        return true;
    default:
        return false;
    }
}

}  // namespace

std::uint8_t crc8(std::span<const std::uint8_t> bytes) noexcept {
    std::uint8_t crc = 0xFFU;
    for (const auto byte : bytes) {
        crc = static_cast<std::uint8_t>(crc ^ byte);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U
                ? static_cast<std::uint8_t>((crc >> 1U) ^ 0x8CU)
                : static_cast<std::uint8_t>(crc >> 1U);
        }
    }
    return crc;
}

std::uint16_t crc16(std::span<const std::uint8_t> bytes) noexcept {
    std::uint16_t crc = 0xFFFFU;
    for (const auto byte : bytes) {
        crc = static_cast<std::uint16_t>(crc ^ byte);
        for (unsigned bit = 0U; bit < 8U; ++bit) {
            crc = (crc & 1U) != 0U
                ? static_cast<std::uint16_t>((crc >> 1U) ^ 0x8408U)
                : static_cast<std::uint16_t>(crc >> 1U);
        }
    }
    return crc;
}

void FrameParser::feed(std::span<const std::uint8_t> bytes, void* context,
                       FrameCallback callback) noexcept {
    for (const auto byte : bytes) consumeByte(byte, context, callback);
}

void FrameParser::discard(std::size_t count) noexcept {
    if (count >= used_) {
        used_ = 0U;
        return;
    }
    std::move(buffer_.begin() + static_cast<std::ptrdiff_t>(count),
              buffer_.begin() + static_cast<std::ptrdiff_t>(used_), buffer_.begin());
    used_ -= count;
}

void FrameParser::consumeByte(std::uint8_t byte, void* context,
                              FrameCallback callback) noexcept {
    if (used_ == buffer_.size()) {
        discard(1U);
        ++stats_.length_errors;
        ++stats_.resync_bytes;
    }
    buffer_[used_++] = byte;

    while (used_ != 0U) {
        std::size_t sof = 0U;
        while (sof < used_ && buffer_[sof] != kSof) ++sof;
        if (sof != 0U) {
            discard(sof);
            stats_.resync_bytes += static_cast<std::uint32_t>(sof);
        }
        if (used_ < 5U) return;
        if (crc8(std::span<const std::uint8_t>(buffer_).first(4U)) != buffer_[4]) {
            ++stats_.header_crc_errors;
            discard(1U);
            ++stats_.resync_bytes;
            continue;
        }
        const auto data_length = static_cast<std::size_t>(u16(buffer_, 1U));
        if (data_length > kMaxDataLength) {
            ++stats_.length_errors;
            discard(1U);
            ++stats_.resync_bytes;
            continue;
        }
        const std::size_t frame_length = 5U + 2U + data_length + 2U;
        if (used_ < frame_length) return;
        const auto frame = std::span<const std::uint8_t>(buffer_).first(frame_length);
        const auto expected_crc = crc16(frame.first(frame_length - 2U));
        const auto received_crc = u16(frame, frame_length - 2U);
        if (expected_crc != received_crc) {
            ++stats_.frame_crc_errors;
            discard(1U);
            ++stats_.resync_bytes;
            continue;
        }
        const FrameView view{
            buffer_[3],
            u16(frame, 5U),
            frame.subspan(7U, data_length),
        };
        ++stats_.frames;
        if (callback != nullptr) callback(context, view);
        discard(frame_length);
    }
}

DecodeResult decode(const FrameView& frame, LinkMode mode, RefereeData& data) noexcept {
    if (mode == LinkMode::Video) {
        if (frame.command != 0x0311U) return DecodeResult::Unsupported;
        if (frame.data.size() != kVideoCommandLength) return DecodeResult::InvalidLength;
        std::copy(frame.data.begin(), frame.data.end(), data.video_command.data.begin());
        data.has_video_command = true;
        return DecodeResult::Accepted;
    }
    if (!standardCommand(frame.command)) return DecodeResult::Unsupported;

    const auto payload = frame.data;
    switch (frame.command) {
    case 0x0001:
        if (payload.size() != 11U) return DecodeResult::InvalidLength;
        data.game_status = gameStatus(payload);
        data.has_game_status = true;
        break;
    case 0x0002:
        if (payload.size() != 1U) return DecodeResult::InvalidLength;
        data.game_result = gameResult(payload);
        data.has_game_result = true;
        break;
    case 0x0003:
        if (payload.size() != 24U) return DecodeResult::InvalidLength;
        data.game_robot_hp = gameRobotHp(payload);
        data.has_game_robot_hp = true;
        break;
    case 0x0101:
        if (payload.size() != 8U) return DecodeResult::InvalidLength;
        data.event_data = eventData(payload);
        data.has_event_data = true;
        break;
    case 0x0104:
        if (payload.size() != 3U) return DecodeResult::InvalidLength;
        data.warning = warning(payload);
        data.has_warning = true;
        break;
    case 0x0105:
        if (payload.size() != 3U) return DecodeResult::InvalidLength;
        data.dart_info = dartInfo(payload);
        data.has_dart_info = true;
        break;
    case 0x0201:
        if (payload.size() != 17U) return DecodeResult::InvalidLength;
        data.robot_status = robotStatus(payload);
        data.has_robot_status = true;
        break;
    case 0x0202:
        if (payload.size() != 14U) return DecodeResult::InvalidLength;
        data.power_heat = powerHeat(payload);
        data.has_power_heat = true;
        break;
    case 0x0203:
        if (payload.size() != 12U) return DecodeResult::InvalidLength;
        data.robot_position = robotPosition(payload);
        data.has_robot_position = true;
        break;
    case 0x0204:
        if (payload.size() != 7U) return DecodeResult::InvalidLength;
        data.buff = buff(payload);
        data.has_buff = true;
        break;
    case 0x0206:
        if (payload.size() != 7U) return DecodeResult::InvalidLength;
        data.hurt = hurt(payload);
        data.has_hurt = true;
        break;
    case 0x0207:
        if (payload.size() != 7U) return DecodeResult::InvalidLength;
        data.shoot = shoot(payload);
        data.has_shoot = true;
        break;
    case 0x0208:
        if (payload.size() != 8U) return DecodeResult::InvalidLength;
        data.projectile_allowance = projectileAllowance(payload);
        data.has_projectile_allowance = true;
        break;
    case 0x0209:
        if (payload.size() != 6U) return DecodeResult::InvalidLength;
        data.rfid_status = rfidStatus(payload);
        data.has_rfid_status = true;
        break;
    case 0x020A:
        if (payload.size() != 6U) return DecodeResult::InvalidLength;
        data.dart_client_command = dartClientCommand(payload);
        data.has_dart_client_command = true;
        break;
    case 0x020B:
        if (payload.size() != 40U) return DecodeResult::InvalidLength;
        data.ground_robot_position = groundRobotPosition(payload);
        data.has_ground_robot_position = true;
        break;
    case 0x020C:
        if (payload.size() != 2U) return DecodeResult::InvalidLength;
        data.radar_mark = radarMarkData(payload);
        data.has_radar_mark = true;
        break;
    case 0x020D:
        if (payload.size() != 14U) return DecodeResult::InvalidLength;
        data.sentry_info = sentryInfo(payload);
        data.has_sentry_info = true;
        break;
    case 0x020E:
        if (payload.size() != 8U) return DecodeResult::InvalidLength;
        data.radar_info = radarInfo(payload);
        data.has_radar_info = true;
        break;
    case 0x0301:
        if (!decodeInteraction(payload, data.interaction)) return DecodeResult::InvalidLength;
        data.has_interaction = true;
        break;
    case 0x0303:
        if (payload.size() != 12U) return DecodeResult::InvalidLength;
        data.map_interaction = mapInteraction(payload);
        data.has_map_interaction = true;
        break;
    default:
        return DecodeResult::Unknown;
    }
    return DecodeResult::Accepted;
}

}  // namespace referee
