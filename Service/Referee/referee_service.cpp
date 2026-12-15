#include "referee_service.hpp"

#include "dma_buffer.hpp"
#include "irq_guard.hpp"
#include "uart_bsp.h"

#include <algorithm>
#include <array>

namespace referee {
namespace {

static_assert(RefereeService::kRxBufferSize >= kMaxFrameLength);

struct TxSlot {
    std::uint16_t length{};
    std::array<std::uint8_t, kMaxFrameLength> bytes{};
};

RAM_D2_SECTION std::uint8_t s_rx_buffer[RefereeService::kRxBufferSize];
RAM_D2_SECTION TxSlot s_tx_slots[RefereeService::kTxQueueDepth];
std::uint8_t s_parse_buffer[RefereeService::kRxBufferSize];
RefereeService* s_active_service{};

constexpr std::array<std::uint32_t, 5> kTxRateIntervalsMs{34U, 200U, 1000U, 334U, 20U};

void putU16At(std::uint8_t* dst, std::uint16_t value) noexcept {
    dst[0] = static_cast<std::uint8_t>(value & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
}

void putU32At(std::uint8_t* dst, std::uint32_t value) noexcept {
    dst[0] = static_cast<std::uint8_t>(value & 0xFFU);
    dst[1] = static_cast<std::uint8_t>((value >> 8U) & 0xFFU);
    dst[2] = static_cast<std::uint8_t>((value >> 16U) & 0xFFU);
    dst[3] = static_cast<std::uint8_t>((value >> 24U) & 0xFFU);
}

int txRateIndex(std::uint16_t cmd_id) noexcept {
    switch (cmd_id) {
    case 0x0301: return 0;
    case 0x0305: return 1;
    case 0x0307: return 2;
    case 0x0308: return 3;
    case 0x0310: return 4;
    default: return -1;
    }
}

bool txAllowedForMode(std::uint16_t cmd_id, LinkMode mode) noexcept {
    if (mode == LinkMode::Standard) {
        return cmd_id == 0x0301U || cmd_id == 0x0305U ||
               cmd_id == 0x0307U || cmd_id == 0x0308U;
    }
    return cmd_id == 0x0310U;
}

}  // namespace

RefereeService::RefereeService(RefereePortBinding binding) noexcept
    : uart_(binding.uart), mode_(binding.mode), parser_(binding.mode) {
    const auto id = uart_bsp::Register({
        uart_,
        this,
        rxTrampoline,
        errorTrampoline,
        nullptr,
        nullptr,
        txCompleteTrampoline,
    });
    if (id >= 0) port_id_ = static_cast<std::uint8_t>(id);
}

RefereeService::~RefereeService() noexcept {
    uart_bsp::Unregister(this);
    if (s_active_service == this) {
        s_active_service = nullptr;
        if (uart_ != nullptr) {
            (void)HAL_UART_AbortReceive(uart_);
            (void)HAL_UART_AbortTransmit(uart_);
        }
    }
}

bool RefereeService::init() noexcept {
    if (ready_) return true;
    if (port_id_ == 0xFFU || uart_ == nullptr || uart_->hdmarx == nullptr ||
        uart_->Init.BaudRate != (mode_ == LinkMode::Standard ? 115200U : 921600U) ||
        (s_active_service != nullptr && s_active_service != this)) {
        return false;
    }
    {
        IrqGuard guard;
        tx_head_ = 0U;
        tx_tail_ = 0U;
        tx_count_ = 0U;
        tx_inflight_ = 0xFFU;
        tx_seq_ = 0U;
        tx_stats_ = TxStats{};
        tx_last_ms_.fill(0U);
        tx_has_sent_.fill(false);
        tx_error_pending_ = false;
        rx_error_pending_ = false;
        rx_armed_ = false;
        rx_rearm_attempt_ms_ = 0U;
    }
    s_active_service = this;
    if (!arm()) {
        s_active_service = nullptr;
        return false;
    }
    ready_ = true;
    return true;
}

void RefereeService::poll() noexcept {
    if (!ready_) return;
    bool tx_error = false;
    bool rx_error = false;
    bool rx_armed = true;
    {
        IrqGuard guard;
        tx_error = tx_error_pending_;
        rx_error = rx_error_pending_;
        rx_armed = rx_armed_;
        tx_error_pending_ = false;
        rx_error_pending_ = false;
    }
    if (tx_error) {
        (void)HAL_UART_AbortTransmit(uart_);
        IrqGuard guard;
        tx_head_ = 0U;
        tx_tail_ = 0U;
        tx_count_ = 0U;
        tx_inflight_ = 0xFFU;
        ++tx_stats_.errors;
    }
    if (rx_error) {
        (void)HAL_UART_AbortReceive(uart_);
        if (!arm()) {
            IrqGuard guard;
            ++rearm_errors_;
        }
        rx_rearm_attempt_ms_ = HAL_GetTick();
    } else if (!rx_armed) {
        // A previous re-arm (in the RX ISR or poll) failed; retry at a bounded
        // cadence instead of leaving the receiver silently stopped.
        const std::uint32_t now = HAL_GetTick();
        if (static_cast<std::uint32_t>(now - rx_rearm_attempt_ms_) >= 10U) {
            rx_rearm_attempt_ms_ = now;
            bool still_disarmed = false;
            {
                IrqGuard guard;
                still_disarmed = !rx_armed_;
            }
            if (still_disarmed) {
                (void)HAL_UART_AbortReceive(uart_);
                if (!arm()) {
                    IrqGuard guard;
                    ++rearm_errors_;
                }
            }
        }
    }
}

bool RefereeService::arm() noexcept {
    if (uart_ == nullptr || HAL_UARTEx_ReceiveToIdle_DMA(uart_, s_rx_buffer, kRxBufferSize) != HAL_OK) {
        rx_armed_ = false;
        return false;
    }
    if (uart_->hdmarx != nullptr) {
        __HAL_DMA_DISABLE_IT(uart_->hdmarx, DMA_IT_HT);
    }
    rx_armed_ = true;
    return true;
}

void RefereeService::rxTrampoline(void* context, UART_HandleTypeDef* uart,
                                  std::uint16_t size) noexcept {
    static_cast<RefereeService*>(context)->onRxEvent(uart, size);
}

void RefereeService::errorTrampoline(void* context, UART_HandleTypeDef* uart) noexcept {
    static_cast<RefereeService*>(context)->onError(uart);
}

void RefereeService::frameTrampoline(void* context, const FrameView& frame) noexcept {
    static_cast<RefereeService*>(context)->onFrame(frame);
}

void RefereeService::remoteTrampoline(void* context,
                                      const RemoteControlState& remote) noexcept {
    static_cast<RefereeService*>(context)->onRemote(remote);
}

void RefereeService::txCompleteTrampoline(void* context, UART_HandleTypeDef* uart) noexcept {
    static_cast<RefereeService*>(context)->onTxComplete(uart);
}

void RefereeService::onRxEvent(UART_HandleTypeDef* uart, std::uint16_t size) noexcept {
    if (uart != uart_ || s_active_service != this || !ready_) return;
    if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;

    const auto available = std::min<std::size_t>(size, kRxBufferSize);
    std::copy_n(s_rx_buffer, available, s_parse_buffer);
    if (!arm()) ++rearm_errors_;
    parser_.feed(std::span<const std::uint8_t>(s_parse_buffer).first(available),
                 this, frameTrampoline, remoteTrampoline);
}

void RefereeService::onError(UART_HandleTypeDef* uart) noexcept {
    if (uart == nullptr || uart == uart_) ++uart_errors_;
    if (uart == uart_) {
        rx_error_pending_ = true;
        // A receive-line error (ORE/FE/NE/PE) leaves gState at BUSY_TX when a
        // DMA transmission is in flight; only a TX-path error ends TX and
        // restores gState to READY before HAL invokes the error callback.
        if (tx_inflight_ != 0xFFU && uart->gState != HAL_UART_STATE_BUSY_TX) {
            tx_error_pending_ = true;
        }
    }
}

void RefereeService::onFrame(const FrameView& frame) noexcept {
    switch (decode(frame, mode_, data_)) {
    case DecodeResult::Accepted:
        ++decoder_.accepted;
        last_rx_ms_ = HAL_GetTick();
        break;
    case DecodeResult::Unknown:
        ++decoder_.unknown_commands;
        break;
    case DecodeResult::Unsupported:
        ++decoder_.unsupported_for_link;
        break;
    case DecodeResult::InvalidLength:
        ++decoder_.payload_length_errors;
        break;
    }
}

void RefereeService::onRemote(const RemoteControlState& remote) noexcept {
    if (mode_ != LinkMode::Video) return;
    data_.remote_control = remote;
    data_.has_remote_control = true;
    remote_last_rx_ms_ = HAL_GetTick();
}

void RefereeService::onTxComplete(UART_HandleTypeDef* uart) noexcept {
    if (uart != uart_ || s_active_service != this || !ready_) return;
    if (tx_count_ == 0U || tx_inflight_ == 0xFFU) return;
    tx_inflight_ = 0xFFU;
    tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % kTxQueueDepth);
    --tx_count_;
    ++tx_stats_.sent;
    if (tx_count_ != 0U) startNextTxLocked();
}

void RefereeService::startNextTxLocked() noexcept {
    while (tx_count_ != 0U) {
        auto& slot = s_tx_slots[tx_head_];
        if (HAL_UART_Transmit_DMA(uart_, slot.bytes.data(), slot.length) == HAL_OK) {
            tx_inflight_ = tx_head_;
            return;
        }
        ++tx_stats_.errors;
        tx_inflight_ = 0xFFU;
        tx_head_ = static_cast<std::uint8_t>((tx_head_ + 1U) % kTxQueueDepth);
        --tx_count_;
    }
}

void RefereeService::noteInvalidTx() noexcept {
    IrqGuard guard;
    ++tx_stats_.invalid;
}

bool RefereeService::enqueueFrame(std::uint16_t cmd_id,
                                  std::span<const std::uint8_t> data) noexcept {
    IrqGuard guard;
    if (!ready_ || uart_ == nullptr || uart_->hdmatx == nullptr) {
        ++tx_stats_.invalid;
        return false;
    }
    if (!txAllowedForMode(cmd_id, mode_)) {
        ++tx_stats_.link_rejected;
        return false;
    }
    if (data.size() > kMaxDataLength) {
        ++tx_stats_.invalid;
        return false;
    }
    const int rate_index = txRateIndex(cmd_id);
    const std::uint32_t now = HAL_GetTick();
    if (rate_index >= 0 && tx_has_sent_[static_cast<std::size_t>(rate_index)] &&
        static_cast<std::uint32_t>(now - tx_last_ms_[static_cast<std::size_t>(rate_index)]) <
            kTxRateIntervalsMs[static_cast<std::size_t>(rate_index)]) {
        ++tx_stats_.rate_limited;
        return false;
    }
    if (tx_count_ >= kTxQueueDepth) {
        ++tx_stats_.queue_full;
        return false;
    }
    auto& slot = s_tx_slots[tx_tail_];
    const auto length = encodeFrame(cmd_id, tx_seq_, data, slot.bytes);
    if (length == 0U) {
        ++tx_stats_.invalid;
        return false;
    }
    slot.length = static_cast<std::uint16_t>(length);
    ++tx_seq_;
    tx_tail_ = static_cast<std::uint8_t>((tx_tail_ + 1U) % kTxQueueDepth);
    ++tx_count_;
    ++tx_stats_.queued;
    if (rate_index >= 0) {
        tx_last_ms_[static_cast<std::size_t>(rate_index)] = now;
        tx_has_sent_[static_cast<std::size_t>(rate_index)] = true;
    }
    if (tx_count_ == 1U) startNextTxLocked();
    return true;
}

bool RefereeService::sendInteraction(std::uint16_t subcommand, InteractionTarget target,
                                     std::span<const std::uint8_t> content) noexcept {
    if (content.size() > kMaxInteractionPayload) {
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, kMaxInteractionDataLength> data{};
    putU16At(data.data(), subcommand);
    putU16At(data.data() + 2U, target.sender_id);
    putU16At(data.data() + 4U, target.receiver_id);
    std::copy(content.begin(), content.end(), data.begin() + kInteractionHeaderLength);
    return enqueueFrame(0x0301U, std::span<const std::uint8_t>(data).first(
                                     kInteractionHeaderLength + content.size()));
}

bool RefereeService::deleteLayer(InteractionTarget target, std::uint8_t layer) noexcept {
    if (layer > 9U) {
        noteInvalidTx();
        return false;
    }
    const std::array<std::uint8_t, 2> content{1U, layer};
    return sendInteraction(0x0100U, target, content);
}

bool RefereeService::deleteAllLayers(InteractionTarget target) noexcept {
    const std::array<std::uint8_t, 2> content{2U, 0U};
    return sendInteraction(0x0100U, target, content);
}

bool RefereeService::drawFigures(InteractionTarget target,
                                 std::span<const Graphic> figures) noexcept {
    std::uint16_t subcommand{};
    std::size_t content_size{};
    switch (figures.size()) {
    case 1U: subcommand = 0x0101U; content_size = 15U; break;
    case 2U: subcommand = 0x0102U; content_size = 30U; break;
    case 5U: subcommand = 0x0103U; content_size = 75U; break;
    case 7U: subcommand = 0x0104U; content_size = 105U; break;
    default:
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, 105> content{};
    for (std::size_t i = 0; i < figures.size(); ++i) {
        if (!encodeGraphic(figures[i],
                           std::span<std::uint8_t, 15>(content.data() + i * 15U, 15U))) {
            noteInvalidTx();
            return false;
        }
    }
    return sendInteraction(subcommand, target,
                           std::span<const std::uint8_t>(content).first(content_size));
}

bool RefereeService::drawCharacter(InteractionTarget target, const Graphic& graphic,
                                   std::span<const std::uint8_t> utf16le) noexcept {
    if (utf16le.size() > 30U) {
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, 45> content{};
    if (!encodeGraphic(graphic, std::span<std::uint8_t, 15>(content.data(), 15U))) {
        noteInvalidTx();
        return false;
    }
    std::copy(utf16le.begin(), utf16le.end(), content.begin() + 15);
    return sendInteraction(0x0110U, target, content);
}

bool RefereeService::sendSentryCommand(InteractionTarget target,
                                       std::uint32_t command) noexcept {
    std::array<std::uint8_t, 4> content{};
    putU32At(content.data(), command);
    return sendInteraction(0x0120U, target, content);
}

bool RefereeService::sendRadarCommand(InteractionTarget target,
                                      const RadarCommandData& command) noexcept {
    std::array<std::uint8_t, 13> content{};
    content[0] = command.radar_cmd;
    content[1] = command.password_command;
    std::copy(command.password.begin(), command.password.end(), content.begin() + 2);
    content[8] = command.armor_fortify_command;
    putU16At(content.data() + 9U, command.fortify_center_x);
    putU16At(content.data() + 11U, command.fortify_center_y);
    return sendInteraction(0x0121U, target, content);
}

bool RefereeService::sendRobotToRobot(InteractionTarget target, std::uint16_t sub_id,
                                      std::span<const std::uint8_t> payload) noexcept {
    if (sub_id < 0x0200U || sub_id > 0x02FFU || payload.size() > kMaxInteractionPayload) {
        noteInvalidTx();
        return false;
    }
    return sendInteraction(sub_id, target, payload);
}

bool RefereeService::sendMapRobotData(const MapRobotData& data) noexcept {
    std::array<std::uint8_t, 48> buffer{};
    const std::uint16_t words[24] = {
        data.opponent_heavyengineer_x, data.opponent_heavyengineer_y,
        data.reserved_0, data.reserved_1,
        data.opponent_infantry_3_x, data.opponent_infantry_3_y,
        data.opponent_infantry_4_x, data.opponent_infantry_4_y,
        data.reserved_2, data.reserved_3,
        data.opponent_sentry_x, data.opponent_sentry_y,
        data.ally_heavy_x, data.ally_heavy_y,
        data.reserved_4, data.reserved_5,
        data.ally_infantry_3_x, data.ally_infantry_3_y,
        data.ally_infantry_4_x, data.ally_infantry_4_y,
        data.reserved_6, data.reserved_7,
        data.ally_sentry_x, data.ally_sentry_y,
    };
    for (std::size_t i = 0; i < 24U; ++i) {
        putU16At(buffer.data() + i * 2U, words[i]);
    }
    return enqueueFrame(0x0305U, buffer);
}

bool RefereeService::sendMapPath(const MapPathData& data) noexcept {
    if (data.intention < 1U || data.intention > 3U) {
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, 105> buffer{};
    buffer[0] = data.intention;
    putU16At(buffer.data() + 1U, data.start_x);
    putU16At(buffer.data() + 3U, data.start_y);
    for (std::size_t i = 0; i < 49U; ++i) {
        buffer[5U + i] = static_cast<std::uint8_t>(data.delta_x[i]);
        buffer[54U + i] = static_cast<std::uint8_t>(data.delta_y[i]);
    }
    putU16At(buffer.data() + 103U, data.sender_id);
    return enqueueFrame(0x0307U, buffer);
}

bool RefereeService::sendCustomMessage(std::uint16_t sender_id, std::uint16_t receiver_id,
                                       std::span<const std::uint8_t> utf16le) noexcept {
    if (utf16le.size() > 30U) {
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, 34> buffer{};
    putU16At(buffer.data(), sender_id);
    putU16At(buffer.data() + 2U, receiver_id);
    std::copy(utf16le.begin(), utf16le.end(), buffer.begin() + 4);
    return enqueueFrame(0x0308U, buffer);
}

bool RefereeService::sendVideoCustomData(std::span<const std::uint8_t> data) noexcept {
    if (data.empty() || data.size() > kMaxDataLength) {
        noteInvalidTx();
        return false;
    }
    std::array<std::uint8_t, kMaxDataLength> buffer{};
    std::copy(data.begin(), data.end(), buffer.begin());
    return enqueueFrame(0x0310U, buffer);
}

RefereeService::Probe RefereeService::probe() const noexcept {
    IrqGuard guard;
    Probe snapshot{};
    snapshot.uart = uart_;
    snapshot.mode = mode_;
    snapshot.registered = port_id_ != 0xFFU;
    snapshot.ready = ready_;
    snapshot.last_rx_ms = last_rx_ms_;
    snapshot.remote_last_rx_ms = remote_last_rx_ms_;
    snapshot.uart_errors = uart_errors_;
    snapshot.rearm_errors = rearm_errors_;
    snapshot.parser = parser_.stats();
    snapshot.decoder = decoder_;
    snapshot.tx = tx_stats_;
    snapshot.data = data_;
    return snapshot;
}

bool RefereeService::online(std::uint32_t timeout_ms) const noexcept {
    const auto snapshot = probe();
    return snapshot.ready && snapshot.last_rx_ms != 0U &&
           HAL_GetTick() - snapshot.last_rx_ms <= timeout_ms;
}

bool RefereeService::remoteOnline(std::uint32_t timeout_ms) const noexcept {
    const auto snapshot = probe();
    return snapshot.ready && snapshot.data.has_remote_control &&
           snapshot.remote_last_rx_ms != 0U &&
           HAL_GetTick() - snapshot.remote_last_rx_ms <= timeout_ms;
}

}  // namespace referee
