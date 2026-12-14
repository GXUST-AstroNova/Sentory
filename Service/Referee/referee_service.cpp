#include "referee_service.hpp"

#include "dma_buffer.hpp"
#include "irq_guard.hpp"
#include "uart_bsp.h"

#include <algorithm>

namespace referee {
namespace {

static_assert(RefereeService::kRxBufferSize >= kMaxFrameLength);

RAM_D2_SECTION std::uint8_t s_rx_buffer[RefereeService::kRxBufferSize];
std::uint8_t s_parse_buffer[RefereeService::kRxBufferSize];
RefereeService* s_active_service{};

}  // namespace

RefereeService::RefereeService(RefereePortBinding binding) noexcept
    : uart_(binding.uart), mode_(binding.mode) {
    const auto id = uart_bsp::Register({
        uart_,
        this,
        rxTrampoline,
        errorTrampoline,
        nullptr,
        nullptr,
    });
    if (id >= 0) port_id_ = static_cast<std::uint8_t>(id);
}

RefereeService::~RefereeService() noexcept {
    uart_bsp::Unregister(this);
    if (s_active_service == this) {
        s_active_service = nullptr;
        if (uart_ != nullptr) (void)HAL_UART_AbortReceive(uart_);
    }
}

bool RefereeService::init() noexcept {
    if (ready_) return true;
    if (port_id_ == 0xFFU || uart_ == nullptr || uart_->hdmarx == nullptr ||
        uart_->Init.BaudRate != (mode_ == LinkMode::Standard ? 115200U : 921600U) ||
        (s_active_service != nullptr && s_active_service != this)) {
        return false;
    }
    s_active_service = this;
    if (!arm()) {
        s_active_service = nullptr;
        return false;
    }
    ready_ = true;
    return true;
}

bool RefereeService::arm() noexcept {
    if (uart_ == nullptr || HAL_UARTEx_ReceiveToIdle_DMA(uart_, s_rx_buffer, kRxBufferSize) != HAL_OK) {
        return false;
    }
    if (uart_->hdmarx != nullptr) {
        __HAL_DMA_DISABLE_IT(uart_->hdmarx, DMA_IT_HT);
    }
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

void RefereeService::onRxEvent(UART_HandleTypeDef* uart, std::uint16_t size) noexcept {
    if (uart != uart_ || s_active_service != this || !ready_) return;
    if (HAL_UARTEx_GetRxEventType(uart) == HAL_UART_RXEVENT_HT) return;

    const auto available = std::min<std::size_t>(size, kRxBufferSize);
    std::copy_n(s_rx_buffer, available, s_parse_buffer);
    if (!arm()) ++rearm_errors_;
    parser_.feed(std::span<const std::uint8_t>(s_parse_buffer).first(available),
                 this, frameTrampoline);
}

void RefereeService::onError(UART_HandleTypeDef* uart) noexcept {
    if (uart == nullptr || uart == uart_) ++uart_errors_;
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

RefereeService::Probe RefereeService::probe() const noexcept {
    IrqGuard guard;
    return {
        uart_,
        mode_,
        port_id_ != 0xFFU,
        ready_,
        last_rx_ms_,
        uart_errors_,
        rearm_errors_,
        parser_.stats(),
        decoder_,
        data_,
    };
}

bool RefereeService::online(std::uint32_t timeout_ms) const noexcept {
    const auto snapshot = probe();
    return snapshot.ready && snapshot.last_rx_ms != 0U &&
           HAL_GetTick() - snapshot.last_rx_ms <= timeout_ms;
}

}  // namespace referee
