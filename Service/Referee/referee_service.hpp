#pragma once

#include "referee_protocol.hpp"
#include "usart.h"
#include "referee_build_config.hpp"

#include <cstdint>

namespace referee {

struct RefereePortBinding {
    UART_HandleTypeDef* uart{};
    LinkMode mode{};
};

template <UART_HandleTypeDef& Uart, LinkMode Mode>
consteval RefereePortBinding bindPort() {
    constexpr std::uint32_t required_baud =
        Mode == LinkMode::Standard ? 115200U : 921600U;
    static_assert(ConfiguredUartBaud<&Uart>::value == required_baud,
                  "Referee UART baud rate does not match the selected link mode");
    return {&Uart, Mode};
}

class RefereeService final {
public:
    static constexpr std::uint16_t kRxBufferSize = 512U;

    struct Probe {
        UART_HandleTypeDef* uart{};
        LinkMode mode{};
        bool registered{};
        bool ready{};
        std::uint32_t last_rx_ms{};
        std::uint32_t uart_errors{};
        std::uint32_t rearm_errors{};
        ParserStats parser{};
        DecodeStats decoder{};
        RefereeData data{};
    };

    explicit RefereeService(RefereePortBinding binding) noexcept;
    RefereeService(const RefereeService&) = delete;
    RefereeService& operator=(const RefereeService&) = delete;
    ~RefereeService() noexcept;

    bool init() noexcept;
    [[nodiscard]] Probe probe() const noexcept;
    [[nodiscard]] bool online(std::uint32_t timeout_ms) const noexcept;

private:
    static void rxTrampoline(void* context, UART_HandleTypeDef* uart,
                             std::uint16_t size) noexcept;
    static void errorTrampoline(void* context, UART_HandleTypeDef* uart) noexcept;
    static void frameTrampoline(void* context, const FrameView& frame) noexcept;

    void onRxEvent(UART_HandleTypeDef* uart, std::uint16_t size) noexcept;
    void onError(UART_HandleTypeDef* uart) noexcept;
    void onFrame(const FrameView& frame) noexcept;
    bool arm() noexcept;

    UART_HandleTypeDef* uart_{};
    const LinkMode mode_{};
    std::uint8_t port_id_{0xFFU};
    bool ready_{};
    std::uint32_t last_rx_ms_{};
    std::uint32_t uart_errors_{};
    std::uint32_t rearm_errors_{};
    FrameParser parser_{};
    DecodeStats decoder_{};
    RefereeData data_{};
};

}  // namespace referee
