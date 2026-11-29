#pragma once

#include "sbus.h"

class SbusApp {
public:
    explicit SbusApp(UART_HandleTypeDef* uart) noexcept;

    void init() noexcept;
    void loop() noexcept;
    [[nodiscard]] RcSnapshot snapshot() const noexcept;

private:
    Sbus receiver_;
    std::uint32_t last_attempt_ms_{};
    std::uint8_t port_id_ = 0xFFU;
    bool started_{};
    bool try_hard_recovery_{};
};
