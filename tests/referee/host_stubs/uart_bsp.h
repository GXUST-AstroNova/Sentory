#pragma once

// Host-side stub of the uart_bsp registration surface used by RefereeService.

#include <cstdint>

#include "usart.h"

namespace uart_bsp {

struct Port {
    UART_HandleTypeDef* handle = nullptr;
    void* ctx = nullptr;
    void (*rx_event)(void* ctx, UART_HandleTypeDef* huart, std::uint16_t size) = nullptr;
    void (*on_error)(void* ctx, UART_HandleTypeDef* huart) = nullptr;
    bool (*is_stale)(void* ctx, std::uint32_t now_ms) = nullptr;
    bool (*recover)(void* ctx, bool hard) = nullptr;
    void (*tx_complete)(void* ctx, UART_HandleTypeDef* huart) = nullptr;
    std::uint8_t id = 0xFFU;
};

int8_t Register(Port port) noexcept;
void Unregister(void* ctx) noexcept;

}  // namespace uart_bsp
