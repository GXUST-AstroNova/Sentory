#pragma once

// Host-side stand-in for the CMake-generated baud traits. The firmware build
// still uses build/<preset>/generated/Referee/referee_build_config.hpp.

#include "usart.h"

#include <cstdint>
#include <type_traits>

namespace referee {

template <UART_HandleTypeDef* Handle>
struct ConfiguredUartBaud;

template <>
struct ConfiguredUartBaud<&huart8> : std::integral_constant<std::uint32_t, 115200U> {};

template <>
struct ConfiguredUartBaud<&huart9> : std::integral_constant<std::uint32_t, 921600U> {};

}  // namespace referee
