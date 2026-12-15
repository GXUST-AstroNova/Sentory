#pragma once

// Minimal host-side stand-in for the STM32 HAL UART declarations used by
// RefereeService. Only the fields consumed by the service are modelled.

#include <cstdint>

#ifndef HAL_OK
#define HAL_OK 0
#define HAL_ERROR 1
#define HAL_BUSY 2
#endif

#define HAL_UART_RXEVENT_IDLE 1U
#define HAL_UART_RXEVENT_HT 2U
#define DMA_IT_HT 0x04U

#define HAL_UART_STATE_RESET 0x00U
#define HAL_UART_STATE_READY 0x20U
#define HAL_UART_STATE_BUSY 0x24U
#define HAL_UART_STATE_BUSY_TX 0x21U
#define HAL_UART_STATE_BUSY_RX 0x22U
#define HAL_UART_STATE_BUSY_TX_RX 0x23U
#define HAL_UART_STATE_TIMEOUT 0xA0U
#define HAL_UART_STATE_ERROR 0xE0U

using USART_TypeDef = struct USART_TypeDefStub { int unused; };

struct UART_HandleTypeDef {
    USART_TypeDef* Instance{};
    struct {
        std::uint32_t BaudRate{};
    } Init{};
    void* hdmarx{};
    void* hdmatx{};
    std::uint32_t gState{HAL_UART_STATE_READY};
    std::uint32_t ErrorCode{};
};

extern UART_HandleTypeDef huart8;
extern UART_HandleTypeDef huart9;

extern "C" {
int HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef* uart, std::uint8_t* data, std::uint16_t size);
int HAL_UART_Transmit_DMA(UART_HandleTypeDef* uart, std::uint8_t* data, std::uint16_t size);
int HAL_UART_AbortReceive(UART_HandleTypeDef* uart);
int HAL_UART_AbortTransmit(UART_HandleTypeDef* uart);
int HAL_UARTEx_GetRxEventType(UART_HandleTypeDef* uart);
std::uint32_t HAL_GetTick(void);
}

#define __HAL_DMA_DISABLE_IT(handle, it) ((void)(handle), (void)(it))
