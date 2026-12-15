#pragma once

#include "referee_protocol.hpp"
#include "usart.h"
#include "referee_build_config.hpp"

#include <array>
#include <cstdint>
#include <span>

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
    static constexpr std::uint8_t kTxQueueDepth = 4U;

    struct TxStats {
        std::uint32_t queued{};
        std::uint32_t sent{};
        std::uint32_t queue_full{};
        std::uint32_t rate_limited{};
        std::uint32_t invalid{};
        std::uint32_t link_rejected{};
        std::uint32_t errors{};
    };

    struct Probe {
        UART_HandleTypeDef* uart{};
        LinkMode mode{};
        bool registered{};
        bool ready{};
        std::uint32_t last_rx_ms{};
        std::uint32_t remote_last_rx_ms{};
        std::uint32_t uart_errors{};
        std::uint32_t rearm_errors{};
        ParserStats parser{};
        DecodeStats decoder{};
        TxStats tx{};
        RefereeData data{};
    };

    explicit RefereeService(RefereePortBinding binding) noexcept;
    RefereeService(const RefereeService&) = delete;
    RefereeService& operator=(const RefereeService&) = delete;
    ~RefereeService() noexcept;

    bool init() noexcept;
    void poll() noexcept;
    [[nodiscard]] Probe probe() const noexcept;
    [[nodiscard]] bool online(std::uint32_t timeout_ms) const noexcept;
    [[nodiscard]] bool remoteOnline(std::uint32_t timeout_ms) const noexcept;

    // Robot -> referee interfaces. All are non-blocking queue enqueue operations.
    // Standard link (UART8): 0x0301 / 0x0305 / 0x0307 / 0x0308.
    // Video link (UART9): 0x0310 only.
    bool deleteLayer(InteractionTarget target, std::uint8_t layer) noexcept;
    bool deleteAllLayers(InteractionTarget target) noexcept;
    bool drawFigures(InteractionTarget target, std::span<const Graphic> figures) noexcept;
    bool drawCharacter(InteractionTarget target, const Graphic& graphic,
                       std::span<const std::uint8_t> utf16le) noexcept;
    bool sendSentryCommand(InteractionTarget target, std::uint32_t command) noexcept;
    bool sendRadarCommand(InteractionTarget target, const RadarCommandData& command) noexcept;
    bool sendRobotToRobot(InteractionTarget target, std::uint16_t sub_id,
                          std::span<const std::uint8_t> payload) noexcept;
    bool sendMapRobotData(const MapRobotData& data) noexcept;
    bool sendMapPath(const MapPathData& data) noexcept;
    bool sendCustomMessage(std::uint16_t sender_id, std::uint16_t receiver_id,
                           std::span<const std::uint8_t> utf16le) noexcept;
    bool sendVideoCustomData(std::span<const std::uint8_t> data) noexcept;

private:
    static void rxTrampoline(void* context, UART_HandleTypeDef* uart,
                             std::uint16_t size) noexcept;
    static void errorTrampoline(void* context, UART_HandleTypeDef* uart) noexcept;
    static void frameTrampoline(void* context, const FrameView& frame) noexcept;
    static void remoteTrampoline(void* context, const RemoteControlState& remote) noexcept;
    static void txCompleteTrampoline(void* context, UART_HandleTypeDef* uart) noexcept;

    void onRxEvent(UART_HandleTypeDef* uart, std::uint16_t size) noexcept;
    void onError(UART_HandleTypeDef* uart) noexcept;
    void onFrame(const FrameView& frame) noexcept;
    void onRemote(const RemoteControlState& remote) noexcept;
    void onTxComplete(UART_HandleTypeDef* uart) noexcept;
    bool arm() noexcept;
    bool enqueueFrame(std::uint16_t cmd_id, std::span<const std::uint8_t> data) noexcept;
    bool sendInteraction(std::uint16_t subcommand, InteractionTarget target,
                         std::span<const std::uint8_t> content) noexcept;
    void startNextTxLocked() noexcept;
    void noteInvalidTx() noexcept;

    UART_HandleTypeDef* uart_{};
    const LinkMode mode_{};
    std::uint8_t port_id_{0xFFU};
    bool ready_{};
    std::uint32_t last_rx_ms_{};
    std::uint32_t remote_last_rx_ms_{};
    std::uint32_t uart_errors_{};
    std::uint32_t rearm_errors_{};
    FrameParser parser_;
    DecodeStats decoder_{};
    TxStats tx_stats_{};
    RefereeData data_{};
    std::uint8_t tx_head_{};
    std::uint8_t tx_tail_{};
    std::uint8_t tx_count_{};
    std::uint8_t tx_inflight_{0xFFU};
    std::uint8_t tx_seq_{};
    std::array<std::uint32_t, 5> tx_last_ms_{};
    std::array<bool, 5> tx_has_sent_{};
    bool tx_error_pending_{};
    bool rx_error_pending_{};
    volatile bool rx_armed_{};
    std::uint32_t rx_rearm_attempt_ms_{};
};

}  // namespace referee
