#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>

namespace referee {

inline constexpr std::uint8_t kSof = 0xA5U;
inline constexpr std::size_t kMaxDataLength = 300U;
inline constexpr std::size_t kMaxFrameLength = 5U + 2U + kMaxDataLength + 2U;
inline constexpr std::size_t kInteractionHeaderLength = 6U;
inline constexpr std::size_t kMaxInteractionPayload = 112U;
inline constexpr std::size_t kMaxInteractionDataLength =
    kInteractionHeaderLength + kMaxInteractionPayload;
inline constexpr std::size_t kInteractionDataLength = kMaxInteractionDataLength;
inline constexpr std::size_t kVideoCommandLength = 60U;
inline constexpr std::size_t kRemoteFrameLength = 21U;
inline constexpr std::uint8_t kRemoteSof0 = 0xA9U;
inline constexpr std::uint8_t kRemoteSof1 = 0x53U;
inline constexpr std::size_t kKnownCommandCount = 22U;

enum class LinkMode : std::uint8_t {
    Standard,
    Video,
};

struct FrameView {
    std::uint8_t sequence{};
    std::uint16_t command{};
    std::span<const std::uint8_t> data{};
};

struct RemoteControlState;

struct ParserStats {
    std::uint32_t frames{};
    std::uint32_t header_crc_errors{};
    std::uint32_t frame_crc_errors{};
    std::uint32_t length_errors{};
    std::uint32_t resync_bytes{};
    std::uint32_t remote_frames{};
    std::uint32_t remote_crc_errors{};
};

std::uint8_t crc8(std::span<const std::uint8_t> bytes) noexcept;
std::uint16_t crc16(std::span<const std::uint8_t> bytes) noexcept;

class FrameParser {
public:
    using FrameCallback = void (*)(void*, const FrameView&) noexcept;
    using RemoteCallback = void (*)(void*, const RemoteControlState&) noexcept;

    explicit FrameParser(LinkMode mode = LinkMode::Standard) noexcept : mode_(mode) {}
    void feed(std::span<const std::uint8_t> bytes, void* context,
              FrameCallback callback,
              RemoteCallback remote_callback = nullptr) noexcept;
    void reset() noexcept { used_ = 0U; }
    [[nodiscard]] ParserStats stats() const noexcept { return stats_; }

private:
    void consumeByte(std::uint8_t byte, void* context, FrameCallback callback,
                     RemoteCallback remote_callback) noexcept;
    void discard(std::size_t count) noexcept;

    std::array<std::uint8_t, kMaxFrameLength> buffer_{};
    std::size_t used_{};
    ParserStats stats_{};
    LinkMode mode_{LinkMode::Standard};
};

struct GameStatus {
    std::uint8_t game_type{};
    std::uint8_t game_progress{};
    std::uint16_t stage_remain_time{};
    std::uint64_t unix_timestamp{};
};

struct GameResult {
    std::uint8_t winner{};
};

struct GameRobotHp {
    std::uint16_t ally_1_robot_hp{};
    std::uint16_t reserved{};
    std::uint16_t ally_3_robot_hp{};
    std::uint16_t ally_4_robot_hp{};
    std::int16_t damage_difference{};
    std::uint16_t ally_7_robot_hp{};
    std::uint16_t outpost_r_hp{};
    std::uint16_t ally_base_hp{};
    std::uint16_t outpost_b_hp{};
    std::uint16_t enemy_base_hp{};
    std::uint16_t ally_control_degree{};
    std::uint16_t enemy_control_degree{};
};

struct EventData {
    std::uint32_t event_data{};
    std::uint32_t event_data_2{};
};

struct RefereeWarning {
    std::uint8_t level{};
    std::uint8_t offending_robot_id{};
    std::uint8_t count{};
};

struct DartInfo {
    std::uint8_t remaining_time{};
    std::uint16_t info{};
};

struct RobotStatus {
    std::uint8_t robot_id{};
    std::uint8_t robot_level{};
    std::uint16_t current_hp{};
    std::uint16_t maximum_hp{};
    std::uint16_t shooter_barrel_cooling_value{};
    std::uint16_t shooter_barrel_heat_limit{};
    std::uint16_t chassis_power_limit{};
    float bullet_speed_limit{};
    std::uint8_t power_management_outputs{};
};

struct PowerHeatData {
    std::uint16_t reserved_0{};
    std::uint16_t reserved_1{};
    float reserved_2{};
    std::uint16_t buffer_energy{};
    std::uint16_t shooter_17mm_barrel_heat{};
    std::uint16_t shooter_42mm_barrel_heat{};
};

struct RobotPosition {
    float x{};
    float y{};
    float angle{};
};

struct Buff {
    std::uint8_t recovery_buff{};
    std::uint16_t cooling_buff{};
    std::uint8_t defence_buff{};
    std::uint8_t vulnerability_buff{};
    std::uint16_t attack_buff{};
};

struct HurtData {
    std::uint8_t armor_id{};
    std::uint8_t hp_deduction_reason{};
    std::uint16_t hit_sequence{};
    std::int16_t hit_position_x{};
    std::int16_t hit_position_y{};
};

struct ShootData {
    std::uint8_t bullet_type{};
    std::uint8_t shooter_number{};
    std::uint8_t launching_frequency{};
    float initial_speed{};
};

struct ProjectileAllowance {
    std::uint16_t projectile_allowance_17mm{};
    std::uint16_t projectile_allowance_42mm{};
    std::uint16_t remaining_gold_coin{};
    std::uint16_t projectile_allowance_fortress{};
};

struct RfidStatus {
    std::uint32_t status{};
    std::uint16_t status_2{};
};

struct DartClientCommand {
    std::uint8_t launch_opening_status{};
    std::uint8_t reserved{};
    std::uint16_t target_change_time{};
    std::uint16_t latest_launch_command_time{};
};

struct GroundRobotPosition {
    float heavyengineer_x{};
    float heavyengineer_y{};
    float reserved_0{};
    float reserved_1{};
    float standard_3_x{};
    float standard_3_y{};
    float standard_4_x{};
    float standard_4_y{};
    float reserved_2{};
    float reserved_3{};
};

struct RadarMarkData {
    std::uint16_t mark_progress{};
};

struct SentryInfo {
    std::uint32_t info{};
    std::uint16_t info_2{};
    std::uint64_t info_3{};
};

struct RadarInfo {
    std::uint8_t info{};
    std::uint8_t info_2{};
    std::uint16_t fortify_center_x{};
    std::uint16_t fortify_center_y{};
    std::uint16_t fortify_radius{};
};

struct Graphic {
    std::array<std::uint8_t, 3> name{};
    std::uint8_t operate_type{};
    std::uint8_t figure_type{};
    std::uint8_t layer{};
    std::uint8_t color{};
    std::uint16_t details_a{};
    std::uint16_t details_b{};
    std::uint16_t width{};
    std::uint16_t start_x{};
    std::uint16_t start_y{};
    std::uint16_t details_c{};
    std::uint16_t details_d{};
    std::uint16_t details_e{};
};

enum class InteractionKind : std::uint8_t {
    Unknown,
    LayerDelete,
    DrawFigures,
    CustomCharacter,
    SentryCommand,
    RadarCommand,
    RobotToRobot,
};

struct InteractionData {
    std::uint16_t subcommand{};
    std::uint16_t sender_id{};
    std::uint16_t receiver_id{};
    InteractionKind kind{InteractionKind::Unknown};
    std::uint8_t payload_length{};
    std::array<std::uint8_t, kMaxInteractionPayload> raw_payload{};
    std::uint8_t delete_type{};
    std::uint8_t layer{};
    std::uint8_t figure_count{};
    std::array<Graphic, 7> figures{};
    Graphic character_graphic{};
    std::array<std::uint8_t, 30> character_data{};
    std::uint32_t sentry_command{};
    std::uint8_t radar_command{};
    std::uint8_t password_command{};
    std::array<std::uint8_t, 6> password{};
    std::uint8_t armor_fortify_command{};
    std::uint16_t fortify_center_x{};
    std::uint16_t fortify_center_y{};
};

struct MapInteraction {
    float target_position_x{};
    float target_position_y{};
    std::uint8_t keyboard{};
    std::uint8_t target_robot_id{};
    std::uint16_t source_id{};
};

struct VideoCustomCommand {
    std::array<std::uint8_t, kVideoCommandLength> data{};
};

// VT03/VT13 video-link keyboard/mouse control (21-byte 0xA9 0x53 frame).
struct KeyboardMouseControl {
    std::int32_t mouse_x{};
    std::int32_t mouse_y{};
    std::int32_t mouse_z{};
    bool left_button_down{};
    bool right_button_down{};
    bool middle_button_down{};
    std::uint32_t keyboard_value{};
};

struct RemoteControlState {
    std::uint16_t right_horizontal_raw{};
    std::uint16_t right_vertical_raw{};
    std::uint16_t left_vertical_raw{};
    std::uint16_t left_horizontal_raw{};
    std::uint16_t wheel_raw{};
    std::uint8_t switch_pos{};
    bool pause{};
    bool custom_left{};
    bool custom_right{};
    bool trigger{};
    KeyboardMouseControl keyboard_mouse{};
};

struct RefereeData {
    bool has_game_status{};
    bool has_game_result{};
    bool has_game_robot_hp{};
    bool has_event_data{};
    bool has_warning{};
    bool has_dart_info{};
    bool has_robot_status{};
    bool has_power_heat{};
    bool has_robot_position{};
    bool has_buff{};
    bool has_hurt{};
    bool has_shoot{};
    bool has_projectile_allowance{};
    bool has_rfid_status{};
    bool has_dart_client_command{};
    bool has_ground_robot_position{};
    bool has_radar_mark{};
    bool has_sentry_info{};
    bool has_radar_info{};
    bool has_interaction{};
    bool has_map_interaction{};
    bool has_video_command{};
    bool has_remote_control{};

    GameStatus game_status{};
    GameResult game_result{};
    GameRobotHp game_robot_hp{};
    EventData event_data{};
    RefereeWarning warning{};
    DartInfo dart_info{};
    RobotStatus robot_status{};
    PowerHeatData power_heat{};
    RobotPosition robot_position{};
    Buff buff{};
    HurtData hurt{};
    ShootData shoot{};
    ProjectileAllowance projectile_allowance{};
    RfidStatus rfid_status{};
    DartClientCommand dart_client_command{};
    GroundRobotPosition ground_robot_position{};
    RadarMarkData radar_mark{};
    SentryInfo sentry_info{};
    RadarInfo radar_info{};
    InteractionData interaction{};
    MapInteraction map_interaction{};
    VideoCustomCommand video_command{};
    RemoteControlState remote_control{};
};

struct InteractionTarget {
    std::uint16_t sender_id{};
    std::uint16_t receiver_id{};
};

struct RadarCommandData {
    std::uint8_t radar_cmd{};
    std::uint8_t password_command{};
    std::array<std::uint8_t, 6> password{};
    std::uint8_t armor_fortify_command{};
    std::uint16_t fortify_center_x{};
    std::uint16_t fortify_center_y{};
};

struct MapRobotData {
    std::uint16_t opponent_heavyengineer_x{};
    std::uint16_t opponent_heavyengineer_y{};
    std::uint16_t reserved_0{};
    std::uint16_t reserved_1{};
    std::uint16_t opponent_infantry_3_x{};
    std::uint16_t opponent_infantry_3_y{};
    std::uint16_t opponent_infantry_4_x{};
    std::uint16_t opponent_infantry_4_y{};
    std::uint16_t reserved_2{};
    std::uint16_t reserved_3{};
    std::uint16_t opponent_sentry_x{};
    std::uint16_t opponent_sentry_y{};
    std::uint16_t ally_heavy_x{};
    std::uint16_t ally_heavy_y{};
    std::uint16_t reserved_4{};
    std::uint16_t reserved_5{};
    std::uint16_t ally_infantry_3_x{};
    std::uint16_t ally_infantry_3_y{};
    std::uint16_t ally_infantry_4_x{};
    std::uint16_t ally_infantry_4_y{};
    std::uint16_t reserved_6{};
    std::uint16_t reserved_7{};
    std::uint16_t ally_sentry_x{};
    std::uint16_t ally_sentry_y{};
};

struct MapPathData {
    std::uint8_t intention{};
    std::uint16_t start_x{};
    std::uint16_t start_y{};
    std::array<std::int8_t, 49> delta_x{};
    std::array<std::int8_t, 49> delta_y{};
    std::uint16_t sender_id{};
};

struct DecodeStats {
    std::uint32_t accepted{};
    std::uint32_t unknown_commands{};
    std::uint32_t unsupported_for_link{};
    std::uint32_t payload_length_errors{};
};

enum class DecodeResult : std::uint8_t {
    Accepted,
    Unknown,
    Unsupported,
    InvalidLength,
};

DecodeResult decode(const FrameView& frame, LinkMode mode, RefereeData& data) noexcept;

// Robot -> referee frame encoding.
std::size_t encodeFrame(std::uint16_t cmd_id, std::uint8_t sequence,
                        std::span<const std::uint8_t> data,
                        std::span<std::uint8_t> out) noexcept;
bool encodeGraphic(const Graphic& graphic, std::span<std::uint8_t, 15> out) noexcept;

}  // namespace referee
