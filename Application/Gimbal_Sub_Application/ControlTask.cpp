#include "ControlTask.hpp"

#include <cmath>

namespace {
constexpr std::size_t pc_enable_channel = 7;
constexpr float switch_threshold = 0.25f;

#ifndef Gimbal_Pid_Debug
constexpr std::size_t yaw_channel = 0;
constexpr std::size_t vx_channel = 1;
constexpr std::size_t pitch_channel = 2;
constexpr std::size_t vy_channel = 3;
constexpr std::size_t mode_channel = 8;
constexpr float yaw_speed_limit_rad_s = 12.0f;
constexpr float pitch_angle_limit_rad = 0.4f;
constexpr float linear_speed_limit = 5.0f;

Ctrl_By_Gimbal chassisCommand(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept {
    if (!snapshot.usable(mode_channel, now_ms)) {
        return {};
    }

    Ctrl_By_Gimbal cmd{};
    cmd.vx = snapshot.Normalised(vx_channel) * linear_speed_limit;
    cmd.vy = snapshot.Normalised(vy_channel) * -linear_speed_limit;

    const float mode = snapshot.Normalised(mode_channel);
    if (mode > switch_threshold) {
        cmd.mode = 3;
    } else if (mode < -switch_threshold) {
        cmd.mode = 1;
    } else {
        cmd.mode = 2;
    }
    return cmd;
}

bool decodeAxisTarget(std::uint8_t mode, float angle, float speed, float accel,
                      Gimbal::AxisTarget& target) noexcept {
    switch (mode) {
    case 0:
        target = {.mode = Gimbal::Mode::Speed, .speed_rad_s = speed};
        return std::isfinite(speed);
    case 1:
        target = {.mode = Gimbal::Mode::Angle, .angle_rad = angle};
        return std::isfinite(angle);
    case 2:
        target = {.mode = Gimbal::Mode::Angle, .angle_rad = angle,
                  .ff_speed_rad_s = speed, .ff_accel_rad_s2 = accel};
        return std::isfinite(angle) && std::isfinite(speed) && std::isfinite(accel);
    default:
        return false;
    }
}
#endif
}

#ifndef Gimbal_Pid_Debug
Gimbal::Targets ControlTask::selectGimbalTargets(const RcSnapshot& snapshot, std::uint32_t now_ms,
                                                 bool pc_enabled,
                                                 const std::optional<Ctrl_By_PC>& pc_command) const noexcept {
    if (pc_enabled) {
        if (!pc_command) return {};

        const auto& cmd = *pc_command;
        Gimbal::Targets targets{};
        if (decodeAxisTarget(cmd.yaw_mode, cmd.yaw_angle, cmd.yaw_speed, cmd.yaw_accel, targets.yaw) &&
            decodeAxisTarget(cmd.pitch_mode, cmd.pitch_angle, cmd.pitch_speed, cmd.pitch_accel, targets.pitch)) {
            return targets;
        }
        return {};
    }

    if (snapshot.usable(pitch_channel, now_ms)) {
        return {
            .pitch = {.mode = Gimbal::Mode::Angle,
                      .angle_rad = snapshot.Normalised(pitch_channel) * -pitch_angle_limit_rad},
            .yaw = {.mode = Gimbal::Mode::Speed,
                    .speed_rad_s = snapshot.Normalised(yaw_channel) * -yaw_speed_limit_rad_s},
        };
    }

    // On RC loss, stop yaw and retain a pitch angle hold if one was active.
    Gimbal::Targets targets{};
    const auto pitch = gimbal_.GetTargets().pitch;
    if (pitch.mode == Gimbal::Mode::Angle) {
        targets.pitch = {.mode = Gimbal::Mode::Angle, .angle_rad = pitch.angle_rad};
    }
    return targets;
}
#endif

ControlTask::Output ControlTask::tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                                     [[maybe_unused]] const std::optional<Ctrl_By_PC>& pc_command) noexcept {
    const bool pc_enabled = snapshot.usable(pc_enable_channel, now_ms) &&
                            snapshot.Normalised(pc_enable_channel) > switch_threshold;
    Output output{};
#ifdef Gimbal_Pid_Debug
    if (pc_enabled) {
        gimbal_.SetTargets({});
    } else {
        step_.loop(snapshot.usable(debug_channel, now_ms) ? snapshot : RcSnapshot{});
        output.chassis_command = Ctrl_By_Gimbal{};
    }
#else
    if (!pc_enabled) output.chassis_command = chassisCommand(snapshot, now_ms);
    gimbal_.SetTargets(selectGimbalTargets(snapshot, now_ms, pc_enabled, pc_command));
#endif
    gimbal_.Tick();

    const auto measured = gimbal_.GetFeedback();
    output.feedback = {
        .enable = static_cast<std::uint8_t>(pc_enabled),
        .yaw_angle = measured.yaw_angle_rad,
        .yaw_speed = measured.yaw_speed_rad_s,
        .pitch_angle = measured.pitch_angle_rad,
        .pitch_speed = measured.pitch_speed_rad_s,
    };
    return output;
}
