#include "ControlTask.hpp"

#include <cmath>

namespace {
constexpr std::size_t pc_enable_channel = 7;
constexpr float switch_threshold = 0.25f;

#ifndef Gimbal_Pid_Debug
constexpr std::size_t yaw_channel = 0;
constexpr std::size_t vx_channel = 1;
constexpr std::size_t pitch_channel = 4;
constexpr std::size_t vy_channel = 3;
constexpr std::size_t mode_channel = 8;
constexpr float yaw_speed_limit_rad_s = 2.0f;
constexpr float pitch_angle_limit_rad = 0.4f;
constexpr float linear_speed_limit = 5.0f;

// 没有可用的遥控帧时返回空：宁可不发底盘指令，让底盘按 100 ms 超时自行停车，
// 也不要每拍发一帧全零——全零会被底盘当成“在线且 mode=0”，总线上还会多出 1 kHz 的零帧流。
std::optional<Ctrl_By_Gimbal> chassisCommand(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept {
    if (!snapshot.usable(mode_channel, now_ms)) {
        return std::nullopt;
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
        // 调试构建同样不发底盘指令：底盘按 100 ms 超时停车，总线上不出现零帧。
        step_.loop(snapshot, now_ms);
    }
#else
    // PC 接管期间与遥控不可用时都不发 0x220，云台板只保留 0x224 反馈。
    if (!pc_enabled) ;
    output.chassis_command = chassisCommand(snapshot, now_ms);
    gimbal_.SetTargets(selectGimbalTargets(snapshot, now_ms, false, pc_command));
#endif
    gimbal_.Tick();
    if(pc_enabled){
        left_motor_.setCurrentRaw(left_speed_controller_.Calculate(-targ,left_motor_.feedback().speed_rpm));
        right_motor_.setCurrentRaw(right_speed_controller_.Calculate(targ,right_motor_.feedback().speed_rpm));
    }else{
        left_motor_.setCurrentRaw(0);
        right_motor_.setCurrentRaw(0);
    }
    const auto quaternion = gimbal_.GetQuaternion().element;
    
    output.feedback = {
        .enable = static_cast<std::uint8_t>(pc_enabled),
        .timestamp = gimbal_.GetAttitudeSampleTimeMs(),
        .w = quaternion.w,
        .x = quaternion.x,
        .y = quaternion.y,
        .z = quaternion.z,
    };
    if(snapshot.Normalised(9)>switch_threshold){
        output.feedback.fire=1;
    }else{
        output.feedback.fire=0;
    }
    return output;
}
