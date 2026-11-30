#include "Gimbal.hpp"
#include "dm_motor.hpp"
#include "irq_guard.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

Gimbal::Gimbal(DmMotor& pitch_motor, DmMotor& yaw_motor, Imu& imu) noexcept
    : imu_(imu), pitch_motor_(pitch_motor), yaw_motor_(yaw_motor) {}

void Gimbal::SetYawAngle(float angle_rad) {
    IrqGuard guard;
    targets_.yaw.mode = Mode::Angle;
    targets_.yaw.angle_rad = angle_rad;
}

void Gimbal::SetPitchAngle(float angle_rad) {
    IrqGuard guard;
    targets_.pitch.mode = Mode::Angle;
    targets_.pitch.angle_rad = angle_rad;
}

void Gimbal::SetYawSpeed(float speed_rad_s) {
    IrqGuard guard;
    targets_.yaw.mode = Mode::Speed;
    targets_.yaw.speed_rad_s = speed_rad_s;
}

void Gimbal::SetPitchSpeed(float speed_rad_s) {
    IrqGuard guard;
    targets_.pitch.mode = Mode::Speed;
    targets_.pitch.speed_rad_s = speed_rad_s;
}

void Gimbal::Yaw_FF(float speed_rad_s, float accel_rad_s2) {
    IrqGuard guard;
    targets_.yaw.ff_speed_rad_s = speed_rad_s;
    targets_.yaw.ff_accel_rad_s2 = accel_rad_s2;
}

void Gimbal::Pitch_FF(float speed_rad_s, float accel_rad_s2) {
    IrqGuard guard;
    targets_.pitch.ff_speed_rad_s = speed_rad_s;
    targets_.pitch.ff_accel_rad_s2 = accel_rad_s2;
}

void Gimbal::SetTargets(const Targets& targets) noexcept {
    IrqGuard guard;
    targets_ = targets;
}

Gimbal::Targets Gimbal::GetTargets() const {
    IrqGuard guard;
    return targets_;
}

PID_Gimbal::Feedback PID_Gimbal::GetFeedback() const noexcept {
    IrqGuard guard;
    return feedback_;
}

float PID_Gimbal::AccelerationTorque(float inertia_kg_m2, float accel_rad_s2) noexcept {
    if (!std::isfinite(inertia_kg_m2) || inertia_kg_m2 <= 0.0f || !std::isfinite(accel_rad_s2)) {
        return 0.0f;
    }
    constexpr float max_float = std::numeric_limits<float>::max();
    return std::clamp(inertia_kg_m2 * accel_rad_s2, -max_float, max_float);
}

void PID_Gimbal::Init() {
    IrqGuard guard;
    yaw_angle_pid_.Reset();
    pitch_angle_pid_.Reset();
    yaw_speed_pid_.Reset();
    pitch_speed_pid_.Reset();
}

void PID_Gimbal::TickAxis(DmMotor& motor, PositionalPID& angle_pid, PositionalPID& speed_pid,
                          const AxisTarget& target, float angle_rad, float speed_rad_s,
                          float inertia_kg_m2, bool at_lower, bool at_upper) noexcept {
    if (target.mode == Mode::Idle) {
        angle_pid.Reset();
        speed_pid.Reset();
        motor.setTorque(0.0f);
        return;
    }

    float speed_target = target.speed_rad_s;
    float torque_ff = 0.0f;
    if (target.mode == Mode::Angle) {
        speed_target = angle_pid.Calculate(target.angle_rad, angle_rad) + target.ff_speed_rad_s;
        torque_ff = AccelerationTorque(inertia_kg_m2, target.ff_accel_rad_s2);
    }

    // Torque commands and the encoder use the motor's positive direction.
    if (at_lower) {
        speed_target = std::max(0.0f, speed_target);
        torque_ff = std::max(0.0f, torque_ff);
    }
    if (at_upper) {
        speed_target = std::min(0.0f, speed_target);
        torque_ff = std::min(0.0f, torque_ff);
    }

    float torque = speed_pid.CalculateWithFeedforward(speed_target, speed_rad_s, torque_ff);
    if ((at_lower && torque < 0.0f) || (at_upper && torque > 0.0f)) {
        speed_pid.Reset();
        torque = 0.0f;
    }
    motor.setTorque(torque);
}

void PID_Gimbal::Tick() {
    //loop中完成imu采样，在tick开始时算出当前姿态
    auto imu_feedback = imu_.feedback();
    const auto& rates = imu_feedback.gyro_rad_s;
    const auto gyro = FusionRemap(FusionVector{{rates[0], rates[1], rates[2]}}, mounting).axis;
    const auto targets = GetTargets();
    fusion.update(imu_feedback);
    const auto attitude = fusion.eular();
    const bool imu_ready = imu_feedback.valid &&
                           HAL_GetTick() - imu_feedback.last_update_ms < Imu::default_timeout_ms;
    if (!imu_ready || !attitude.valid) {
        Init();
        yaw_motor_.setTorque(0.0f);
        pitch_motor_.setTorque(0.0f);
        return;
    }
    {
        IrqGuard guard;
        feedback_ = {attitude.yaw_rad, gyro.z, attitude.pitch_rad, gyro.y};
    }
    TickAxis(yaw_motor_, yaw_angle_pid_, yaw_speed_pid_, targets.yaw, attitude.yaw_rad, gyro.z,
             inertia_.yaw_kg_m2);

    auto pitch_target = targets.pitch;
    bool at_lower = false;
    bool at_upper = false;
    if (pitch_target.mode != Mode::Idle &&
        (std::isfinite(pitch_encoder_lower_rad_) || std::isfinite(pitch_encoder_upper_rad_))) {
        const auto encoder = pitch_motor_.feedback();
        if (!encoder.valid || !std::isfinite(encoder.multi_turn_rad) ||
            HAL_GetTick() - encoder.last_rx_ms > pitch_encoder_timeout_ms_) {
            pitch_target.mode = Mode::Idle;
        } else {
            at_lower = encoder.multi_turn_rad <= pitch_encoder_lower_rad_;
            at_upper = encoder.multi_turn_rad >= pitch_encoder_upper_rad_;
        }
    }
    TickAxis(pitch_motor_, pitch_angle_pid_, pitch_speed_pid_, pitch_target, attitude.pitch_rad, gyro.y,
             inertia_.pitch_kg_m2, at_lower, at_upper);
}
