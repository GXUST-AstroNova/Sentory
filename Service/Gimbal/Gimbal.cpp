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
    switch (targets.yaw.mode) {
        case Mode::Idle:
            yaw_angle_pid_.Reset();
            yaw_speed_pid_.Reset();
            yaw_motor_.setTorque(0.0f);
            break;
        case Mode::Angle: {
            const float speed_target = yaw_angle_pid_.Calculate(targets.yaw.angle_rad, attitude.yaw_rad) +
                                       targets.yaw.ff_speed_rad_s;
            const float torque_ff = AccelerationTorque(inertia_.yaw_kg_m2, targets.yaw.ff_accel_rad_s2);
            yaw_motor_.setTorque(yaw_speed_pid_.CalculateWithFeedforward(speed_target, gyro.z, torque_ff));
            break;
        }
        case Mode::Speed:
            yaw_motor_.setTorque(yaw_speed_pid_.Calculate(targets.yaw.speed_rad_s, gyro.z));
            break;
    }
    switch (targets.pitch.mode) {
        case Mode::Idle:
            pitch_angle_pid_.Reset();
            pitch_speed_pid_.Reset();
            pitch_motor_.setTorque(0.0f);
            break;
        case Mode::Angle: {
            const float speed_target = pitch_angle_pid_.Calculate(targets.pitch.angle_rad, attitude.pitch_rad) +
                                       targets.pitch.ff_speed_rad_s;
            const float torque_ff = AccelerationTorque(inertia_.pitch_kg_m2, targets.pitch.ff_accel_rad_s2);
            pitch_motor_.setTorque(pitch_speed_pid_.CalculateWithFeedforward(speed_target, gyro.y, torque_ff));
            break;
        }
        case Mode::Speed:
            pitch_motor_.setTorque(pitch_speed_pid_.Calculate(targets.pitch.speed_rad_s, gyro.y));
            break;
    }
}
