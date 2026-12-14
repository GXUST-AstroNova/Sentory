#include "Gimbal_Controller.hpp"
#include "OmniChassis.hpp"
#include "RobotMessage.hpp"
#include "dm_motor.hpp"
#include "irq_guard.hpp"
#include "main.h"

#include <cmath>
#include <numbers>

float Gimbal_Controller::shortestAngleError(float current_rad, float target_rad) noexcept {
    constexpr float pi = std::numbers::pi_v<float>;
    const float error = std::remainder(target_rad - current_rad, 2.0f * pi);
    return error == pi ? -pi : error;
}

void Gimbal_Controller::transitionTo(State next, std::uint32_t now) noexcept {
    if (next == state_) return;
    if (state_ == State::Follow) follow_pid_.Reset();
    state_ = next;
    if (state_ == State::Spin) {
        spin_phase_rad_ = 0.0f;
        last_spin_ms_ = now;
    }
}
// 按平移误差与指令算自旋削减量。vx/vy 环的目标与实测由 1 kHz 中断推进，读时须关中断。
float Gimbal_Controller::yawRate_gain(Ctrl_By_Gimbal cmd) const noexcept {
    IrqGuard guard;
    const float error_x = chassis_.vx_pid_.target_ - chassis_.vx_pid_.measurement_ +
                          cmd.vx * linear_base_gain_rate;
    const float error_y = chassis_.vy_pid_.target_ - chassis_.vy_pid_.measurement_ +
                          cmd.vy * linear_base_gain_rate;
    return std::sqrt(error_x * error_x + error_y * error_y) * linear_gain_rate;
}

// gain 是本拍由 yawRate_gain 算好的削减量，避免两次求值之间被中断改掉。
float Gimbal_Controller::yawRate(float yaw_error, std::uint32_t now, float gain) noexcept {
    switch (state_) {
    case State::Stopped:
    case State::Translate:
        return 0.0f;
    case State::Follow:
        if (std::abs(yaw_error) <= yaw_deadband_rad) {
            follow_pid_.Reset();
            return 0.0f;
        }
        // In the gimbal frame the chassis heading is -yaw_error; alignment is zero.
        return follow_pid_.Calculate(0.0f, -yaw_error);
    case State::Spin: {
        constexpr float turn = 2.0f * std::numbers::pi_v<float>;
        const float dt_s = static_cast<float>(now - last_spin_ms_) * 0.001f;
        last_spin_ms_ = now;
        spin_phase_rad_ = std::fmod(spin_phase_rad_ + turn * spin_frequency_hz * dt_s, turn);
        return std::max(spin_base_rad_s + spin_amplitude_rad_s * std::sin(spin_phase_rad_) - gain,
                        minium_spin_rad_s);
    }
    }
    return 0.0f;
}

void Gimbal_Controller::loop(Ctrl_By_Gimbal cmd) {
    const auto yaw = yaw_motor_.feedback();
    const std::uint32_t now = HAL_GetTick();
    State next = static_cast<State>(cmd.mode);
    const bool yaw_available = yaw.valid && now - yaw.last_rx_ms <= yaw_timeout_ms &&
                               std::isfinite(yaw.single_turn_rad);
    // 云台偏角只取决于编码器，与状态机、指令模式无关；编码器不可用时为 NaN。
    // 之前在非 Follow/Translate/Spin 状态下被压成 0，会让上层看到“云台已对齐”。
    const float gimbal_offset = yaw_available
        ? shortestAngleError(0.0f, encoder_sign * (yaw.single_turn_rad - encoder_zero_rad))
        : std::numeric_limits<float>::quiet_NaN();
    float theta = 0.0f, vx = 0.0f, vy = 0.0f;
    bool command_rejected = false;
    if (std::isfinite(gimbal_offset) && next >= State::Follow && next <= State::Spin) {
        theta = gimbal_offset;
        const float c = std::cos(theta), s = std::sin(theta);
        vx = c * cmd.vx - s * cmd.vy;
        vy = s * cmd.vx + c * cmd.vy;
        if (!std::isfinite(vx) || !std::isfinite(vy)) {
            next = State::Stopped;
            command_rejected = true;   // 云台下发的平移指令本身非有限，本拍丢弃
        }
    } else {
        next = State::Stopped;
    }
    transitionTo(next, now);
    if (state_ == State::Stopped) vx = vy = 0.0f;
    const bool wants_motion = cmd.mode >= 1 && cmd.mode <= 3;
    const float gain = state_ == State::Spin ? yawRate_gain(cmd) : 0.0f;
    const float wz = yawRate(theta, now, gain);
    const bool accepted = chassis_.SetTarget(vx, vy, wz);
    // Spin 状态下：平移指令非零（gain > 0）即发生削减；raw 被 minium_spin_rad_s 钳位时 wz <= minium_spin_rad_s。
    // 保留钳位判据，spin_base_rad_s 未来调到 minium_spin_rad_s 附近时仍能报出来。非 Spin 状态一律报 false。
    const bool spin_reduced = state_ == State::Spin &&
                              (gain > 0.0f || wz <= minium_spin_rad_s);
    {
        IrqGuard guard;
        status_.yaw_error_rad = gimbal_offset;
        status_.spin_reduced = spin_reduced;
        status_.target_rejected = wants_motion &&
            (!yaw_available || command_rejected || !accepted);
    }
}

Gimbal_Controller::Status Gimbal_Controller::status() const noexcept {
    IrqGuard guard;
    return status_;
}
