#include "GimbalDebug.hpp"

#ifdef Gimbal_Pid_Debug
#include <algorithm>
#include <cmath>
#include <limits>

namespace {
constexpr float kPi = 3.14159265358979323846f;

// 首尾半余弦包络：0 -> 1（fade 内）-> 1 -> 0（结束前 fade 内）。
float fadeWindow(float tau_s, float duration_s, float fade_s) noexcept {
    if (fade_s <= 0.0f) return 1.0f;
    if (tau_s < fade_s) return 0.5f - 0.5f * std::cos(kPi * tau_s / fade_s);
    const float tail = duration_s - tau_s;
    if (tail < fade_s) return 0.5f - 0.5f * std::cos(kPi * tail / fade_s);
    return 1.0f;
}

// 线性调频 f(t) = f0 + (f1 - f0)·t/T 的闭式相位，逐拍直接代入，不累加、不漂移。
float sweptPhase(float tau_s, float f0_hz, float f1_hz, float duration_s) noexcept {
    return 2.0f * kPi * (f0_hz * tau_s + (f1_hz - f0_hz) * tau_s * tau_s / (2.0f * duration_s));
}

// 起振包络 e(τ) 及其一、二阶导数：正弦跟踪要同时下发位置/速度/加速度，
// 前馈里必须带上包络的导数，否则起振瞬间的速度、加速度前馈会跳变。
struct Envelope {
    float e;
    float de;
    float dde;
};

Envelope fadeEnvelope(float tau_s, float fade_s) noexcept {
    if (fade_s <= 1.0e-4f || tau_s >= fade_s) return {1.0f, 0.0f, 0.0f};
    const float w = kPi / fade_s;
    return {0.5f - 0.5f * std::cos(w * tau_s),
            0.5f * w * std::sin(w * tau_s),
            0.5f * w * w * std::cos(w * tau_s)};
}
}

bool Gimbal_Debugger::isSweep() const noexcept {
    return mode_ == Mode::Yaw_Sweep || mode_ == Mode::Pitch_Sweep;
}

bool Gimbal_Debugger::isSine() const noexcept {
    return mode_ == Mode::Yaw_Sine || mode_ == Mode::Pitch_Sine;
}

Gimbal::AxisTarget Gimbal_Debugger::sineTarget(std::uint32_t now_ms) const noexcept {
    const float amp = std::isfinite(sine_.amplitude_rad) ? sine_.amplitude_rad : 0.0f;
    const float f = sine_.freq_hz > 0.01f ? sine_.freq_hz : 0.01f;
    const float fade = sine_.fade_s > 0.0f ? sine_.fade_s : 0.0f;
    const float w = 2.0f * kPi * f;
    const float tau = static_cast<float>(now_ms - sine_start_ms_) * 1.0e-3f;
    const auto env = fadeEnvelope(tau, fade);
    const float s = std::sin(w * tau);
    const float c = std::cos(w * tau);
    // θ = θc + A·e·sin(wt)
    // θ' = A·(e'·sin + e·w·cos)
    // θ''= A·(e''·sin + 2·e'·w·cos − e·w²·sin)
    return {.mode = Gimbal::Mode::Angle,
            .angle_rad = sine_center_rad_ + amp * env.e * s,
            .ff_speed_rad_s = amp * (env.de * s + env.e * w * c),
            .ff_accel_rad_s2 = amp * (env.dde * s + 2.0f * env.de * w * c - env.e * w * w * s)};
}

float Gimbal_Debugger::sweepTorque(std::uint32_t now_ms) {
    const float duration = sweep_.duration_s > 1.0f ? sweep_.duration_s : 1.0f;
    const float f0 = sweep_.f_start_hz > 0.1f ? sweep_.f_start_hz : 0.1f;
    const float f1 = sweep_.f_stop_hz > f0 ? sweep_.f_stop_hz : f0;
    const float fade = std::clamp(sweep_.fade_s, 0.0f, 0.5f * duration);
    // uint32 相减，HAL_GetTick 回绕时仍然正确。
    const float tau = static_cast<float>(now_ms - sweep_start_ms_) * 1.0e-3f;
    if (!std::isfinite(sweep_.torque_nm) || tau >= duration) {
        sweep_running_ = false;
        return 0.0f;
    }
    return sweep_.torque_nm * fadeWindow(tau, duration, fade) *
           std::sin(sweptPhase(tau, f0, f1, duration));
}

void Gimbal_Debugger::loop(const RcSnapshot& snapshot, std::uint32_t now_ms) {
    Gimbal::Targets targets{};

    if (isSine()) {
        auto& axis = (mode_ == Mode::Yaw_Sine) ? targets.yaw : targets.pitch;
        if (!snapshot.usable(step_channel_, now_ms)) {
            // 遥控失联：复位为 Idle，力矩归零，参考角作废。
            sine_running_ = false;
            trigger_prev_ = false;
            reference_rad_ = std::numeric_limits<float>::quiet_NaN();
            gimbal_.SetTargets(targets);
            return;
        }
        const bool trigger = snapshot.channels[step_channel_] > 1200U;
        if (trigger && !trigger_prev_) {
            // 以触发瞬间的当前角度为中心，避免起步时位置环把轴拉回 0。
            const auto euler = gimbal_.GetEuler();
            const float measured = (mode_ == Mode::Yaw_Sine) ? euler.yaw_rad : euler.pitch_rad;
            sine_center_rad_ = euler.valid ? measured : 0.0f;
            sine_start_ms_ = now_ms;
            sine_running_ = true;
        }
        if (!trigger) sine_running_ = false;
        trigger_prev_ = trigger;

        if (sine_running_) {
            axis = sineTarget(now_ms);
            reference_rad_ = axis.angle_rad;
        } else if (std::isfinite(reference_rad_)) {
            // 松杆：保持在上一次参考角，不再继续追正弦，也不回零。
            axis = {.mode = Gimbal::Mode::Angle, .angle_rad = reference_rad_};
        }
        gimbal_.SetTargets(targets);
        return;
    }

    if (isSweep()) {
        const bool usable = snapshot.usable(step_channel_, now_ms);
        if (!usable) {
            // 遥控失联：整帧目标复位为 Idle，力矩归零，本次扫频作废。
            sweep_running_ = false;
            trigger_prev_ = false;
            gimbal_.SetTargets(targets);
            return;
        }
        const bool trigger = snapshot.channels[step_channel_] > 1200U;
        if (trigger && !trigger_prev_) {
            sweep_start_ms_ = now_ms;
            sweep_running_ = true;
        }
        if (!trigger) {
            // 中途松杆：立即停止输出（Torque 模式保持 0 力矩）。
            sweep_running_ = false;
        }
        trigger_prev_ = trigger;

        auto& axis = (mode_ == Mode::Yaw_Sweep) ? targets.yaw : targets.pitch;
        axis = {.mode = Gimbal::Mode::Torque,
                .torque_nm = sweep_running_ ? sweepTorque(now_ms) : 0.0f};
        gimbal_.SetTargets(targets);
        return;
    }

    trigger_prev_ = false;
    if (snapshot.usable(step_channel_, now_ms)) {
        const auto raw = snapshot.channels[step_channel_];
        float target = 0.0f;
        if (raw > 1200) target = targ_;
        else if (raw < 800) target = -targ_;

        switch (mode_) {
        case Mode::Yaw_Angle:
            targets.yaw = {.mode = Gimbal::Mode::Angle, .angle_rad = target};
            break;
        case Mode::Yaw_Speed:
            targets.yaw = {.mode = Gimbal::Mode::Speed, .speed_rad_s = target};
            break;
        case Mode::Pitch_Angle:
            targets.pitch = {.mode = Gimbal::Mode::Angle, .angle_rad = target};
            break;
        case Mode::Pitch_Speed:
            targets.pitch = {.mode = Gimbal::Mode::Speed, .speed_rad_s = target};
            break;
        case Mode::Yaw_Sweep:
        case Mode::Pitch_Sweep:
        case Mode::Yaw_Sine:
        case Mode::Pitch_Sine:
            break; // 上面已分流
        }
    }
    gimbal_.SetTargets(targets);
}
#endif
