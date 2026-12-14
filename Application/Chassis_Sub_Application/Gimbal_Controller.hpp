#pragma once
#include "pid.hpp"
#include <cstdint>
#include <limits>

struct Ctrl_By_Gimbal;
class OmniChassis;
class DmMotor;

class Gimbal_Controller {
public:
    Gimbal_Controller(OmniChassis& chassis, DmMotor& yaw_motor) noexcept
        : chassis_(chassis), yaw_motor_(yaw_motor) {}
    void loop(Ctrl_By_Gimbal cmd);
    // 从当前角到目标角的有符号最短角差，单位 rad，范围 [-π, π)。
    [[nodiscard]] static float shortestAngleError(float current_rad, float target_rad) noexcept;
    // 探针：最近一拍控制器对底盘目标的处理结果，供上层组装状态报文。
    struct Status {
        // 云台偏角：由 yaw 电机编码器单圈角度换算的有符号最短角差，范围 [-π, π)，单位 rad。
        // 只取决于编码器，与状态机、指令模式无关；编码器不可用（反馈无效 / 超时 / 非有限）时为 NaN。
        float yaw_error_rad{std::numeric_limits<float>::quiet_NaN()};
        bool spin_reduced{};    // Spin 状态下自旋角速度被平移指令削减，或被 minium_spin_rad_s 钳位
        // 期望运动（cmd.mode ∈ [1,3]）但本拍目标未被采纳：编码器不可用、平移指令非有限，
        // 或 OmniChassis::SetTarget 拒绝（目前仅非有限值时拒绝，作为兜底保留）。
        bool target_rejected{};
    };
    [[nodiscard]] Status status() const noexcept;
private:
    enum class State : std::uint8_t { Stopped = 0, Follow = 1, Translate = 2, Spin = 3 };
    void transitionTo(State next, std::uint32_t now) noexcept;
    // 自旋削减量由 yawRate_gain 每拍算一次后传入，避免两次求值之间被 1 kHz 中断改掉。
    float yawRate(float yaw_error, std::uint32_t now, float gain) noexcept;
    // 读 vx/vy 环的目标与实测（由 1 kHz 中断推进），内部关中断。
    float yawRate_gain(Ctrl_By_Gimbal cmd) const noexcept;
    static constexpr float spin_base_rad_s = 9.0f;
    static constexpr float spin_frequency_hz = 2.0f;
    static constexpr float spin_amplitude_rad_s = 1.0f;
    static constexpr float yaw_deadband_rad = 0.035f;
    static constexpr float encoder_sign = 1.0f;
    static constexpr float encoder_zero_rad = 0.0f;
    static constexpr std::uint32_t yaw_timeout_ms = 100;
    static constexpr float linear_gain_rate = 1.0f;
    static constexpr float linear_base_gain_rate = 1.1f;
    static constexpr float minium_spin_rad_s = 0.5f;
    State state_{State::Stopped};
    // kp, ki, kd, integral limit, nominal dt (s), yaw rate limit (rad/s).
    PositionalPID follow_pid_{5.0f, 0.0f, 0.0f, 0.0f, 0.001f, 20.0f};
    float spin_phase_rad_{};
    std::uint32_t last_spin_ms_{};
    OmniChassis& chassis_;
    DmMotor& yaw_motor_;
    Status status_{};
};
