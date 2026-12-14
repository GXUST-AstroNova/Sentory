#pragma once

#include "dm_motor.hpp"
#include <cstdint>

// 底盘侧发射机构业务层服务：唯一持有发射电机下发指针。
// 目标速度走 DM 电机 MIT 速度模式（kp = 0、kd 作速度增益），堵转时切纯力矩反转。
class Shooter {
public:
    // 显式构造，便于人工核对（设计思路.md）。
    explicit Shooter(DmMotor& motor) noexcept : motor_(motor) {}

    // 上电注册并使能电机；返回值按现状约定不检查。
    void Init() noexcept;

    // 1 kHz 调用（TIM7，ChassisApp::Tick）：按 fire/heat 下发目标，做堵转判定与反转。
    void Tick() noexcept;

    // 发射允许：由应用层综合云台反馈与上位机指令后传入。
    void SetFire(bool fire) noexcept;

    // 预留的热量接口：传**剩余热量** = 热量上限 − 当前热量（与参考实现同语义）。
    void SetHeat(std::uint16_t remain_heat) noexcept;

    // 探针结构体（设计思路.md：提供用于读取内部变量及持有对象的探针结构体变量）。
    struct Status {
        float target_rad_s{};
        float torque_nm{};
        float speed_rad_s{};
        std::uint16_t heat{};
        bool fire{};
        bool reduced{};
        bool heat_blocked{};   // fire 为真但剩余热量 < heat_allow_at_least，本拍禁止发射
        bool stalling{};
        bool reversing{};
        std::uint32_t stall_ms{};
    };
    [[nodiscard]] Status status() const noexcept;

private:
    enum class State : std::uint8_t { Normal, Stalling, Reversing };

    static constexpr float normal_speed_rad_s = 10.0f;          // 现状值，保持不变
    static constexpr float reduced_speed_rad_s = 3.14159265f;   // 参考实现的 1π
    static constexpr std::uint16_t heat_allow_at_least = 29;    // 剩余热量低于它就禁止发射（参考实现）
    static constexpr std::uint16_t heat_reduce_below = 80;      // 剩余热量低于它就削减（参考实现）
    static constexpr std::uint16_t heat_unknown = 0xFFFFU;      // 未接来源时的初值：不削减、不禁止
    static constexpr float velocity_kd = 5.0f;                  // 现状 MIT 参数
    static constexpr float feedforward_nm = 1.0f;               // 现状发射时的力矩前馈
    static constexpr float stall_torque_nm = 5.0f;              // 用户给定门限
    static constexpr float stall_speed_rad_s = 0.1f;            // 参考实现的低转速门限
    static constexpr std::uint32_t stall_confirm_ms = 500;      // 用户确认的持续时长
    static constexpr float reverse_torque_nm = 0.5f;            // 参考实现 T_agi = -0.5f
    static constexpr std::uint32_t reverse_duration_ms = 200;   // 用户给定 0.2 s
    static constexpr std::uint32_t feedback_timeout_ms = 100;

    DmMotor& motor_;
    State state_{State::Normal};
    bool fire_{};
    std::uint16_t heat_{heat_unknown};
    std::uint32_t state_enter_ms_{};
    std::uint32_t stall_start_ms_{};
    Status status_{};
};
