#include "Shooter.hpp"

#include "irq_guard.hpp"
#include "main.h"

#include <cmath>

void Shooter::Init() noexcept {
    motor_.init();     // 返回值按现状约定不检查
    motor_.enable();
}

void Shooter::SetFire(bool fire) noexcept {
    IrqGuard guard;
    fire_ = fire;
}

void Shooter::SetHeat(std::uint16_t remain_heat) noexcept {
    IrqGuard guard;
    heat_ = remain_heat;
}

void Shooter::Tick() noexcept {
    const std::uint32_t now = HAL_GetTick();
    const auto fb = motor_.feedback();
    const bool fresh = fb.valid && now - fb.last_rx_ms <= feedback_timeout_ms;
    bool fire;
    std::uint16_t heat;
    {
        IrqGuard guard;
        fire = fire_;
        heat = heat_;
    }

    float target = 0.0f;
    bool reduced = false;
    // 热量三档：< 29 禁止发射；[29, 80) 削减；>= 80 正常
    const bool heat_allowed = heat >= heat_allow_at_least;
    const bool firing = fire && heat_allowed;        // 真正在发射；禁止发射时等同空闲
    const bool heat_blocked = fire && !heat_allowed;
    switch (state_) {
    case State::Reversing:
        motor_.setTorque(-reverse_torque_nm);   // DmMotor::setTorque → setMit 只填 torque_ff，纯力矩
        if (now - state_enter_ms_ >= reverse_duration_ms) {
            state_ = State::Normal;              // 反转结束，计时清零
            stall_start_ms_ = now;
        }
        break;
    case State::Normal:
    case State::Stalling:
        if (firing) {
            reduced = heat < heat_reduce_below;
            target = reduced ? reduced_speed_rad_s : normal_speed_rad_s;
        }
        motor_.setMit({.velocity_rad_s = target, .kp = 0.0f, .kd = velocity_kd,
                       .torque_ff_nm = firing ? feedforward_nm : 0.0f});
        // 堵转判定：只在真正发射且反馈新鲜时进行
        const bool blocked = firing && fresh &&
                             std::fabs(fb.torque_nm) > stall_torque_nm &&
                             std::fabs(fb.velocity_rad_s) < stall_speed_rad_s;
        if (!blocked) {
            state_ = State::Normal;
            stall_start_ms_ = now;               // 重新起算
        } else if (state_ == State::Normal) {
            state_ = State::Stalling;
            stall_start_ms_ = now;
        } else if (now - stall_start_ms_ >= stall_confirm_ms) {
            state_ = State::Reversing;
            state_enter_ms_ = now;
        }
        break;
    }
    {
        IrqGuard guard;
        status_ = {   // 探针快照，字段顺序与 Status 声明一致
            .target_rad_s = target,
            .torque_nm = fb.torque_nm,
            .speed_rad_s = fb.velocity_rad_s,
            .heat = heat,
            .fire = fire,
            .reduced = reduced,
            .heat_blocked = heat_blocked,
            .stalling = state_ == State::Stalling,
            .reversing = state_ == State::Reversing,
            .stall_ms = state_ == State::Stalling ? now - stall_start_ms_ : 0U,
        };
    }
}

Shooter::Status Shooter::status() const noexcept {
    IrqGuard guard;
    return status_;
}
