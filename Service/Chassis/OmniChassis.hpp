#pragma once

#include "motor.hpp"
#include "pid.hpp"
#include <array>
#include <cstdint>

class OmniChassis {
public:
    // Left front, left rear, right rear, right front. +1 means positive motor
    // rotation drives along the counterclockwise tangent around the chassis.
    OmniChassis(Motor& m1, Motor& m2, Motor& m3, Motor& m4,
                std::array<std::int8_t, 4> motor_signs);
    void Init();
    void Tick(); // Call at 1 kHz, before submitting the motor group commands.
    // Right-handed body frame: +x forward, +y left, +z up; positive yaw is CCW from above.
    bool SetTarget(float vx_mps, float vy_mps, float wz_rad_s);
    // 探针：最近一拍由四轮转速反解出的机体速度（轮速里程计实测，非控制目标）。
    struct Odometry {
        float vx_mps{};                 // +x 向前
        float vy_mps{};                 // +y 向左
        float wz_rad_s{};               // +z 向上，逆时针为正
        bool valid{};                   // 在线轮数 >= 3 且各轮反馈新鲜（<= offline_timeout_ms_）
        std::uint32_t sample_time_ms{}; // 本拍 HAL_GetTick()
        // 参与解算的轮子中最陈旧的反馈年龄，ms；valid 为假时为 0。
        // 控制侧的保持时间仍是 offline_timeout_ms_；上层可据此收紧“能否对外声称当前”。
        std::uint32_t oldest_rx_age_ms{};
    };
    [[nodiscard]] Odometry odometry() const noexcept;
    PositionalPID vx_pid_{50, 80, 0.0001, 0.02, dt_s_, 100};
    PositionalPID vy_pid_{50, 80, 0.0001, 0.02, dt_s_, 100};
    PositionalPID wz_pid_{30, 60, 0.0001, 0.02, dt_s_, 100};
private:
    static constexpr float center_distance_m_ = 0.24328f;
    static constexpr float wheel_radius_m_ = 0.075f;
    static constexpr float gear_ratio_ = 268.0f / 17.0f;
    static constexpr float dt_s_ = 0.001f;
    static constexpr std::uint32_t offline_timeout_ms_ = 500;

    std::array<Motor*, 4> motors_;
    const std::array<std::int8_t, 4> motor_signs_;
    std::array<bool, 4> enabled_{};
    unsigned previous_mask_{};
    std::array<float, 3> target_{};
    Odometry odometry_{};
};
