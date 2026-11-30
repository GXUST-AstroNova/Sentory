#pragma once

#include "pid.hpp"
#include "FusionService.hpp"
#include "imu.hpp"
#include <limits>
class DmMotor;

#include "irq_guard.hpp"

// 电机由应用层持有，生命周期须长于云台对象。
class Gimbal {
public:
    virtual ~Gimbal() = default;
    Gimbal(const Gimbal&) = delete;
    Gimbal& operator=(const Gimbal&) = delete;

    virtual void Init() = 0;
    virtual void Tick() = 0;

    enum class Mode { Idle, Angle, Speed };
    struct AxisTarget {
        Mode mode = Mode::Idle;
        float angle_rad{};
        float speed_rad_s{};
        float ff_speed_rad_s{};
        float ff_accel_rad_s2{};
    };
    struct Targets {
        AxisTarget pitch;
        AxisTarget yaw;
    };
    void SetYawAngle(float angle_rad);
    void SetPitchAngle(float angle_rad);
    void SetYawSpeed(float speed_rad_s);
    void SetPitchSpeed(float speed_rad_s);
    void SetYawMode(Mode mode) {
        IrqGuard guard;
        targets_.yaw.mode = mode;
    }
    #ifdef Gimbal_Pid_Debug
    void SetPitchMode(Mode mode) {
        IrqGuard guard;
        targets_.pitch.mode = mode;
    }
    #endif
    void Yaw_FF(float speed_rad_s, float accel_rad_s2);
    void Pitch_FF(float speed_rad_s, float accel_rad_s2);
    void SetTargets(const Targets& targets) noexcept;
    [[nodiscard]] Targets GetTargets() const;

protected:
    Gimbal(DmMotor& pitch_motor, DmMotor& yaw_motor, Imu& imu) noexcept;
    static constexpr auto mounting = FusionRemapAlignmentPYNXPZ;
    Imu& imu_;
    FusionService fusion{1000.0f, mounting};
    DmMotor& pitch_motor_;
    DmMotor& yaw_motor_;

private:
    Targets targets_{};
};

class PID_Gimbal final : public Gimbal {
public:
    struct AxisInertia {
        float pitch_kg_m2;
        float yaw_kg_m2;
    };

    struct Feedback {
        float yaw_angle_rad{};
        float yaw_speed_rad_s{};
        float pitch_angle_rad{};
        float pitch_speed_rad_s{};
    };

    PID_Gimbal(DmMotor& pitch_motor, DmMotor& yaw_motor, Imu& imu, AxisInertia inertia = {}) noexcept
        : Gimbal(pitch_motor, yaw_motor, imu), inertia_(inertia) {}

    void Init() override;
    void Tick() override;
    [[nodiscard]] Feedback GetFeedback() const noexcept;
    PositionalPID yaw_angle_pid_{13.0f, 0, 0.0001, 3, dt_s_};
    PositionalPID pitch_angle_pid_{15.0f, 0, 0.0005, 3, dt_s_};
    PositionalPID yaw_speed_pid_{3.5f, 40.0f, 0.001f, 0.04f, dt_s_, torque_limit_nm_};
    PositionalPID pitch_speed_pid_{1.0f, 20.0f, 0.005f, 0.03f, dt_s_, torque_limit_nm_};
private:
    // 填写 Pitch 电机的 multi_turn_rad 实测上下界，单位 rad。无穷表示该侧无界。
    static constexpr double pitch_encoder_lower_rad_ = -std::numeric_limits<double>::infinity();
    static constexpr double pitch_encoder_upper_rad_ = std::numeric_limits<double>::infinity();
    static_assert(pitch_encoder_lower_rad_ < pitch_encoder_upper_rad_,
                  "Pitch encoder lower limit must be below the upper limit");

    static float AccelerationTorque(float inertia_kg_m2, float accel_rad_s2) noexcept;
    static void TickAxis(DmMotor& motor, PositionalPID& angle_pid, PositionalPID& speed_pid,
                         const AxisTarget& target, float angle_rad, float speed_rad_s,
                         float inertia_kg_m2, bool at_lower = false, bool at_upper = false) noexcept;
    static constexpr float dt_s_ = 0.001f;
    static constexpr float torque_limit_nm_ = 10.0f;
    static constexpr std::uint32_t pitch_encoder_timeout_ms_ = 100;
    const AxisInertia inertia_;
    Feedback feedback_{};
};
