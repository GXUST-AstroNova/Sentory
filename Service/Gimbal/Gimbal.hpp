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

    enum class Mode { Idle, Angle, Speed, Torque };
    struct AxisTarget {
        Mode mode = Mode::Idle;
        float angle_rad{};
        float speed_rad_s{};
        float ff_speed_rad_s{};
        float ff_accel_rad_s2{};
        // Torque 模式：直接下发给电机的开环力矩，闭环与各前馈全部旁路（扫频辨识用）。
        float torque_nm{};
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
    [[nodiscard]] FusionQuaternion GetQuaternion() const noexcept { return fusion.quaternion(); }
    [[nodiscard]] std::uint32_t GetAttitudeSampleTimeMs() const noexcept {
        return fusion.attitude_sample_time_ms();
    }
    // 控制坐标系下的当前姿态（调试用：正弦跟踪测试取起点角度当中心）。
    [[nodiscard]] FusionService::Euler GetEuler() const noexcept { return fusion.eular(); }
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

    // 单轴摩擦前馈：tau_f = coulomb_nm * tanh(speed / transition_rad_s)
    //                   + viscous_nm_per_rad_s * speed
    // 输入是实测角速度（陀螺与力矩同向）。coulomb_nm 为 0 时该轴不补偿。
    struct FrictionModel {
        float coulomb_nm;
        float viscous_nm_per_rad_s;
        float transition_rad_s;
    };

    // Yaw 摩擦参数，由 Tools/friction_id 对 ±1 / ±1.5 / ±3 rad/s 速度阶跃日志拟合：
    // 每段取整圈平均力矩，去掉绕轴一周的周期性拖滞后
    //   |w| = 1.0 : 0.658 N·m    |w| = 1.5 : 0.702 N·m    |w| = 3.0 : 0.743 N·m
    // 最小二乘得库仑 0.630 N·m、粘滞 0.0389 N·m/(rad/s)，残差 rms 0.014 N·m。
    // 过渡宽度 0.2 rad/s 是建议值：零速等效增益 0.63/0.2 + 0.039 ≈ 3.2 N·m/(rad/s)，
    // 与速度环 kp = 3.5 同量级；再调小会明显改变低速段环路增益。
    static constexpr FrictionModel yaw_friction_{
        .coulomb_nm = 0.63f,
        .viscous_nm_per_rad_s = 0.039f,
        .transition_rad_s = 0.2f,
    };
    // Pitch 轴尚未做摩擦辨识，保持关闭（coulomb_nm = 0）。
    static constexpr FrictionModel pitch_friction_{
        .coulomb_nm = 0.0f,
        .viscous_nm_per_rad_s = 0.0f,
        .transition_rad_s = 0.2f,
    };

    struct Feedback {
        float yaw_angle_rad{};
        float yaw_speed_rad_s{};
        float pitch_angle_rad{};
        float pitch_speed_rad_s{};
        bool valid{};
    };

    PID_Gimbal(DmMotor& pitch_motor, DmMotor& yaw_motor, Imu& imu, AxisInertia inertia = {}) noexcept
        : Gimbal(pitch_motor, yaw_motor, imu), inertia_(inertia) {}

    void Init() override;
    void Tick() override;
    [[nodiscard]] Feedback GetFeedback() const noexcept;
    PositionalPID yaw_angle_pid_{13.0f, 0, 0.0001, 3, dt_s_};
    PositionalPID pitch_angle_pid_{15.0f, 0, 0.0005, 3, dt_s_};
    PositionalPID yaw_speed_pid_{3.5f, 35.0f, 0.001f, 0.03f, dt_s_, torque_limit_nm_};
    PositionalPID pitch_speed_pid_{1.0f, 20.0f, 0.005f, 0.03f, dt_s_, torque_limit_nm_};
private:
    // 填写 Pitch 电机的 multi_turn_rad 实测上下界，单位 rad。无穷表示该侧无界。
    static constexpr double pitch_encoder_lower_rad_ = -std::numeric_limits<double>::infinity();
    static constexpr double pitch_encoder_upper_rad_ = std::numeric_limits<double>::infinity();
    static_assert(pitch_encoder_lower_rad_ < pitch_encoder_upper_rad_,
                  "Pitch encoder lower limit must be below the upper limit");

    static float AccelerationTorque(float inertia_kg_m2, float accel_rad_s2) noexcept;
    // 摩擦前馈力矩，输入为实测角速度（与电机力矩同向），单位 N·m。
    static float FrictionTorque(const FrictionModel& model, float speed_rad_s) noexcept;
    static void TickAxis(DmMotor& motor, PositionalPID& angle_pid, PositionalPID& speed_pid,
                         const AxisTarget& target, float angle_rad, float speed_rad_s,
                         float inertia_kg_m2, const FrictionModel& friction,
                         bool at_lower = false, bool at_upper = false) noexcept;
    static constexpr float dt_s_ = 0.001f;
    static constexpr float torque_limit_nm_ = 10.0f;
    static constexpr std::uint32_t pitch_encoder_timeout_ms_ = 100;
    const AxisInertia inertia_;
    Feedback feedback_{};
};
