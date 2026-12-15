#include "RoleApps.hpp"
#include "BoardConfig/ImuBiasStore.hpp"
#include "fdcan.h"
#include "hfdcan_bsp.h"
#include "spi.h"
#include "usart.h"
#include "vofa.h"
#include "SbusApp.hpp"
#include "main.h"
#include "bmi088.h"
#include "dm_models.hpp"
#include "m3508.hpp"
#include "Gimbal.hpp"
#include "ControlTask.hpp"
#include "RobotMessage.hpp"
#include "btb_service.hpp"
#include "irq_guard.hpp"
#include <limits>
#include <optional>
#include "smc.hpp"
#include "referee_service.hpp"
namespace {

// 两轴在控制坐标系中的等效转动惯量。填入实测值后启用加速度前馈。
// Yaw 由 Tools/gimbal_id 从 ±6 N·m 正弦力矩扫频（5→40 Hz）辨识：取 5~12 Hz 有效频段
// J = 0.0735 ± 0.011 kg·m²；另用 0→3 rad/s 阶跃的力矩冲量/Δω 交叉验证得 0.074，取 0.074。
// 14 Hz 以上该轴出现传动柔性（陀螺相位持续落后、编码器侧运动反而变大），单惯量只适用于
// 控制带宽内的这个低频值。Pitch 尚未辨识，保持 0。
constexpr PID_Gimbal::AxisInertia gimbal_inertia{.pitch_kg_m2 = 0.0f, .yaw_kg_m2 = 0.074f};

#ifdef Gimbal_Pid_Debug
constexpr std::uint8_t yaw_step_channel = 8; // Zero-based SBUS channel.
constexpr float yaw_step_rad_s = 3.0f;       // 阶跃模式用；扫频模式忽略

// Yaw 正弦力矩扫频（转动惯量辨识）：5 -> 40 Hz 线性扫频，首尾 0.5 s 半余弦包络。
// 幅值取 6 N·m：与 8 N·m 相比，2~8 Hz 段模型残差从 44% 降到 5%（8 N·m 把 20~30 Hz 的
// 结构振铃激起来了）。行程 θ ≈ A/((2π·f_start)²·J)：A=6、J=0.074 时约 0.082 rad。
// 当前默认模式是正弦位置跟踪，这一项保留给切回扫频时用。
[[maybe_unused]] constexpr Gimbal_Debugger::SweepConfig yaw_sweep{
    .f_start_hz = 5.0f,
    .f_stop_hz = 40.0f,
    .duration_s = 20.0f,
    .torque_nm = 6.0f,
    .fade_s = 0.5f,
};

// Yaw 正弦位置跟踪（临时测试）：以触发瞬间的角度为中心做 A·sin(2πft)，
// 同时下发期望角度、角速度、角加速度——角速度进速度环前馈，角加速度乘 gimbal_inertia
// 里的 0.074 作为力矩前馈，正好用来验证刚填进去的转动惯量。
// 1 Hz / 0.1 rad 时：速度峰值 0.63 rad/s、加速度峰值 3.9 rad/s² → J·θ'' ≈ 0.29 N·m。
constexpr Gimbal_Debugger::SineConfig yaw_sine{
    .amplitude_rad = 0.50f,
    .freq_hz = 3.0f,
    .fade_s = 0.5f,
};

// 调试通道：Yaw 角度 / Yaw 力矩 / Yaw 角速度 / 采样时刻 ms / 角度参考。
struct YawStepSample {
    float angle_rad{};
    float torque_nm{};
    float gyro_rad_s{};
    float tick_ms{};
    float ref_rad{};
};
#endif

struct Devices {
    Bmi088 imu{&hspi2};
    vofa debug{&huart1};
    SbusApp receiver{&huart5};
    Dm4310 pitch_motor{&hfdcan1,0x15,0x25};
    Dm4310 yaw_motor{&hfdcan2,0x10,0x20};
    M3508 left{&hfdcan3, 1};
    M3508 right{&hfdcan3, 2};
    SMC spd1{5.0f,3.5f,200.0f,50.0f,16000.0f,2000.0f,0.001f};
    SMC spd2{5.0f,3.5f,200.0f,50.0f,16000.0f,2000.0f,0.001f};
    PID_Gimbal gimbal{pitch_motor, yaw_motor, imu, gimbal_inertia};
#ifdef Gimbal_Pid_Debug
    Gimbal_Debugger step{gimbal, Gimbal_Debugger::Mode::Yaw_Sine, yaw_step_channel,
                         yaw_step_rad_s, yaw_sine};
    ControlTask control{gimbal, step};
    YawStepSample latest_sample{};
    YawStepSample vofa_sample{};
    bool sample_pending{};
#else
    ControlTask control{gimbal, left, right, spd1, spd2};
#endif
    GimbalCommandMessage chassis_command{GimbalCommandCanId, {}};
    PCCommandMessage pc_command{PCCommandCanId, {}};
    GimbalFeedbackMessage feedback{GimbalFeedbackCanId, {}};
    BtbService chassis_service{hfdcan2, chassis_command};
    BtbService pc_service{hfdcan2, pc_command};
    BtbService feedback_service{hfdcan2, feedback};
    referee::RefereeService referee{
        referee::bindPort<huart9, referee::LinkMode::Video>()};

};

Devices& devices() {
    static Devices instance;
    return instance;
}

}

bool GimbalApp::Init() {
    auto& d = devices();

    if (!can_bus::start(&hfdcan1) || !can_bus::start(&hfdcan2) || !can_bus::start(&hfdcan3)) {
        return false;
    }
    d.receiver.init();
    if(!d.pitch_motor.init() || !d.yaw_motor.init()) {
        return false;
    }
    if(!d.pitch_motor.enable() || !d.yaw_motor.enable()) {
        return false;
    }
    if(!d.imu.init()) {
        return false;
    }
    if (const auto bias = imu_bias::Load()) d.imu.setGyroBias(*bias);
    d.gimbal.Init();
#ifdef Gimbal_Pid_Debug
    d.debug.add(&d.vofa_sample.angle_rad);
    d.debug.add(&d.vofa_sample.torque_nm);
    d.debug.add(&d.vofa_sample.gyro_rad_s);
    d.debug.add(&d.vofa_sample.tick_ms);
    d.debug.add(&d.vofa_sample.ref_rad);
#endif
    
    // 0x220、0x224 只发不收：用 initTxOnly() 不占订阅表，也不会把同 ID 的入站帧吃进发送载荷。
    return d.chassis_service.initTxOnly() && d.pc_service.init() && d.feedback_service.initTxOnly() &&
           d.left.init() && d.right.init() && d.referee.init();
}

void GimbalApp::Loop() {
    auto& d = devices();
    d.referee.poll();
    // Processing publishes the first sample and services DMA timeouts while offline.
    d.imu.process();
    d.receiver.loop();
#ifdef Gimbal_Pid_Debug
    {
        IrqGuard guard;
        if (!d.sample_pending) return;
        d.vofa_sample = d.latest_sample;
        d.sample_pending = false;
    }
    d.debug.send();
#endif
}

void GimbalApp::Tick() {
    auto& d = devices();
    d.imu.start();
    const auto snapshot = d.receiver.snapshot();
    std::optional<Ctrl_By_PC> pc_command;
#ifndef Gimbal_Pid_Debug
    {
        // Keep the receive timestamp and command from the same frame.
        IrqGuard guard;
        constexpr std::uint32_t pc_timeout_ms = 100;
        if (d.pc_service.online(pc_timeout_ms)) pc_command = d.pc_command.value();
    }
#endif
    // 同一拍只取一次 tick，控制与采样用同一个时间基准。
    const std::uint32_t now_ms = HAL_GetTick();
    const auto output = d.control.tick(snapshot, now_ms, pc_command);
#ifdef Gimbal_Pid_Debug
    constexpr float unavailable = std::numeric_limits<float>::quiet_NaN();
    constexpr std::uint32_t encoder_timeout_ms = 100;
    const auto encoder = d.yaw_motor.feedback();
    const auto measured = d.gimbal.GetFeedback();
    const bool encoder_fresh = encoder.valid && now_ms - encoder.last_rx_ms < encoder_timeout_ms;
    d.latest_sample = {
        .angle_rad = encoder_fresh ? encoder.single_turn_rad : unavailable,
        .torque_nm = d.yaw_motor.torqueCommandNm(),
        .gyro_rad_s = measured.valid ? measured.yaw_speed_rad_s : unavailable,
        .tick_ms = static_cast<float>(now_ms),
        .ref_rad = d.step.referenceAngleRad(),
    };
    d.sample_pending = true;
#endif
    d.feedback.set(output.feedback);
    DmMotor::sendAll();
    DjiMotorGroup::sendAll();
    if (output.chassis_command) {
        d.chassis_command.set(*output.chassis_command);
        d.chassis_service.send();
    }
    d.feedback_service.send();
#ifndef Gimbal_Pid_Debug
    d.debug.send();
#endif
}
