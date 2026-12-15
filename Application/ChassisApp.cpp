#include "RoleApps.hpp"
#include "fdcan.h"
#include "hfdcan_bsp.h"
#include "usart.h"
#include "vofa.h"
#include "dm_models.hpp"
#include "m3508.hpp"
#include "sbus.h"
#include "OmniChassis.hpp"
#include "Gimbal_Controller.hpp"
#include "Shooter.hpp"
#include "PowerLimit/PowerLimit.hpp"
#include "RobotMessage.hpp"
#include "btb_service.hpp"
#include "referee_service.hpp"
namespace {
struct Devices {
    vofa debug{&huart1};
    M3508 front_left_motor{&hfdcan1, 1};
    M3508 front_right_motor{&hfdcan1, 2};
    M3508 back_left_motor{&hfdcan1, 4};
    M3508 back_right_motor{&hfdcan1, 3};
    Dm4310 yaw_motor{&hfdcan2, 0x10, 0x20};
    Dm4310 tigger{&hfdcan3,0x17,0x27};
    OmniChassis chassis{front_left_motor, back_left_motor, back_right_motor, front_right_motor, {1, 1, 1, 1}};
    Gimbal_Controller controller{chassis, yaw_motor};
    Shooter shooter{tigger};   // 发射服务独占 tigger 的下发指针
    GimbalCommandMessage gimbal_cmd{GimbalCommandCanId, {}};
    GimbalFeedbackMessage gimbal_fb{GimbalFeedbackCanId, {}};
    PCCommandMessage pc_cmd{PCCommandCanId, {}};
    ChassisFeedbackMessage chassis_fb{ChassisFeedbackCanId, {}};
    BtbService pc_cmd_service{hfdcan2, pc_cmd};
    BtbService gimbal_fbservice{hfdcan2, gimbal_fb};
    BtbService gimbal_service{hfdcan2, gimbal_cmd};
    BtbService chassis_fbservice{hfdcan2, chassis_fb};
    referee::RefereeService referee{
        referee::bindPort<huart8, referee::LinkMode::Standard>()};
};

Devices& devices() {
    static Devices instance;
    return instance;
}

constexpr std::uint32_t command_timeout_ms = 100;
// 反馈对外声称有效的最大轮速陈旧度。控制侧的保持时间是 OmniChassis::offline_timeout_ms_，
// 这里更严：参与解算的轮速一过期，里程计就不再代表“当前”，宁可报 valid=false。
constexpr std::uint32_t feedback_freshness_timeout_ms = 20;

// 组装一帧底盘状态。只读探针，不下发任何执行器目标。
Chassis_Feedback sampleChassisFeedback(const Devices& d,
                                       const power_limit::PowerLimitResult& limit) noexcept {
    const auto odom = d.chassis.odometry();
    const auto status = d.controller.status();
    std::uint8_t flags = 0;
    // bit0 功率限幅；bit4 功率模型失效（四轮电流已被清零，power_* 无意义）。
    if (!limit.valid) flags |= 1u << 4;
    else if (limit.scale < 1.0f) flags |= 1u << 0;
    // bit1 加速度限幅：保留恒 0（代码里没有加速度限制器）
    if (status.spin_reduced) flags |= 1u << 2;                 // bit2 自旋削减
    if (!d.gimbal_service.online(command_timeout_ms) || status.target_rejected)
        flags |= 1u << 3;                                       // bit3 指令被丢弃
    return {
        .device_timestamp_ms = odom.sample_time_ms,
        .valid = odom.valid && odom.oldest_rx_age_ms <= feedback_freshness_timeout_ms,
        .actual_vx = odom.vx_mps,
        .actual_vy = odom.vy_mps,
        .actual_yaw_rate = odom.wz_rad_s,
        .power_actual = limit.after_w,
        .power_limit = limit.budget_w,
        .limit_flags = flags,
        .gimbal_yaw_offset_rad = status.yaw_error_rad,
    };
}
}

bool ChassisApp::Init() {
    auto& d = devices();
    if (!can_bus::start(&hfdcan1) || !can_bus::start(&hfdcan2) || !can_bus::start(&hfdcan3)) {
        return false;
    }
    if (!d.front_left_motor.init() || !d.back_left_motor.init() ||
        !d.back_right_motor.init() || !d.front_right_motor.init()) {
        return false;
    }
    d.yaw_motor.setObserveOnly();
    d.shooter.Init();
    if (!d.pc_cmd_service.init() || !d.gimbal_fbservice.init()) return false;
    if (!d.yaw_motor.init()) return false;
    d.chassis.Init();
    // 0x226 只发不收：不用占订阅表，同 ID 的入站帧也不会覆盖发送内容。
    if (!d.chassis_fbservice.initTxOnly()) return false;
    return d.gimbal_service.init() && d.referee.init();
}

void ChassisApp::Loop() {
    auto& d = devices();
    d.referee.poll();
    const auto fb = d.gimbal_fb.value();
    const auto pc = d.pc_cmd_service.online(command_timeout_ms) ? d.pc_cmd.value() : Ctrl_By_PC{};
    d.shooter.SetFire(fb.fire == 1 && fb.enable == 1);
    d.controller.loop(d.gimbal_service.online(command_timeout_ms) ? d.gimbal_cmd.value() : Ctrl_By_Gimbal{});
}

void ChassisApp::Tick() {
    auto& d = devices();
    d.chassis.Tick();
    const auto limit = power_limit::Apply(&d.front_left_motor, &d.back_left_motor,
                                          &d.back_right_motor, &d.front_right_motor, {});
    d.shooter.SetHeat(200);
    d.shooter.Tick();   // 发射服务：热量三档 + 堵转反转，本拍目标当拍发出
    DmMotor::sendAll();
    DjiMotorGroup::sendAll();
    d.chassis_fb.set(sampleChassisFeedback(d, limit));
    d.chassis_fbservice.send();
    d.debug.send();
}
