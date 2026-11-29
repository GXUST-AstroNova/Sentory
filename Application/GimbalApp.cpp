#include "RoleApps.hpp"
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
#include <optional>
namespace {

// 两轴在控制坐标系中的等效转动惯量。填入实测值后启用加速度前馈。
constexpr PID_Gimbal::AxisInertia gimbal_inertia{.pitch_kg_m2 = 0.0f, .yaw_kg_m2 = 0.0f};

struct Devices {
    Bmi088 imu{&hspi2};
    vofa debug{&huart1};
    SbusApp receiver{&huart5};
    Dm4310 pitch_motor{&hfdcan1,0x15,0x25};
    Dm4310 yaw_motor{&hfdcan2,0x10,0x20};
    PID_Gimbal gimbal{pitch_motor, yaw_motor, imu, gimbal_inertia};
    ControlTask control{gimbal};
    GimbalCommandMessage chassis_command{GimbalCommandCanId, {}};
    PCCommandMessage pc_command{PCCommandCanId, {}};
    GimbalFeedbackMessage feedback{GimbalFeedbackCanId, {}};
    BtbService chassis_service{hfdcan2, chassis_command};
    BtbService pc_service{hfdcan2, pc_command};
    BtbService feedback_service{hfdcan2, feedback};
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
    d.gimbal.Init();
    #ifdef Gimbal_Pid_Debug
    d.debug.add(&d.gimbal.pitch_angle_pid_.measurement_);
    d.debug.add(&d.gimbal.pitch_angle_pid_.target_);
    #endif

    return d.chassis_service.init() && d.pc_service.init() && d.feedback_service.init();
}

void GimbalApp::Loop() {
    auto& d = devices();
    // Processing publishes the first sample and services DMA timeouts while offline.
    d.imu.process();
    d.receiver.loop();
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
    const auto output = d.control.tick(snapshot, HAL_GetTick(), pc_command);
    d.feedback.set(output.feedback);
    DmMotor::sendAll();
    DjiMotorGroup::sendAll();
    if (output.chassis_command) {
        d.chassis_command.set(*output.chassis_command);
        d.chassis_service.send();
    }
    d.feedback_service.send();
    d.debug.send();
}
