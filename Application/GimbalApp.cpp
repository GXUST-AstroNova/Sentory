#include "RoleApps.hpp"
#include "fdcan.h"
#include "hfdcan_bsp.h"
#include "spi.h"
#include "usart.h"
#include "vofa.h"
#include "SbusApp.hpp"
#include "main.h"
#include "bmi088.h"
#include "RobotMessage.hpp"
#include "btb_message.hpp"
#include "btb_service.hpp"
#include "dm_models.hpp"
#include "m3508.hpp"
#include "Gimbal.hpp"
#include "GimbalDebug.hpp"
#include "Cmd_Down_Stream.hpp"
namespace {

#ifndef Gimbal_Pid_Debug
constexpr std::size_t yaw_channel = 0;
constexpr std::size_t pitch_channel = 2;
constexpr float yaw_speed_limit_rad_s = 7.0f;
constexpr float pitch_angle_limit_rad = 0.4f;
#endif

struct Devices {
    Bmi088 imu{&hspi2};
    vofa debug{&huart1};
    SbusApp receiver{&huart5};
    Dm4310 pitch_motor{&hfdcan1,0x15,0x25};
    Dm4310 yaw_motor{&hfdcan2,0x10,0x20};
    GimbalCommandMessage gimbal_cmd{GimbalCommandCanId, {}};
    BtbService gimbal_service{hfdcan2, gimbal_cmd};
    PID_Gimbal gimbal{pitch_motor, yaw_motor, imu};
#ifdef Gimbal_Pid_Debug
    Gimbal_Debugger step{gimbal, Gimbal_Debugger::Mode::Pitch_Angle, 8, 0.4f};
#else
    Cmd_Down_Stream cmd_down_stream{gimbal_cmd};
#endif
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

    return d.gimbal_service.init();
}

void GimbalApp::Loop() {
    auto& d = devices();
    // Processing publishes the first sample and services DMA timeouts while offline.
    d.imu.process();
    d.receiver.loop();
#ifdef Gimbal_Pid_Debug
    const auto snapshot = d.receiver.snapshot();
    const auto now = HAL_GetTick();
    const bool usable = snapshot.ready && !snapshot.failsafe && !snapshot.frame_lost &&
                        now - snapshot.last_update_tick < 100U;
    d.step.loop(usable ? snapshot : RcSnapshot{});
#endif
}

void GimbalApp::Tick() {
    auto& d = devices();
    d.imu.start();
#ifndef Gimbal_Pid_Debug
    const auto snapshot = d.receiver.snapshot();
    const auto now = HAL_GetTick();
    if (snapshot.usable(pitch_channel, now)) {
        d.gimbal.SetYawSpeed(snapshot.Normalised(yaw_channel) * -yaw_speed_limit_rad_s);
        d.gimbal.SetPitchAngle(snapshot.Normalised(pitch_channel) * -pitch_angle_limit_rad);
    } else {
        d.gimbal.SetYawMode(Gimbal::Mode::Idle);
    }
    d.cmd_down_stream.capture(snapshot, now);
#endif
    d.gimbal.Tick();
    DmMotor::sendAll();
    DjiMotorGroup::sendAll();
#ifdef Gimbal_Pid_Debug
    d.gimbal_cmd.set(Ctrl_By_Gimbal{});
#endif
    d.gimbal_service.send();
    d.debug.send();
}
