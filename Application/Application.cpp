#include "Application.h"
#include "RoleApps.hpp"
#include "BoardConfig/BootConfig.hpp"
#include "tim.h"
#include "ws2812.h"
#ifdef GIMBAL_IMU_CALIBRATION
#include "ImuCalibrationApp.hpp"
#endif

using board_config::Role;
using board_config::Status;

// Startup diagnostics, readable by symbol from a debugger.
extern "C" {
volatile std::uint8_t g_board_role = static_cast<std::uint8_t>(Role::Unknown);
volatile std::int32_t g_board_config_status = static_cast<std::int32_t>(Status::NotConfigured);
volatile std::uint32_t g_board_config_sequence = 0;
}

namespace {
#ifdef GIMBAL_IMU_CALIBRATION
bool calibration_active = false;
auto calibration_status = ImuCalibrationApp::Status::Failed;
#else
Role active_role = Role::Unknown;
#endif
bool boot_attempted = false;
Ws2812 led(&hspi6, Ws2812::Config{});

void updateLed() {
    if (!led.Is_Ready()) return;
    const auto now = HAL_GetTick();
    LedColor desired{};
#ifdef GIMBAL_IMU_CALIBRATION
    switch (calibration_status) {
    case ImuCalibrationApp::Status::Waiting: desired.b = (now / 250U) % 2U == 0 ? 255 : 0; break;
    case ImuCalibrationApp::Status::Collecting: desired.b = 255; break;
    case ImuCalibrationApp::Status::Saved: desired.g = 255; break;
    case ImuCalibrationApp::Status::Failed: desired.r = 255; break;
    }
#else
    switch (active_role) {
    case Role::Chassis: desired.g = 255; break;
    case Role::Gimbal: desired.b = 255; break;
    case Role::Unknown: desired.r = (now / 250U) % 2U == 0 ? 255 : 0; break;
    }
#endif
    static LedColor submitted{}; // Init submits black.
    if (desired.r == submitted.r && desired.g == submitted.g && desired.b == submitted.b)
        return;
    led.Set_Color(desired);
    if (led.Show(now)) submitted = desired;
}
}

void Application_Init() {
    if (boot_attempted) return;
    boot_attempted = true;
    HAL_Delay(1000); // Wait for power rails to stabilize, especially 5V for the IMU.
    const auto config = board_config::LoadBootConfig();
    g_board_config_sequence = config.sequence;
    g_board_role = static_cast<std::uint8_t>(config.role);
    g_board_config_status = static_cast<std::int32_t>(config.status);
    (void)led.Init();

#ifdef GIMBAL_IMU_CALIBRATION
    calibration_active = config.status == Status::Ok && config.role == Role::Gimbal;
    if (calibration_active) calibration_status = ImuCalibrationApp::Init();
    updateLed();
#else
    switch (config.role) {
    case Role::Chassis:
        if (!ChassisApp::Init()) {
            Error_Handler();
            return;
        }
        break;
    case Role::Gimbal:
        if (!GimbalApp::Init()) {
            Error_Handler();
            return;
        }
        break;
    case Role::Unknown:
        updateLed();
        return;
    }

    active_role = config.role;
    updateLed();
    __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
    if (HAL_TIM_Base_Start_IT(&htim7) != HAL_OK) Error_Handler();
#endif
}

void Application_Loop() {
#ifdef GIMBAL_IMU_CALIBRATION
    if (calibration_active) calibration_status = ImuCalibrationApp::Loop();
    updateLed();
#else
    updateLed();
    switch (active_role) {
    case Role::Chassis: ChassisApp::Loop(); break;
    case Role::Gimbal: GimbalApp::Loop(); break;
    case Role::Unknown: break;
    }
#endif
}

void Application_Timer_Callback(TIM_HandleTypeDef* timer) {
#ifdef GIMBAL_IMU_CALIBRATION
    (void)timer;
#else
    if (timer->Instance != TIM7) return;
    switch (active_role) {
    case Role::Chassis: ChassisApp::Tick(); break;
    case Role::Gimbal: GimbalApp::Tick(); break;
    case Role::Unknown: break;
    }
#endif
}
