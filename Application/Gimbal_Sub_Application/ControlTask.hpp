#pragma once

#include "Gimbal.hpp"
#include "RcSnapshot.h"
#include "RobotMessage.hpp"
#include "smc.hpp"
#include "m3508.hpp"
#ifdef Gimbal_Pid_Debug
#include "GimbalDebug.hpp"
#endif
#include <cstdint>
#include <optional>

class ControlTask {
public:
    struct Output {
        std::optional<Ctrl_By_Gimbal> chassis_command;
        Gimbal_Feedback feedback{};
    };

#ifdef Gimbal_Pid_Debug
    ControlTask(PID_Gimbal& gimbal, Gimbal_Debugger& step) noexcept : gimbal_(gimbal), step_(step) {}
#else
    explicit ControlTask(PID_Gimbal& gimbal, M3508& left_motor, M3508& right_motor, SMC& left_speed_controller, SMC& right_speed_controller) noexcept : gimbal_(gimbal), left_motor_(left_motor), right_motor_(right_motor), left_speed_controller_(left_speed_controller), right_speed_controller_(right_speed_controller) {}
#endif
    [[nodiscard]] Output tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                             const std::optional<Ctrl_By_PC>& pc_command) noexcept;

private:
    PID_Gimbal& gimbal_;
    M3508& left_motor_;
    M3508& right_motor_;
    SMC& left_speed_controller_;
    SMC& right_speed_controller_;
    float targ=8000;

#ifdef Gimbal_Pid_Debug
    Gimbal_Debugger& step_;
#else
    [[nodiscard]] Gimbal::Targets selectGimbalTargets(const RcSnapshot& snapshot, std::uint32_t now_ms,
                                                      bool pc_enabled,
                                                      const std::optional<Ctrl_By_PC>& pc_command) const noexcept;
#endif
};
