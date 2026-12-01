#pragma once

#include "Gimbal.hpp"
#include "RcSnapshot.h"
#include "RobotMessage.hpp"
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
    explicit ControlTask(PID_Gimbal& gimbal) noexcept : gimbal_(gimbal) {}
#endif
    [[nodiscard]] Output tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                             const std::optional<Ctrl_By_PC>& pc_command) noexcept;

private:
    PID_Gimbal& gimbal_;

#ifdef Gimbal_Pid_Debug
    Gimbal_Debugger& step_;
#else
    [[nodiscard]] Gimbal::Targets selectGimbalTargets(const RcSnapshot& snapshot, std::uint32_t now_ms,
                                                      bool pc_enabled,
                                                      const std::optional<Ctrl_By_PC>& pc_command) const noexcept;
#endif
};
