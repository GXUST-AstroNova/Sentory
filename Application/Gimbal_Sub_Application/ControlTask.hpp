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

    explicit ControlTask(PID_Gimbal& gimbal) noexcept : gimbal_(gimbal) {}
    [[nodiscard]] Output tick(const RcSnapshot& snapshot, std::uint32_t now_ms,
                             const std::optional<Ctrl_By_PC>& pc_command) noexcept;

private:
    PID_Gimbal& gimbal_;

#ifdef Gimbal_Pid_Debug
    static constexpr std::size_t debug_channel = 8;
    Gimbal_Debugger step_{gimbal_, Gimbal_Debugger::Mode::Pitch_Angle, debug_channel, 0.4f};
#else
    [[nodiscard]] Gimbal::Targets selectGimbalTargets(const RcSnapshot& snapshot, std::uint32_t now_ms,
                                                      bool pc_enabled,
                                                      const std::optional<Ctrl_By_PC>& pc_command) const noexcept;
#endif
};
