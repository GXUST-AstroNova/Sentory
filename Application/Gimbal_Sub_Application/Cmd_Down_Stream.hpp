#pragma once

#include "RcSnapshot.h"
#include "RobotMessage.hpp"
#include <cstdint>

// 将遥控快照转成底盘命令，前方为 vx 正方向，左方为 vy 正方向。
class Cmd_Down_Stream {
public:
    explicit Cmd_Down_Stream(GimbalCommandMessage& cmd) noexcept;
    void capture(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept;

private:
    GimbalCommandMessage& cmd_;
};
