#include "Cmd_Down_Stream.hpp"

namespace {
constexpr std::uint8_t vx_channel = 1;
constexpr std::uint8_t vy_channel = 3;
constexpr std::uint8_t mode_channel = 8;
constexpr float linear_speed_limit = 5.0f;
constexpr float mode_threshold = 0.25f;
}

Cmd_Down_Stream::Cmd_Down_Stream(GimbalCommandMessage& cmd) noexcept : cmd_(cmd) {}

void Cmd_Down_Stream::capture(const RcSnapshot& snapshot, std::uint32_t now_ms) noexcept {
    // 通道 8 是所需的最大索引，未收到完整快照时使用停车命令。
    Ctrl_By_Gimbal cmd{};
    if (!snapshot.usable(mode_channel, now_ms)) {
        cmd_.set(cmd);
        return;
    }

    cmd.vx = snapshot.Normalised(vx_channel) * linear_speed_limit;
    cmd.vy = snapshot.Normalised(vy_channel) * -linear_speed_limit;

    const float mode = snapshot.Normalised(mode_channel);
    if (mode > mode_threshold) {
        cmd.mode = 3;
    } else if (mode < -mode_threshold) {
        cmd.mode = 1;
    } else {
        cmd.mode = 2;
    }
    cmd_.set(cmd);
}
