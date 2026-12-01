#pragma once

#include "RcSnapshot.h"
#include "Gimbal.hpp"
#include <cstdint>
#include <limits>

// 云台调试：第 9 通道控制的阶跃 / 正弦力矩扫频 / 正弦位置跟踪。
//   阶跃模式：高位 +target，低位 -target，中位 0（与原来一致）。
//   扫频模式：高位启动一次定幅正弦力矩扫频，回中/低位立即取消；高位再次出现时重新开始。
//             扫频为开环输出（Gimbal::Mode::Torque），用于离线辨识轴转动惯量。
//   正弦模式：高位期间按正弦跟踪位置，**同时**下发期望角度、角速度、角加速度
//             （角度环 + 速度前馈 + J·角加速度前馈），松杆后保持在上一次参考角。
class Gimbal_Debugger{
public:
    enum class Mode{
        Yaw_Angle,
        Yaw_Speed,
        Yaw_Sweep,
        Yaw_Sine,
        Pitch_Angle,
        Pitch_Speed,
        Pitch_Sweep,
        Pitch_Sine
    };

    // 扫频参数：定幅正弦力矩，频率从 f_start 线性扫到 f_stop，首尾半余弦淡入淡出。
    // 行程量级 θ ≈ torque_nm / ((2π·f_start)² · J)，J 未知时按最小预期值检查行程。
    struct SweepConfig {
        float f_start_hz{5.0f};
        float f_stop_hz{40.0f};
        float duration_s{20.0f};
        float torque_nm{2.0f};
        float fade_s{0.5f};
    };

    // 正弦位置跟踪参数：以触发时的当前角度为中心做 A·sin(2πft)，首 fade_s 秒包络缓慢起振，
    // 位置/速度/加速度按同一条曲线的解析导数同时下发。
    // 单轴行程 ±amplitude_rad；速度峰值 A·ω、加速度峰值 A·ω²，据此检查是否吃满力矩。
    struct SineConfig {
        float amplitude_rad{0.10f};
        float freq_hz{1.0f};
        float fade_s{0.5f};
    };
#ifdef Gimbal_Pid_Debug
    // 注意：不能写成 SweepConfig sweep = {}——嵌套类的默认成员初始化器在包围类完成前不可用
    // （GCC: "default member initializer ... required before the end of its enclosing class"），
    // 所以这里给出三个构造函数，不传配置时由成员自身的默认初始化器补齐。
    Gimbal_Debugger(Gimbal& gimbal, Mode mode,uint8_t step_channel,float target)
        : gimbal_(gimbal), mode_(mode), step_channel_(step_channel), targ_(target) {}
    Gimbal_Debugger(Gimbal& gimbal, Mode mode,uint8_t step_channel,float target,
                    SweepConfig sweep)
        : gimbal_(gimbal), mode_(mode), step_channel_(step_channel), targ_(target), sweep_(sweep) {}
    Gimbal_Debugger(Gimbal& gimbal, Mode mode,uint8_t step_channel,float target,
                    SineConfig sine)
        : gimbal_(gimbal), mode_(mode), step_channel_(step_channel), targ_(target), sine_(sine) {}
#else
    Gimbal_Debugger(Gimbal&, Mode, uint8_t, float) = delete;
    Gimbal_Debugger(Gimbal&, Mode, uint8_t, float, SweepConfig) = delete;
    Gimbal_Debugger(Gimbal&, Mode, uint8_t, float, SineConfig) = delete;
    Gimbal_Debugger(const Gimbal_Debugger&) = delete;
#endif
    void loop(const RcSnapshot& snapshot, std::uint32_t now_ms);
    // 最近一次下发的角度参考（rad）；未进入正弦模式时为 NaN。供调试通道打印。
    [[nodiscard]] float referenceAngleRad() const noexcept { return reference_rad_; }
private:
    [[nodiscard]] bool isSweep() const noexcept;
    [[nodiscard]] bool isSine() const noexcept;
    // 本拍的扫频力矩；扫频时间到后自行结束并返回 0。
    float sweepTorque(std::uint32_t now_ms);
    // 本拍的正弦跟踪目标（角度 + 角速度前馈 + 角加速度前馈）。
    Gimbal::AxisTarget sineTarget(std::uint32_t now_ms) const noexcept;
    Gimbal& gimbal_;
    Mode mode_;
    uint8_t step_channel_;
    float targ_;
    SweepConfig sweep_{};
    SineConfig sine_{};
    std::uint32_t sweep_start_ms_{};
    bool sweep_running_{false};
    std::uint32_t sine_start_ms_{};
    bool sine_running_{false};
    float sine_center_rad_{};
    float reference_rad_{std::numeric_limits<float>::quiet_NaN()};
    bool trigger_prev_{false};
};
