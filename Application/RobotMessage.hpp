#pragma once

#include "btb_message.hpp"
#include <cstdint>

//云台下发的控制命令
struct Ctrl_By_Gimbal{
    float vx;
    float vy;
    uint8_t mode;
    uint8_t toggle;
};
/**
* 上位机下发的云台控制命令
*/
struct Ctrl_By_PC{
    uint8_t yaw_mode;//0:速度模式 1:无前馈角度模式 2:有前馈角度模式
    float yaw_angle;//rad
    float yaw_speed;//rad/s
    float yaw_accel;//rad/s^2
    uint8_t pitch_mode;//0:速度模式 1:无前馈角度模式 2:有前馈角度模式
    float pitch_angle;//rad
    float pitch_speed;//rad/s
    float pitch_accel;//rad/s^2
    uint8_t toggle;
};
/**
* 云台反馈数据
*/
struct Gimbal_Feedback{
    uint8_t enable;
    float spd;
    uint32_t timestamp; 
    float w;
    float x;
    float y;
    float z;
    uint8_t fire;
};

using GimbalFeedbackMessage = BtbMessage<Gimbal_Feedback>;
using GimbalCommandMessage = BtbMessage<Ctrl_By_Gimbal>;
using PCCommandMessage = BtbMessage<Ctrl_By_PC>;
uint16_t constexpr GimbalCommandCanId = 0x220;
uint16_t constexpr GimbalFeedbackCanId = 0x224;
uint16_t constexpr PCCommandCanId = 0x222;

/**
* 底盘状态反馈：由底盘板采样并发送（CAN 0x226）。
* 线上 30 字节（补齐到 32 字节单帧 FD），小端，按字段声明顺序紧密排列（BtbCodec 逐字段编码，无填充）。
* header（std_msgs/Header，主机接收时间）由主机在收帧时填充，MCU 不发。
*/
struct Chassis_Feedback{
    std::uint32_t device_timestamp_ms;  // 采样时刻 HAL_GetTick()，MCU 上电毫秒
    bool valid;                         // 参与解算的轮速都新鲜（<= 20 ms）且能解出全向速度；为假时速度报 0
    float actual_vx;                    // 底盘机体系 +x 向前，m/s（轮速里程计实测）
    float actual_vy;                    // +y 向左，m/s
    float actual_yaw_rate;              // +z 向上、逆时针为正，rad/s
    float power_actual;                 // 限幅后模型预测功率，W；仅四轮 M3508，不含发射机构与云台
    float power_limit;                  // 当前生效功率预算，W
    std::uint8_t limit_flags;           // bit0 功率限幅 / bit1 加速度限幅(保留) / bit2 自旋削减 /
                                        // bit3 指令被丢弃 / bit4 功率模型失效（电流已清零，power_* 无意义）
    float gimbal_yaw_offset_rad;        // 云台偏角：yaw 编码器换算的有符号最短角差 [-π, π)，rad；
                                        // 与控制器状态无关，编码器不可用为 NaN
};

using ChassisFeedbackMessage = BtbMessage<Chassis_Feedback>;
uint16_t constexpr ChassisFeedbackCanId = 0x226;
static_assert(ChassisFeedbackMessage::kPayloadSize == 30);
