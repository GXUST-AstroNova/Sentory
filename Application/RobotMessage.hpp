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
};

using GimbalFeedbackMessage = BtbMessage<Gimbal_Feedback>;
using GimbalCommandMessage = BtbMessage<Ctrl_By_Gimbal>;
using PCCommandMessage = BtbMessage<Ctrl_By_PC>;
uint16_t constexpr GimbalCommandCanId = 0x220;
uint16_t constexpr GimbalFeedbackCanId = 0x224;
uint16_t constexpr PCCommandCanId = 0x222;
