#pragma once

#include "main.h"
#include <cstdint>


namespace Modules
{
class mg90s
{
public:

    struct Config
    {
        TIM_HandleTypeDef *tim;  // &htim4
        uint32_t channel;        // TIM_CHANNEL_3

        float period_us;         // PWM 周期，舵机是 20000 us
                                //  舵机要求高电平持续多少秒 诸如此类的东西
                                // 用高电平持续多少秒/period us来得到比例

        float min_angle_deg;     // 最小角度比如 0
        float max_angle_deg;     // 最大角度比如 180
        float min_pulse_us;      // 最小角度对应的脉宽比如 500
        float max_pulse_us;      // 最大角度对应的脉宽比如 2500
    } config;

    struct State
    {
        float angle_deg = 0.0f;  //最近一次设置的角度
        float pulse_us = 0.0f;   //最近一次输出的脉宽
    } state;

    explicit mg90s(const Config &init_config);
    void Init();
    void SetAngle(float angle_deg);
    void SetPulseUs(float pulse_us);    
};
}  // namespace Modules