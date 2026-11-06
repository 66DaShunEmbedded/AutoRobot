#pragma once

#include "stm32f1xx_hal.h"

namespace Hardware
{

class Mg90s
{
   public:
    struct Config
    {
        TIM_HandleTypeDef *tim = nullptr;  // 定时器句柄，例如 &htim4
        uint32_t channel       = 0U;       // 定时器通道，例如 TIM_CHANNEL_3

        float period_us     = 20000.0f;
        float min_angle_deg = 0.0f;
        float max_angle_deg = 180.0f;
        float min_pulse_us  = 500.0f;
        float max_pulse_us  = 2500.0f;
    };

    struct State
    {
        float angle_deg = 0.0f;
        float pulse_us  = 0.0f;
    };

    explicit Mg90s(const Config &init_config);

    void Init();
    void SetAngle(float angle_deg);
    void deltaAngle(float delta_deg);
    void SetPulseUs(float pulse_us);

    // 只读获取当前状态与配置，防止外部直接篡改
    const State &GetState() const { return state; }
    const Config &GetConfig() const { return config; }

   private:
    Config config;
    State state;
};

}  // namespace Hardware
