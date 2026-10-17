#pragma once

#include <stm32f1xx_hal.h>

namespace Modules
{

class mg90s
{
   public:
    struct Config
    {
        TIM_HandleTypeDef *tim = nullptr;  // 定时器句柄，例如 &htim4
        uint32_t channel       = 0U;       // 定时器通道，例如 TIM_CHANNEL_3

        // 默认赋予 MG90S 标准物理参数，实例化时可省略不填
        float period_us     = 20000.0f;  // PWM 周期：50Hz 对应 20000us
        float min_angle_deg = 0.0f;      // 最小角度 (deg)
        float max_angle_deg = 180.0f;    // 最大角度 (deg)
        float min_pulse_us  = 500.0f;    // 0度对应脉宽 (us)
        float max_pulse_us  = 2500.0f;   // 180度对应脉宽 (us)
    };

    struct State
    {
        float angle_deg = 0.0f;  // 最近一次设置的角度
        float pulse_us  = 0.0f;  // 最近一次输出的脉宽
    };

    explicit mg90s(const Config &init_config);

    void Init();
    void SetAngle(float angle_deg);
    void SetPulseUs(float pulse_us);

    // 只读获取当前状态与配置，防止外部直接篡改
    const State &GetState() const { return state; }
    const Config &GetConfig() const { return config; }

   private:
    Config config;
    State state;
};

}  // namespace Modules
