#pragma once

#include "drv8874/drv8874.hpp"
#include "pid/pid.hpp"
#include "stm32f1xx_hal.h"
#include "timencoder/timencoder.hpp"

namespace Hardware
{
// 编码器每圈输出 500 个周期， 采用正交 x4 计数，减速比34，输出轴每圈计数 = 500 × 4 × 34
constexpr float kCountsPerRev         = 500.0f * 4.0f * 34.0f;
constexpr uint32_t kFeedbackTimeoutMs = 200U;
constexpr uint32_t kControlPeriodMs   = 1U;                          // 370MotorTask延时 ms
constexpr float kControlPeriodS       = kControlPeriodMs / 1000.0f;  // s
class Mg370
{
   public:
    struct State
    {
        float target_rpm     = 0.0f;
        float rpm            = 0.0f;
        float duty           = 0.0f;
        int32_t total_counts = 0;
        bool enabled         = false;
        bool isConnected     = true;
    } state;

    Control::Pid pid{0.005f, 0.1f, 0.0f, 1.0f, 15.0f, kControlPeriodS};  // 用于传给两个电机 构造pid

    Mg370(Drv8874 &driver, TimEncoder &encoder);

    void init();
    void setTargetRpm(float rpm);
    void stop();
    void update();
    void setDuty(float duty);

   private:
    Drv8874 &driver_;
    TimEncoder &encoder_;
    uint32_t last_feedback_tick_ = 0U;
};

}  // namespace Hardware