#pragma once

#include <stm32f1xx_hal.h>

#include "encoder.hpp"
#include "motor_driver.hpp"
#include "pid.hpp"

namespace Modules
{
namespace
{

// 编码器每圈输出 500 个周期， 采用正交 x4 计数，减速比34，输出轴每圈计数 = 500 × 4 × 34
constexpr float kCountsPerRev         = 500.0f * 4.0f * 34.0f;
constexpr uint32_t kFeedbackTimeoutMs = 500U;
constexpr uint32_t kControlPeriodMs   = 15U;                         // 370MotorTask延时 ms
constexpr float kControlPeriodS       = kControlPeriodMs / 1000.0f;  // s
}  // namespace
class mg370
{
   public:
    /* 编码器装在电机尾部 测的是内部轴 但我们关心的是输出轴
     */
    struct State
    {
        float target_rpm     = 0.0f;
        float rpm            = 0.0f;
        float duty           = 0.0f;   // 记录最近一次发给驱动芯片的占空比
        int32_t total_counts = 0;      // 编码器累计计数，方便调试的时候手转一圈看对不对
        bool enabled         = false;  // 闭环有没有在运行
        bool isConnected     = true;
    } state;

    PID::Pid pid{0.008f, 0.1f, 0.0f, 1.0f, 15.0f, kControlPeriodS};  // 用于传给两个电机 构造pid

    mg370(MotorDriver &driver, Encoder &encoder);

    void SetTargetRpm(float rpm);  // 设置目标转速，开启闭环控制
    void Stop();                   // 停止：输出 0，清空 PID
    void Update();                 // 读数据 控制电机

   private:
    MotorDriver &driver_;
    Encoder &encoder_;
    uint32_t last_feedback_tick_ = 0U;
};

}  // namespace Modules