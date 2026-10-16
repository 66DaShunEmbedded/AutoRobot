#pragma once

#include <stm32f1xx_hal.h>

#include "encoder.hpp"
#include "motor_driver.hpp"
#include "pid.hpp"

namespace Modules
{

class mg370
{
   public:
    /* 编码器装在电机尾部 测的是内部轴 但我们关心的是输出轴
     */
    struct Config
    {
        float counts_per_rev;  // 输出轴转一圈 编码器记多少个数
        // counts_per_rev = 减速比（原因见上）* 编码器线数 * x 看数哪个相 决定x AB两个传感器
        /*线数就是电机内部的轴转一圈，传感器输出多少个方波。
        一对 N、S 极经过传感器，就产生一个完整的方波（一次高、一次低）*/
    } config;

    struct State
    {
        float target_rpm     = 0.0f;
        float rpm            = 0.0f;
        float duty           = 0.0f;   // 记录最近一次发给驱动芯片的占空比
        int32_t total_counts = 0;      // 编码器累计计数，方便调试的时候手转一圈看对不对
        bool enabled         = false;  // 闭环有没有在运行
        bool isConnected     = true;
    } state;

    Pid pid;

    mg370(MotorDriver &driver, Encoder &encoder, const Config &init_config, const Pid::Config &pid_config);

    void SetTargetRpm(float rpm);  // 设置目标转速，开启闭环控制
    void Stop();                   // 停止：输出 0，清空 PID
    void Update();                 // 读数据 控制电机

   private:
    MotorDriver &driver_;
    Encoder &encoder_;
    uint32_t last_feedback_tick_ = 0U;
};

}  // namespace Modules