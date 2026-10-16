/**
 * @file app_entry.cpp
 */

#include "FreeRTOS.h"
#include "drv8874.hpp"
#include "main.h"
#include "mg370.hpp"
#include "task.h"
#include "timencoder.hpp"

extern "C"
{
    extern TIM_HandleTypeDef htim1;  // 两个电机的PWM
    extern TIM_HandleTypeDef htim2;  // 电机1编码器
    extern TIM_HandleTypeDef htim3;  // 电机2编码器
}

namespace
{
constexpr uint32_t kControlPeriodMs = 15U;                         // 370MotorTask延时 ms
constexpr float kControlPeriodS     = kControlPeriodMs / 1000.0f;  // s

// 编码器每圈输出 500 个周期， 采用正交 x4 计数，减速比34，输出轴每圈计数 = 500 × 4 × 34
constexpr float kCountsPerRev = 500.0f * 4.0f * 34.0f;

const Modules::Pid::Config kSpeedPidConfig{// 用于传给两个电机 构造pid
                                           0.008f,
                                           0.1f,
                                           0.0f,
                                           1.0f,
                                           15.0f,
                                           kControlPeriodS};

// 电机1
Modules::Drv8874 motor1_driver(Modules::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_1,  // pwm_channel
    GPIOC,          // ph_port
    GPIO_PIN_14,    // ph_pin
    false,          // invert
});

Modules::TimEncoder motor1_encoder(Modules::TimEncoder::Config{
    &htim2,  // tim
    false,   // invert
});

Modules::mg370 motor1(motor1_driver, motor1_encoder, Modules::mg370::Config{kCountsPerRev}, kSpeedPidConfig);

StackType_t blink_task_stack[configMINIMAL_STACK_SIZE];
StaticTask_t blink_task_tcb;

StackType_t motor_task_stack[256];
StaticTask_t motor_task_tcb;

void BlinkTask(void *parameters)
{
    static_cast<void>(parameters);

    HAL_GPIO_WritePin(LED1_GPIO_Port, LED1_Pin, GPIO_PIN_RESET);

    while (true)
    {
        HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}

void MotorTask(void *parameters)
{
    static_cast<void>(parameters);

    motor1_driver.Init();
    motor1_encoder.Init();
    // 开始输出为0的PWM以及开始读取数据

    motor1.SetTargetRpm(150.0f);
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kControlPeriodMs));
        // 确保与update时间 没关系 一定要让PID 的dt 确保正确
        // 同时自动把 last_wake 更新成这个新时刻，留给下一次循环用。
        motor1.Update();
    }
}

}  // namespace

/**
 * @brief Start the application
 */
void StartApplication()
{
    xTaskCreateStatic(BlinkTask, "blink", configMINIMAL_STACK_SIZE, nullptr, 1U, blink_task_stack, &blink_task_tcb);
    xTaskCreateStatic(MotorTask, "motor", 256, nullptr, 2U, motor_task_stack, &motor_task_tcb);
}
