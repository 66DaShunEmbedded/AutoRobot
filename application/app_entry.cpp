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

#include "mg90s.hpp"

extern "C"
{
    extern TIM_HandleTypeDef htim4;  // 舵机 PWM
}

namespace
{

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

Modules::mg370 motor1(motor1_driver, motor1_encoder);
// 舵机上电后先转到的安全角度，避免一上电就撞到机构
constexpr float kServoInitialAngleDeg = 90.0f;

Modules::mg90s servo(Modules::mg90s::Config{
    &htim4,         // maybe要改
    TIM_CHANNEL_3,  // maybe要改
    20000.0f,       // 要改period_us：20 ms，必须和 CubeMX 里 TIM4 的配置一样
    // period_us = (Prescaler + 1) × (Counter Period + 1) ÷ 定时器时钟频率（MHz
    0.0f,     // min_angle_deg
    180.0f,   // max_angle_deg
    500.0f,   // min_pulse_us
    2500.0f,  // max_pulse_us
});

StackType_t blink_task_stack[configMINIMAL_STACK_SIZE];
StaticTask_t blink_task_tcb;

StackType_t motor_task_stack[256];
StaticTask_t motor_task_tcb;
constexpr uint32_t kServoTaskStackSize = configMINIMAL_STACK_SIZE * 2U;

StackType_t servo_task_stack[kServoTaskStackSize];
StaticTask_t servo_task_tcb;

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
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(Modules::kControlPeriodMs));
        // 确保与update时间 没关系 一定要让PID 的dt 确保正确
        // 同时自动把 last_wake 更新成这个新时刻，留给下一次循环用。
        motor1.Update();
    }
}
void ServoTask(void *parameters)
{
    static_cast<void>(parameters);

    servo.Init();  // 启动PWM
    servo.SetAngle(kServoInitialAngleDeg);

    while (true)
    {
        // 测试用：每秒在 0° 和 180° 之间来回转一次，确认舵机能动
        // 正式使用时删掉这几行，改成根据需要调用 servo.SetAngle()
        // servo.SetAngle(0.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));
        // servo.SetAngle(180.0f);
        // vTaskDelay(pdMS_TO_TICKS(1000));

        vTaskDelay(pdMS_TO_TICKS(1000));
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
    xTaskCreateStatic(ServoTask, "servo", kServoTaskStackSize, nullptr, 1U, servo_task_stack, &servo_task_tcb);
}
