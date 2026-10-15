/**
 * @file app_entry.cpp
 */

#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

#include "drv8874.hpp"
#include "mg370.hpp"
#include "timencoder.hpp"

extern "C"
{
extern TIM_HandleTypeDef htim1;  // 两个电机的PWM
extern TIM_HandleTypeDef htim2;  // 电机1编码器
extern TIM_HandleTypeDef htim3;  // 电机2编码器
}

namespace
{
constexpr uint32_t kControlPeriodMs = 10U; //370MotorTask延时 ms
constexpr float kControlPeriodS = kControlPeriodMs / 1000.0f;//s

// 输出轴转一圈的计数 = 编码器线数 × 4 × 减速比
constexpr float kCountsPerRev = 11.0f * 4.0f * 30.0f;


const Modules::Pid::Config kSpeedPidConfig{ //用于传给两个电机 构造pid
    0.002f,            // kp
    0.02f,             // ki
    0.0f,              // kd
    1.0f,              // output_limit：占空比上限
    0.0f,      // integral_limit ？？？
    kControlPeriodS,   // dt 每醒来一次update一次 dt即motor延时 单位s
};
//电机1
Modules::Drv8874 motor1_driver(Modules::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_1,  // pwm_channel
    GPIOB,          // ph_port
    GPIO_PIN_4,     // ph_pin
    false,          // invert
});
Modules::TimEncoder motor1_encoder(Modules::TimEncoder::Config{
    &htim2,  // tim
    false,   // invert
});

Modules::mg370 motor1(motor1_driver, motor1_encoder, Modules::mg370::Config{kCountsPerRev}, kSpeedPidConfig);

//电机2
Modules::Drv8874 motor2_driver(Modules::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_2,  // pwm_channel
    GPIOB,          // ph_port
    GPIO_PIN_5,     // ph_pin
    false,          // invert
});

Modules::TimEncoder motor2_encoder(Modules::TimEncoder::Config{
    &htim3,  // tim
    false,   // invert
});

Modules::mg370 motor2(motor2_driver, motor2_encoder, Modules::mg370::Config{kCountsPerRev}, kSpeedPidConfig);
//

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
    motor2_driver.Init();
    motor1_encoder.Init();
    motor2_encoder.Init();
    //开始输出为0的PWM以及开始读取数据

    motor1.SetTargetRpm(0.0f);
    motor2.SetTargetRpm(0.0f);

    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(kControlPeriodMs));
        //确保与update时间 没关系 一定要让PID 的dt 确保正确
        //同时自动把 last_wake 更新成这个新时刻，留给下一次循环用。
        motor1.Update();
        motor2.Update();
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
