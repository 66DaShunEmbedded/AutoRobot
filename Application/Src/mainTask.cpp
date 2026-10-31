#include "mainTask.hpp"

#include "FreeRTOS.h"
#include "action.hpp"
#include "cv_ar/cv_ar.hpp"
#include "drv8874/drv8874.hpp"
#include "mg370/mg370.hpp"
#include "mpu6500/mpu6500.hpp"
#include "servo/mg90s.hpp"
#include "spi.h"
#include "task.h"
#include "tim.h"
#include "timencoder/timencoder.hpp"

namespace MainTask
{
namespace
{
ARController controller;
Control::CVReceiver cv_receiver(&huart3);
Hardware::Mpu6500 mpu(Hardware::Mpu6500::Config{&hspi2,       // spi
                                                GPIOB,        // cs_port
                                                GPIO_PIN_12,  // cs_pin
                                                Hardware::Mpu6500::Gyro::DPS_2000,
                                                Hardware::Mpu6500::Accel::G_8});
extern "C"
{
    extern TIM_HandleTypeDef htim1;  // 两个电机的PWM
    extern TIM_HandleTypeDef htim2;  // 电机1编码器
    extern TIM_HandleTypeDef htim3;  // 电机2编码器
}
}  // namespace

Hardware::Mg90s servo1({&htim4,           // pwm_tim
                        TIM_CHANNEL_3});  // Example servo initialization

// 电机1
Hardware::Drv8874 motor1_driver(Hardware::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_1,  // pwm_channel
    GPIOA,          // ph_port
    GPIO_PIN_12,    // ph_pin
    false,          // invert
});

Hardware::TimEncoder motor1_encoder(Hardware::TimEncoder::Config{
    &htim2,  // tim
    false,   // invert
});

Hardware::Mg370 motor1(motor1_driver, motor1_encoder);

Hardware::Drv8874 motor2_driver(Hardware::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_2,  // pwm_channel
    GPIOA,          // ph_port
    GPIO_PIN_11,    // ph_pin
    false,          // invert
});

Hardware::TimEncoder motor2_encoder(Hardware::TimEncoder::Config{
    &htim3,  // tim
    false,   // invert
});

Hardware::Mg370 motor2(motor2_driver, motor2_encoder);

StackType_t motor_task_stack[256];
StaticTask_t motor_task_tcb;

void statusProcessTask(void *parameters)
{
    static_cast<void>(parameters);
    GPIO_PinState lastBtnState    = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();
    while (1)
    {
        GPIO_PinState btnState = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_1);
        if (btnState == GPIO_PIN_SET && lastBtnState == GPIO_PIN_RESET)
        {
            // Handle button state change here
            if (controller.state == MainTask::MainTaskState::RUNNING ||
                controller.state == MainTask::MainTaskState::RESUMED)
                controller.state = MainTask::MainTaskState::PAUSED;
            else if (controller.state == MainTask::MainTaskState::PAUSED ||
                     controller.state == MainTask::MainTaskState::INIT)
                controller.state = MainTask::MainTaskState::RESUMED;
        }
        lastBtnState = btnState;
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(100));
    }
}

void balanceTask(void *parameters)
{
    static_cast<void>(parameters);
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();

    while (1)
    {
        if (controller.state == MainTask::MainTaskState::RESUMED)
        {
            // ...

            // TODO: 小车达到直立状态
            if (0)
            {
                controller.state =
                    controller.cmdReceived ? MainTask::MainTaskState::RUNNING : MainTask::MainTaskState::WAITING;
                controller.command = MainTask::CommandState::IDLE;
            }
        }
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(1));
    }
}

void commandProcessTask(void *parameters)
{
    static_cast<void>(parameters);
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();
    while (1)
    {
        if (controller.state == MainTask::MainTaskState::RUNNING)
        {
            switch (controller.command)
            {
                case MainTask::CommandState::IDLE:
                    controller.command = MainTask::CommandState::POS1_WALKING;
                case MainTask::CommandState::POS1_WALKING:
                    // Handle POS1_WALKING command

                    break;
                case MainTask::CommandState::POS1_RELEASED:
                    Control::releaseBallDown();
                    vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5000));
                    controller.command = MainTask::CommandState::POS2_WALKING;
                    break;
                case MainTask::CommandState::POS2_WALKING:
                    // Handle POS2_WALKING command
                    break;
                case MainTask::CommandState::POS2_RELEASED:
                    Control::releaseBallUp();
                    vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5000));
                    controller.command = MainTask::CommandState::IDLE;
                    break;
            }
        }
        else if (controller.state == MainTask::MainTaskState::PAUSED)
        {
            Control::resetRelease();
        }
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5));
    }
}

void testMotorTask(void *parameters)
{
    static_cast<void>(parameters);
    motor1_driver.Init();
    motor1_encoder.Init();

    motor2_driver.Init();
    motor2_encoder.Init();
    // 开始输出为0的PWM以及开始读取数据

    motor1.SetTargetRpm(150.0f);
    motor2.SetTargetRpm(-150.0f);
    TickType_t last_wake = xTaskGetTickCount();

    while (true)
    {
        motor1.Update();
        motor2.Update();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(Hardware::kControlPeriodMs));
    }
}

void testIMUTask(void *parameters)
{
    static_cast<void>(parameters);
    mpu.Init();
    mpu.ReadDMAData();
    while (true)
    {
        vTaskDelay(pdMS_TO_TICKS(Hardware::kControlPeriodMs));
    }
}

void testServoTask(void *parameters)
{
    static_cast<void>(parameters);
    servo1.Init();
    TickType_t last_wake = xTaskGetTickCount();
    servo1.SetAngle(0);
    while (true)
    {
        servo1.SetAngle(90);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.SetAngle(-90);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
    }
}

extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart3)
    {
        if (!controller.cmdReceived)
        {
            cv_receiver.onReceive(size);
            controller.targetQueue[0] = cv_receiver.getData().position1;
            controller.targetQueue[1] = cv_receiver.getData().position2;
            controller.cmdReceived    = true;
        }
    }
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi2)  // 换成你实际接 MPU6500 的 hspi 句柄
    {
        mpu.ParseDMAData();  // 直接拉高 CS 并解析数据！
        mpu.ReadDMAData();
    }
}

}  // namespace MainTask
