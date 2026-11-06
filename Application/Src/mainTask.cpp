#include "mainTask.hpp"

#include <math.h>

#include "FreeRTOS.h"
#include "action.hpp"
#include "balance.hpp"
#include "cv_ar/cv_ar.hpp"
#include "drv8874/drv8874.hpp"
#include "mg370/mg370.hpp"
#include "pos.hpp"
#include "servo/mg90s.hpp"
#include "task.h"
#include "tim.h"
#include "timencoder/timencoder.hpp"

namespace MainTask
{
namespace
{
ARController controller;
Control::CVReceiver cv_receiver(&huart3);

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

Control::BalanceDrive balance_controller(motor1, motor2, {});
// Control::Pid pos_pid(1, 0.0, 0.0, 10.0f, 1.0f, 0.001);
Control::Pid speed_pid(0.012, 0.005, 0.0, 0.15f, 0.05f, 0.001);
Control::Pid yaw_pid(0.5, 0.0, 0.0, 1.0f, 1.0f, 0.001);

float kp_pitch            = 6.2f;
float kd_gyro             = 0.127f;
static float target_angle = 0.0f;
static float currentSpeed = 0.0f;
static float gyro         = 0.0f;
static float dt           = 0.001f;
float gyro_alpha          = 0.4f;
float speed_alpha         = 0.98f;
float currentPos          = 0.0f;
static float kMaxPos      = 1.0f;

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

void initTask(void *parameters)
{
    static_cast<void>(parameters);
    if (HAL_UART_RegisterRxEventCallback(&huart3, RxCompleteCallback) != HAL_OK || cv_receiver.start() != HAL_OK)
        Error_Handler();
    while (1)
    {
        // HAL_UART_Receive(&huart3, buf, sizeof(buf), HAL_MAX_DELAY);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void balanceTask(void *parameters)
{
    static_cast<void>(parameters);
    balance_controller.init();
    while (1)
    {
        if (controller.state == MainTask::MainTaskState::RESUMED)
            balance_controller.update(getPosition());
        else if (controller.state == MainTask::MainTaskState::PAUSED)
            balance_controller.stop();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
// void balanceTask(void *parameters)
// {
//     static_cast<void>(parameters);
//     TickType_t pxPreviousWakeTime = xTaskGetTickCount();
//     motor1_driver.Init();
//     motor1_encoder.Init();

//     motor2_driver.Init();
//     motor2_encoder.Init();
//     while (1)
//     {
//         if (controller.state == MainTask::MainTaskState::RESUMED)
//         {
//             // pos_pid.setTarget(0.0f);
//             yaw_pid.setTarget(0.0f);

//             Position pos = getPosition();

//             motor1.Update();
//             motor2.Update();

//             gyro         = gyro_alpha * gyro + (1.0f - gyro_alpha) * pos.gyro_x;
//             float ground = (motor1.state.rpm - motor2.state.rpm) * M_PI / 60.0f + pos.gyro_x;
//             currentSpeed = speed_alpha * currentSpeed + (1.0f - speed_alpha) * ground;

//             speed_pid.setTarget(0.0);
//             // target_angle = 0.0f;

//             // if (fabs(pos.gyro_x) < 0.3f && fabs(pos.pitch) < 0.2f)
//             target_angle = -speed_pid.update(currentSpeed);

//             float gyro_output = -kd_gyro * gyro + kp_pitch * (target_angle - pos.pitch);

//             if (gyro_output > 1.0f)
//                 gyro_output = 1.0f;
//             if (gyro_output < -1.0f)
//                 gyro_output = -1.0f;

//             // pitch_pid.setTarget(-target_angle);
//             // float pitch_output = pitch_pid.update(pos.pitch);

//             // float pitch_output = pitch_pid.update(pos.pitch);
//             // gyro_pid.setTarget(pitch_output);
//             // float gyro_output = gyro_pid.update(pitch_rate);

//             float yaw_output = yaw_pid.update(pos.yaw);

//             motor1.setDuty(-gyro_output + yaw_output);
//             motor2.setDuty(gyro_output + yaw_output);
//             if (0)
//             {
//                 controller.state =
//                     controller.cmdReceived ? MainTask::MainTaskState::RUNNING : MainTask::MainTaskState::WAITING;
//                 controller.command = MainTask::CommandState::IDLE;
//             }
//         }
//         else if (controller.state == MainTask::MainTaskState::PAUSED)
//         {
//             motor1.Stop();
//             motor2.Stop();
//             // pos_pid.Reset();
//             speed_pid.Reset();
//             yaw_pid.Reset();

//             currentPos   = 0.0f;
//             currentSpeed = 0.0f;
//         }
//         vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(1));
//     }
// }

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

void testServoTask(void *parameters)
{
    static_cast<void>(parameters);
    servo1.Init();
    TickType_t last_wake = xTaskGetTickCount();
    servo1.SetAngle(0);
    while (true)
    {
        servo1.deltaAngle(180);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.deltaAngle(-90);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.SetAngle(180);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.deltaAngle(-180);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
    }
}

void RxCompleteCallback(UART_HandleTypeDef *huart, uint16_t size)
{
    if (huart == &huart3)
    {
        if (cv_receiver.onReceive(size) && !controller.cmdReceived)
        {
            controller.targetQueue[0] = cv_receiver.getData().position1;
            controller.targetQueue[1] = cv_receiver.getData().position2;
            controller.cmdReceived    = true;
        }
        if (cv_receiver.start() != HAL_OK)
            Error_Handler();
    }
}

}  // namespace MainTask
