#include "mainTask.hpp"

#include <math.h>

#include "FreeRTOS.h"
#include "action.hpp"
#include "balance.hpp"
#include "cv_ar/cv_ar.hpp"
#include "drv8874/drv8874.hpp"
#include "mg370/mg370.hpp"
#include "pos.hpp"
#include "sensor/tla2528.hpp"
#include "servo/mg90s.hpp"
#include "task.h"
#include "tim.h"
#include "timencoder/timencoder.hpp"

Hardware::TLA2528 tla2528(&hi2c1);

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
                controller.state == MainTask::MainTaskState::RESUMED ||
                controller.state == MainTask::MainTaskState::WAITING)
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
    balance_controller.init();
    while (1)
    {
        static uint16_t cnt = 0;
        if (controller.state == MainTask::MainTaskState::RESUMED ||
            controller.state == MainTask::MainTaskState::RUNNING ||
            controller.state == MainTask::MainTaskState::WAITING)
        {
            balance_controller.update(getPosition());
            cnt++;
            if (cnt >= 4000 && controller.state == MainTask::MainTaskState::RESUMED)
            {
                controller.state = MainTask::MainTaskState::WAITING;
            }
        }
        else if (controller.state == MainTask::MainTaskState::PAUSED)
            balance_controller.stop();
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

uint8_t current_pos         = 0;
GrayScaleState current_gray = GrayScaleState::WHITE;

void followTask(void *parameters)
{
    static_cast<void>(parameters);
    if (tla2528.init() != HAL_OK || tla2528.startDMA() != HAL_OK)
        Error_Handler();
    GPIO_PinState lastBtnState = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);

    while (1)
    {
        GPIO_PinState btnState = HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5);
        if (btnState == GPIO_PIN_SET && lastBtnState == GPIO_PIN_RESET)
            controller.command = MainTask::CommandState::POS1_WALKING;
        lastBtnState = btnState;

        tla2528.startDMA();
        if (tla2528.channel_data_[1] > 250 && tla2528.channel_data_[6] < 180)
        {
            if (controller.command == MainTask::CommandState::POS1_WALKING ||
                controller.command == MainTask::CommandState::POS2_WALKING)
            {
                if (current_gray == GrayScaleState::WHITE)
                {
                    current_gray = GrayScaleState::BLACK;
                    current_pos++;
                }
            }
        }
        else
        {
            current_gray = GrayScaleState::WHITE;
        }
        if (current_pos == controller.targetQueue[controller.targetIdx])
        {
            controller.targetIdx++;
            if (controller.command == MainTask::CommandState::POS1_WALKING)
                controller.command = MainTask::CommandState::POS1_RELEASED;
            else if (controller.command == MainTask::CommandState::POS2_WALKING)
                controller.command = MainTask::CommandState::POS2_RELEASED;
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void commandProcessTask(void *parameters)
{
    static_cast<void>(parameters);
    if (HAL_UART_RegisterRxEventCallback(&huart3, RxCompleteCallback) != HAL_OK || cv_receiver.start() != HAL_OK)
        Error_Handler();
    Control::init();
    Control::resetRelease();
    TickType_t pxPreviousWakeTime = xTaskGetTickCount();
    while (1)
    {
        if (controller.state == MainTask::MainTaskState::WAITING)
        {
            if (controller.cmdReceived)
            {
                controller.state   = MainTask::MainTaskState::RUNNING;
                controller.command = MainTask::CommandState::POS1_WALKING;
            }
        }
        else if (controller.state == MainTask::MainTaskState::RUNNING)
        {
            switch (controller.command)
            {
                case MainTask::CommandState::IDLE:
                    break;
                case MainTask::CommandState::POS1_WALKING:
                    balance_controller.setSpeed(2.5f);
                    Control::resetRelease();
                    break;
                case MainTask::CommandState::POS1_RELEASED:
                    static uint16_t cnt_wait_release1 = 0;
                    cnt_wait_release1++;
                    if (cnt_wait_release1 >= 350)
                    {
                        balance_controller.setSpeed(0.0f);
                    }
                    if (cnt_wait_release1 >= 800)
                    {
                        Control::releaseBallDown();
                    }
                    if (cnt_wait_release1 >= 1200)
                    {
                        controller.command = MainTask::CommandState::POS2_WALKING;
                    }
                    // vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(2000));
                    // Control::releaseBallDown();
                    // vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(2000));
                    break;
                case MainTask::CommandState::POS2_WALKING:
                    balance_controller.setSpeed(2.5f);
                    break;
                case MainTask::CommandState::POS2_RELEASED:

                    static uint16_t cnt_wait_release2 = 0;
                    cnt_wait_release2++;
                    if (cnt_wait_release2 >= 350)
                        balance_controller.setSpeed(0.0f);
                    if (cnt_wait_release2 >= 800)
                    {
                        Control::releaseBallUp();
                    }
                    if (cnt_wait_release2 >= 1200)
                    {
                        cnt_wait_release2  = 0;
                        controller.command = MainTask::CommandState::IDLE;
                    }
                    // Control::releaseBallUp();
                    // vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5000));
                    // controller.command = MainTask::CommandState::IDLE;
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
    servo1.Init();
    static_cast<void>(parameters);
    TickType_t last_wake = xTaskGetTickCount();
    servo1.SetAngle(0);
    while (true)
    {
        servo1.deltaAngle(180);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.SetAngle(40);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(500));
        servo1.SetAngle(130);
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
