#include "mainTask.hpp"

#include "FreeRTOS.h"
#include "action.hpp"
#include "balance.hpp"
#include "cv_ar.hpp"
#include "gpio.h"
#include "main.h"
#include "task.h"
namespace MainTask
{
ARController controller;
Modules::CVReceiver cv_receiver(&huart3);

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
                    Modules::releaseBallDown();
                    vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5000));
                    controller.command = MainTask::CommandState::POS2_WALKING;
                    break;
                case MainTask::CommandState::POS2_WALKING:
                    // Handle POS2_WALKING command
                    break;
                case MainTask::CommandState::POS2_RELEASED:
                    Modules::releaseBallUp();
                    vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5000));
                    controller.command = MainTask::CommandState::IDLE;
                    break;
            }
        }
        else if (controller.state == MainTask::MainTaskState::PAUSED)
        {
            Modules::resetRelease();
        }
        vTaskDelayUntil(&pxPreviousWakeTime, pdMS_TO_TICKS(5));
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
}  // namespace MainTask
