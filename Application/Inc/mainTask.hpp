#pragma once
#include "usart.h"

namespace MainTask
{
typedef enum class State1
{
    INIT,
    WAITING,
    RUNNING,
    PAUSED,
    RESUMED,
    STOPPED
} MainTaskState;

typedef enum class State2
{
    IDLE,
    POS1_WALKING,
    POS1_RELEASED,
    POS2_WALKING,
    POS2_RELEASED

} CommandState;

typedef struct Controller
{
    MainTaskState state  = MainTaskState::INIT;
    CommandState command = CommandState::IDLE;
    int targetQueue[2]   = {-1, -1};
    int targetIdx        = 0;
    bool cmdReceived     = false;
} ARController;

void statusProcessTask(void *parameters);
void balanceTask(void *parameters);
void commandProcessTask(void *parameters);
void initTask(void *parameters);
void testMotorTask(void *parameters);
void testIMUTask(void *parameters);
void testServoTask(void *parameters);
void RxCompleteCallback(UART_HandleTypeDef *huart, uint16_t size);
}  // namespace MainTask