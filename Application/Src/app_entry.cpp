/**
 * @file app_entry.cpp
 */

#include "../Inc/mainTask.hpp"
#include "FreeRTOS.h"
#include "main.h"
#include "pos.hpp"
#include "task.h"

StackType_t status_process_task_stack[256];
StaticTask_t status_process_task_tcb;

StackType_t init_task_stack[256];
StaticTask_t init_task_tcb;

StackType_t servo_task_stack[256];
StaticTask_t servo_task_tcb;

StackType_t balance_task_stack[256];
StaticTask_t balance_task_tcb;

StackType_t command_process_task_stack[256];
StaticTask_t command_process_task_tcb;

StackType_t pos_calculate_task_stack[256];
StaticTask_t pos_calculate_task_tcb;

namespace
{

}  // namespace

/**
 * @brief Start the Application
 */
void StartApplication()
{
    xTaskCreateStatic(MainTask::statusProcessTask,
                      "StatusProcessTask",
                      256,
                      nullptr,
                      1,
                      status_process_task_stack,
                      &status_process_task_tcb);
    xTaskCreateStatic(MainTask::balanceTask, "BalanceTask", 256, nullptr, 1, balance_task_stack, &balance_task_tcb);
    xTaskCreateStatic(MainTask::commandProcessTask,
                      "CommandProcessTask",
                      256,
                      nullptr,
                      1,
                      command_process_task_stack,
                      &command_process_task_tcb);
    xTaskCreateStatic(
        posCalculateTask, "PosCalculateTask", 256, nullptr, 1, pos_calculate_task_stack, &pos_calculate_task_tcb);
    xTaskCreateStatic(MainTask::initTask, "InitTask", 256, nullptr, 1, init_task_stack, &init_task_tcb);
    // xTaskCreateStatic(MainTask::testServoTask, "testServoTask", 256, NULL, 1, servo_task_stack, &servo_task_tcb);
    // xTaskCreateStatic(MainTask::balanceTask, "balanceTask", 256, NULL, 1, balance_task_stack, &balance_task_tcb);
}