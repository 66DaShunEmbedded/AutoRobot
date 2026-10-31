/**
 * @file app_entry.cpp
 */

#include "../Inc/mainTask.hpp"
#include "FreeRTOS.h"
#include "main.h"
#include "task.h"

StackType_t status_process_task_stack[256];
StaticTask_t status_process_task_tcb;

StackType_t balance_task_stack[256];
StaticTask_t balance_task_tcb;

StackType_t command_process_task_stack[256];
StaticTask_t command_process_task_tcb;

StackType_t test_motor_task_stack[256];
StaticTask_t test_motor_task_tcb;
StackType_t test_servo_task_stack[256];
StaticTask_t test_servo_task_tcb;
StackType_t test_imu_task_stack[256];
StaticTask_t test_imu_task_tcb;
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
    // xTaskCreateStatic(MainTask::testIMUTask, "TestIMUTask", 256, nullptr, 1, test_imu_task_stack,
    // &test_imu_task_tcb);
    xTaskCreateStatic(
        MainTask::testMotorTask, "TestMotorTask", 256, nullptr, 1, test_motor_task_stack, &test_motor_task_tcb);
    // xTaskCreateStatic(
    // MainTask::testServoTask, "TestServoTask", 256, nullptr, 1, test_servo_task_stack, &test_servo_task_tcb);
}
