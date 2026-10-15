#include "cv_task.hpp"
#include "cv_ar.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace
{

Modules::CVReceiver cv_receiver(&huart2);

StackType_t cv_task_stack[256];
StaticTask_t cv_task_tcb;

void CVTask(void* parameters)
{
    static_cast<void>(parameters);

    if (cv_receiver.start() != HAL_OK)
    {
        cv_receiver.onError();
    }

    while (true)
    {
        cv_receiver.update();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

} // namespace

extern "C" void HAL_UARTEx_RxEventCallback(
    UART_HandleTypeDef* huart,
    uint16_t size)
{
    if (huart == &huart2)
    {
        cv_receiver.onReceive(size);
    }
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    if (huart == &huart2)
    {
        cv_receiver.onError();
    }
}

namespace Modules
{

void StartCVTask()
{
    xTaskCreateStatic(
        CVTask,
        "cv",
        256,
        nullptr,
        2U,
        cv_task_stack,
        &cv_task_tcb
    );
}

bool GetCVResult(CVData& result)
{
    taskENTER_CRITICAL();

    bool ready = cv_receiver.hasResult();

    if (ready)
    {
        result = cv_receiver.getData();
    }
    else
    {
        result = {};
    }

    taskEXIT_CRITICAL();

    return ready;
}

void ResetCVResult()
{
    cv_receiver.reset();
}

} // namespace Modules