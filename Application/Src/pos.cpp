#include "pos.hpp"

#include "FreeRTOS.h"
#include "mpu6500/mpu6500.hpp"
#include "task.h"

Control::AttitudeEstimator estimator;
namespace
{
Hardware::Mpu6500 mpu(Hardware::Mpu6500::Config{
    &hspi2, GPIOA, GPIO_PIN_10, Hardware::Mpu6500::Gyro::DPS_2000, Hardware::Mpu6500::Accel::G_8});
TaskHandle_t pos_calculate_task_handle = nullptr;
}  // namespace

void posCalculateTask(void *parameters)
{
    static_cast<void>(parameters);
    pos_calculate_task_handle = xTaskGetCurrentTaskHandle();
    mpu.Init();
    while (1)
    {
        uint32_t notification = ulTaskNotifyTake(pdTRUE, 2U);
        if (notification > 0)
        {
            mpu.ParseDMAData();
            const Hardware::Mpu6500::Feedback &feedback = mpu.feedback;
            estimator.update(feedback.accel_y, feedback.accel_z, feedback.gyro_x, feedback.gyro_y, feedback.gyro_z);
        }
    }
}

const Position &getPosition() { return estimator.position(); }

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    static_cast<void>(GPIO_Pin);
    mpu.ReadDMAData();
}

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == &hspi2 && pos_calculate_task_handle != nullptr)
    {
        BaseType_t higher_priority_task_woken = pdTRUE;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_10, GPIO_PIN_SET);
        vTaskNotifyGiveFromISR(pos_calculate_task_handle, &higher_priority_task_woken);
        portYIELD_FROM_ISR(higher_priority_task_woken);
    }
}
