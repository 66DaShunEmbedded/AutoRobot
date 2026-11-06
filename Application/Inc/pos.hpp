#pragma once

#include <stdint.h>

#include "FreeRTOS.h"
#include "spi.h"
#include "task.h"

typedef struct
{
    float pitch;
    float yaw;
    float gyro_x;
    float gyro_y;
    float gyro_z;
} Position;

extern TaskHandle_t posCalculateTaskHandle;

void posCalculateTask(void *parameters);

void calculatePosition();

const Position &getPosition();

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
