#pragma once

#include "attitude.hpp"
#include "spi.h"

void posCalculateTask(void *parameters);
const Position &getPosition();

extern "C" void HAL_SPI_TxRxCpltCallback(SPI_HandleTypeDef *hspi);

extern "C" void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
