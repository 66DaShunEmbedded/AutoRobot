#pragma once

#include <stdint.h>

enum HAL_StatusTypeDef
{
    HAL_OK,
    HAL_ERROR,
    HAL_BUSY,
    HAL_TIMEOUT
};

enum HAL_I2C_StateTypeDef
{
    HAL_I2C_STATE_READY,
    HAL_I2C_STATE_BUSY
};

enum HAL_I2C_CallbackIDTypeDef
{
    HAL_I2C_MASTER_RX_COMPLETE_CB_ID
};

struct I2C_HandleTypeDef
{
    void *hdmarx;
    HAL_I2C_StateTypeDef state;
    uint32_t error;
};

constexpr uint32_t HAL_I2C_ERROR_NONE = 0;
using I2CCallback = void (*)(I2C_HandleTypeDef *);

HAL_StatusTypeDef HAL_I2C_RegisterCallback(I2C_HandleTypeDef *hi2c,
                                           HAL_I2C_CallbackIDTypeDef id,
                                           I2CCallback callback);
HAL_StatusTypeDef HAL_I2C_IsDeviceReady(I2C_HandleTypeDef *hi2c, uint16_t address, uint32_t trials, uint32_t timeout);
HAL_StatusTypeDef HAL_I2C_Master_Receive_DMA(I2C_HandleTypeDef *hi2c, uint16_t address, uint8_t *data, uint16_t size);
HAL_I2C_StateTypeDef HAL_I2C_GetState(I2C_HandleTypeDef *hi2c);
uint32_t HAL_I2C_GetError(I2C_HandleTypeDef *hi2c);
