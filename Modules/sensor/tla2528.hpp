#pragma once
#include "i2c.h"

namespace Hardware
{

class TLA2528
{
   public:
    TLA2528(I2C_HandleTypeDef *hi2c) : hi2c_(hi2c) {};
    HAL_StatusTypeDef startDMA();
    HAL_StatusTypeDef init();
    bool isReady() const;
    bool hasError() const;
    static uint16_t channel_data_[8];
    static uint16_t channelsa[8];

   private:
    HAL_StatusTypeDef status;
    HAL_StatusTypeDef writeReg(uint8_t reg, uint8_t val);
    static void handleReceiveComplete(I2C_HandleTypeDef *hi2c);

    static TLA2528 *instance_;
    I2C_HandleTypeDef *hi2c_;
    static uint8_t adc_dma_buf[16];
};
}  // namespace Hardware