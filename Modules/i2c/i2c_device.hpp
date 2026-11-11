#pragma once

#include "i2c.h"

namespace Hardware
{
class I2CBus
{
   public:
    I2CBus(I2C_HandleTypeDef *hi2c) : hi2c_(hi2c) {}
    void addDevice(uint8_t address);
    void handleRxInterrupt(DMA_HandleTypeDef *hdma);

   private:
    I2C_HandleTypeDef *hi2c_;
    static uint8_t devices_[8];
    static uint8_t device_count_;
};
}  // namespace Hardware
