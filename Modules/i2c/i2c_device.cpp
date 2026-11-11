#include "i2c_device.hpp"

namespace Hardware
{
uint8_t I2CBus::devices_[8]   = {0};
uint8_t I2CBus::device_count_ = 0;
void I2CBus::handleRxInterrupt(DMA_HandleTypeDef *hdma) {}

void I2CBus::addDevice(uint8_t address)
{
    if (device_count_ < 8)
    {
        for (int i = 0; i < device_count_; i++)
            if (devices_[i] == address)
                return;
        devices_[device_count_++] = address;
    }
}
}  // namespace Hardware