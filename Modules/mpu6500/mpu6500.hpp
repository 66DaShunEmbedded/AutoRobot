#pragma once

#include "stm32f1xx_hal.h"

namespace Hardware
{

class Mpu6500
{
   public:
    // 陀螺仪量程枚举 (对应 0x1B 寄存器配置值)
    enum class Gyro : uint8_t
    {
        DPS_250,
        DPS_500,
        DPS_1000,
        DPS_2000
    };

    // 加速度计量程枚举 (对应 0x1C 寄存器配置值)
    enum class Accel : uint8_t
    {
        G_2 = 1,
        G_4,
        G_8,
        G_16
    };

    struct Config
    {
        SPI_HandleTypeDef *spi;
        GPIO_TypeDef *cs_port;
        uint16_t cs_pin;
        Gyro gyro;
        Accel accel;
    };
    struct Feedback
    {
        float accel_x;
        float accel_y;
        float accel_z;
        float gyro_x;
        float gyro_y;
        float gyro_z;
        float temp;
    } feedback;

    explicit Mpu6500(const Config &init_config);
    void Init();
    void ReadData(float &accel_x, float &accel_y, float &accel_z, float &gyro_x, float &gyro_y, float &gyro_z);
    HAL_StatusTypeDef ReadDMAData();
    void ParseDMAData();
    void HandleTransferError();

   private:
    Config config;

    float accelScale;
    float gyroScale;

    uint8_t dma_tx_data[20]{0};
    uint8_t dma_rx_data[20]{0};

    void WriteRegister(uint8_t reg, uint8_t value);
    uint8_t ReadRegister(uint8_t reg);

    void CsHigh() const { HAL_GPIO_WritePin(config.cs_port, config.cs_pin, GPIO_PIN_SET); }
    void CsLow() const { HAL_GPIO_WritePin(config.cs_port, config.cs_pin, GPIO_PIN_RESET); }
};
}  // namespace Hardware