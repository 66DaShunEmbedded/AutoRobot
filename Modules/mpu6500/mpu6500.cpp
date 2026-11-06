#include "mpu6500.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace Hardware

{
// 编译期常量：物理单位换算与核心寄存器地址
constexpr float kDeg2Rad = 3.1415926535f / 180.0f;
constexpr float kGravity = 9.80665f;

constexpr uint8_t kRegConfig       = 0x1A;
constexpr uint8_t kRegGyroConfig   = 0x1B;
constexpr uint8_t kRegAccelConfig  = 0x1C;
constexpr uint8_t kRegAccelConfig2 = 0x1D;
constexpr uint8_t kRegAccelXoutH   = 0x3B;  // 数据连续读取起始地址
constexpr uint8_t kRegSignalReset  = 0x68;
constexpr uint8_t kRegUserCtrl     = 0x6A;
constexpr uint8_t kRegPwrMgmt1     = 0x6B;
constexpr uint8_t kRegPwrMgmt2     = 0x6C;
constexpr uint8_t kRegWhoAmI       = 0x75;
constexpr uint8_t kSMPLRT_DIV      = 0x19;
constexpr uint8_t kRegIntPinCfg    = 0x37;  // 中断/旁路引脚配置
constexpr uint8_t kRegIntEnable    = 0x38;  // 中断使能寄存器

// 定义“寄存器值 - 转换系数”绑定结构体
struct FsrMap
{
    uint8_t reg;  // 写入寄存器的配置值
    float scale;  // 对应的物理量转换系数
};

// 🌟 陀螺仪一一对应表 (编译期直接算好常数，存于 Flash)
constexpr FsrMap kGyroMap[4] = {
    {0x00, (1.0f / 131.0f) * kDeg2Rad},  // [0] DPS_250
    {0x08, (1.0f / 65.5f) * kDeg2Rad},   // [1] DPS_500
    {0x10, (1.0f / 32.8f) * kDeg2Rad},   // [2] DPS_1000
    {0x18, (1.0f / 16.384f) * kDeg2Rad}  // [3] DPS_2000
};

// 🌟 加速度计一一对应表
constexpr FsrMap kAccelMap[4] = {
    {0x00, (1.0f / 16384.0f) * kGravity},  // [0] G_2
    {0x08, (1.0f / 8192.0f) * kGravity},   // [1] G_4
    {0x10, (1.0f / 4096.0f) * kGravity},   // [2] G_8
    {0x18, (1.0f / 2048.0f) * kGravity}    // [3] G_16
};

Mpu6500::Mpu6500(const Config &init_config) : config(init_config) {}

void Mpu6500::Init()
{
    CsHigh();                        // 先拉高CS
    vTaskDelay(pdMS_TO_TICKS(100));  // 等待10ms，确保CS拉高稳定

    const uint8_t accelReg = kAccelMap[static_cast<uint8_t>(config.accel)].reg;
    const uint8_t gyroReg  = kGyroMap[static_cast<uint8_t>(config.gyro)].reg;
    accelScale             = kAccelMap[static_cast<uint8_t>(config.accel)].scale;
    gyroScale              = kGyroMap[static_cast<uint8_t>(config.gyro)].scale;

    dma_tx_data[0] = kRegAccelXoutH | 0x80;
    for (int i = 1; i < 15; i++)
    {
        dma_tx_data[i] = 0;
    }

    // 2. 电源管理复位 (0x6B = 0x80)，等待 100ms 让芯片彻底完成内部复位
    WriteRegister(kRegPwrMgmt1, 0x80);
    vTaskDelay(pdMS_TO_TICKS(100));

    WriteRegister(kRegSignalReset, 0x07);
    vTaskDelay(pdMS_TO_TICKS(100));  // 等待100ms，确保信号复位完成

    // 4. 唤醒芯片并选择自动时钟源 PLL (0x6B = 0x01)，必须延时等待振荡器稳定！
    WriteRegister(kRegPwrMgmt1, 0x01);
    vTaskDelay(pdMS_TO_TICKS(10));      // 等待10ms，确保振荡器稳定
    WriteRegister(kRegPwrMgmt2, 0x00);  // 使能所有轴

    WriteRegister(kRegUserCtrl, 0x10);
    WriteRegister(kSMPLRT_DIV, 0x00);
    WriteRegister(kRegConfig, 0x03);
    WriteRegister(kRegGyroConfig, gyroReg);
    WriteRegister(kRegAccelConfig, accelReg);
    WriteRegister(kRegAccelConfig2, 0x03);
    WriteRegister(kRegIntPinCfg, 0x30);
    WriteRegister(kRegIntEnable, 0x01);

    __HAL_SPI_DISABLE(config.spi);
    MODIFY_REG(config.spi->Instance->CR1, SPI_CR1_BR, 2);
    __HAL_SPI_ENABLE(config.spi);

    vTaskDelay(pdMS_TO_TICKS(10));
}

void Mpu6500::WriteRegister(uint8_t reg, uint8_t value)
{
    uint8_t tx_data[2] = {static_cast<uint8_t>(reg & 0x7F), value};
    // 写寄存器代码
    CsLow();
    HAL_SPI_Transmit(config.spi, tx_data, 2, 10);
    CsHigh();
}

uint8_t Mpu6500::ReadRegister(uint8_t reg)
{
    uint8_t tx_data[2] = {static_cast<uint8_t>(reg | 0x80), 0x00};
    uint8_t rx_data[2] = {0x00, 0x00};

    GPIO_PinState cs_before = HAL_GPIO_ReadPin(config.cs_port, config.cs_pin);
    CsLow();
    GPIO_PinState cs_after = HAL_GPIO_ReadPin(config.cs_port, config.cs_pin);

    if (cs_before == GPIO_PIN_RESET && cs_after == GPIO_PIN_SET)
    {
        __BKPT(0);  // 如果 CS 拉低失败，触发断点
    }

    HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(config.spi, tx_data, rx_data, 2, 100);
    CsHigh();
    if (status != HAL_OK)
        return 0;  // 返回一个默认值，表示读取失败

    return rx_data[1];  // 第二个字节才是 MPU6500 返回的寄存器值
}

HAL_StatusTypeDef Mpu6500::ReadDMAData()
{
    CsLow();
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive_DMA(config.spi, dma_tx_data, dma_rx_data, 15);
    if (status != HAL_OK)
    {
        CsHigh();
    }
    return status;
}

void Mpu6500::ParseDMAData()
{
    // 修正符号转换 (先转 int16_t 再转 float) 与寄存器顺序 (Accel -> Temp -> Gyro)
    feedback.accel_x = static_cast<float>(static_cast<int16_t>((dma_rx_data[1] << 8) | dma_rx_data[2])) * accelScale;
    feedback.accel_y = static_cast<float>(static_cast<int16_t>((dma_rx_data[3] << 8) | dma_rx_data[4])) * accelScale;
    feedback.accel_z = static_cast<float>(static_cast<int16_t>((dma_rx_data[5] << 8) | dma_rx_data[6])) * accelScale;

    int16_t raw_temp = static_cast<int16_t>((dma_rx_data[7] << 8) | dma_rx_data[8]);
    feedback.temp    = (static_cast<float>(raw_temp) / 333.87f) + 21.0f;

    feedback.gyro_x = static_cast<float>(static_cast<int16_t>((dma_rx_data[9] << 8) | dma_rx_data[10])) * gyroScale;
    feedback.gyro_y = static_cast<float>(static_cast<int16_t>((dma_rx_data[11] << 8) | dma_rx_data[12])) * gyroScale;
    feedback.gyro_z = static_cast<float>(static_cast<int16_t>((dma_rx_data[13] << 8) | dma_rx_data[14])) * gyroScale;
}

void Mpu6500::HandleTransferError() { CsHigh(); }

}  // namespace Hardware