#include "tla2528.hpp"
namespace Hardware
{

uint8_t TLA2528::adc_dma_buf[16]   = {0};
uint16_t TLA2528::channel_data_[8] = {0};
uint16_t TLA2528::channelsa[8]     = {0};

TLA2528 *TLA2528::instance_ = nullptr;

#define TLA2528_I2C_ADDR    (0x10 << 1)
#define OPCODE_SINGLE_WRITE 0x08

HAL_StatusTypeDef TLA2528::writeReg(uint8_t reg, uint8_t val)
{
    uint8_t buf[3] = {OPCODE_SINGLE_WRITE, reg, val};
    return HAL_I2C_Master_Transmit(hi2c_, TLA2528_I2C_ADDR, buf, 3, 100);
}

HAL_StatusTypeDef TLA2528::init()
{
    writeReg(0x10, 0x00);

    writeReg(0x05, 0x00);

    writeReg(0x02, 0x10);

    writeReg(0x03, 0x00);

    writeReg(0x12, 0xFF);

    writeReg(0x10, 0x11);

    const HAL_StatusTypeDef status =
        HAL_I2C_RegisterCallback(hi2c_, HAL_I2C_MASTER_RX_COMPLETE_CB_ID, handleReceiveComplete);
    if (status == HAL_OK)
        instance_ = this;
    return status;
}

HAL_StatusTypeDef TLA2528::startDMA()
{
    return HAL_I2C_Master_Receive_DMA(hi2c_, TLA2528_I2C_ADDR, adc_dma_buf, sizeof(adc_dma_buf));
}

bool TLA2528::isReady() const { return HAL_I2C_GetState(hi2c_) == HAL_I2C_STATE_READY; }
bool TLA2528::hasError() const { return HAL_I2C_GetError(hi2c_) != HAL_I2C_ERROR_NONE; }

void TLA2528::handleReceiveComplete(I2C_HandleTypeDef *hi2c)
{
    if (instance_ == nullptr || instance_->hi2c_ != hi2c)
        return;
    for (int i = 0; i < 8; i++)
    {
        channel_data_[i] = (adc_dma_buf[2 * i] << 4) | (adc_dma_buf[2 * i + 1] >> 4);
        channelsa[i]     = adc_dma_buf[2 * i + 1] & 0x0F;
    }
}
}  // namespace Hardware