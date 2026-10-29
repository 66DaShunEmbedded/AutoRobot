#include "cv_ar.hpp"

#include "FreeRTOS.h"
#include "task.h"

namespace Modules
{

CVReceiver::CVReceiver(UART_HandleTypeDef *uart) : uart_(uart) {}

HAL_StatusTypeDef CVReceiver::start()
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(uart_, rx_buffer_, sizeof(rx_buffer_));

    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(uart_->hdmarx, DMA_IT_HT);
    }

    return status;
}

void CVReceiver::onReceive(uint16_t size)
{
    if (size > sizeof(rx_buffer_))
        return;

    for (uint16_t i = 0; i < size; ++i)
        parse(rx_buffer_[i]);

    if (start() == HAL_OK)
    {
        const uint8_t message[] = "ACK\r\n";
        HAL_UART_Transmit_DMA(uart_, message, sizeof(message) - 1);
    }
}

bool CVReceiver::parse(uint8_t byte)
{
    if ((byte & 0xC0) != 0)
    {
        return false;
    }

    uint8_t position1 = byte & 0x07;
    uint8_t position2 = (byte >> 3) & 0x07;

    // 位置编号只能是 1～4
    if (position1 < 1 || position1 > 4 || position2 < 1 || position2 > 4)
    {
        return false;
    }

    if (position1 == position2)
    {
        return false;
    }

    data_.position1 = position1;
    data_.position2 = position2;

    return true;
}
CVData CVReceiver::getData() const { return data_; }

}  // namespace Modules