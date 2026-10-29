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

    for (uint16_t i = 0; i < size - 3; ++i)
        if (rx_buffer_[i] == 0x40 && rx_buffer_[i + 3] == 0x44)
        {
            data_.position1 = rx_buffer_[i + 1];
            data_.position2 = rx_buffer_[i + 2];
            break;
        }

    if (start() == HAL_OK)
    {
        const uint8_t message[] = "ACK\r\n";
        HAL_UART_Transmit_DMA(uart_, message, sizeof(message) - 1);
    }
}
CVData CVReceiver::getData() const { return data_; }

}  // namespace Modules