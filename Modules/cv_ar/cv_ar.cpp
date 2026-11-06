#include "cv_ar.hpp"

namespace Control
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

bool CVReceiver::onReceive(uint16_t size)
{
    if (size > sizeof(rx_buffer_))
    {
        Error_Handler();
        return false;
    }

    bool received = false;
    for (uint16_t i = 0; i < size; ++i)
    {
        frame_[frame_size_++] = rx_buffer_[i];
        if (frame_size_ == sizeof(frame_))
        {
            if (frame_[0] == 0x40 && frame_[3] == 0x44)
            {
                if (!received)
                {
                    data_.position1 = frame_[1];
                    data_.position2 = frame_[2];
                    received        = true;
                }
                frame_size_ = 0;
            }
            else
            {
                frame_[0]   = frame_[1];
                frame_[1]   = frame_[2];
                frame_[2]   = frame_[3];
                frame_size_ = 3;
            }
        }
    }
    return received;
}

void CVReceiver::onError() { frame_size_ = 0; }

CVData CVReceiver::getData() const { return data_; }

}  // namespace Control