#include "cv_ar.hpp"
#include "FreeRTOS.h"
#include "task.h"

namespace Modules
{

CVReceiver::CVReceiver(UART_HandleTypeDef* uart)
    : uart_(uart)
{
}

HAL_StatusTypeDef CVReceiver::start()
{
    if (uart_ == nullptr || uart_->hdmarx == nullptr)
    {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(
        uart_,
        rx_buffer_,
        sizeof(rx_buffer_)
    );

    if (status == HAL_OK)
    {
        __HAL_DMA_DISABLE_IT(uart_->hdmarx, DMA_IT_HT);
    }

    return status;
}

void CVReceiver::onReceive(uint16_t size)
{
    if (size > sizeof(rx_buffer_))
    {
        recovery_pending_ = true;
        return;
    }
    
    for (uint16_t i = 0; i < size; ++i)
    {
        parse(rx_buffer_[i]);
    }

    if (start() != HAL_OK)
    {
        recovery_pending_ = true;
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
    if (position1 < 1 || position1 > 4 ||
        position2 < 1 || position2 > 4)
    {
        return false;
    }

    if (position1 == position2)
    {
        return false;
    }

    data_.position1 = position1;
    data_.position2 = position2;
    has_result_ = true;

    ack_pending_ = true;

    return true;
}

void CVReceiver::update()
{
    if (uart_ == nullptr || uart_->hdmarx == nullptr)
    {
        return;
    }

    bool need_recovery;
    bool need_ack;

    taskENTER_CRITICAL();
    need_recovery = recovery_pending_;
    need_ack = ack_pending_;

    recovery_pending_ = false;
    ack_pending_ = false;
    taskEXIT_CRITICAL();

    if (need_recovery)
    {
        HAL_StatusTypeDef status = HAL_UART_AbortReceive(uart_);

        if (status == HAL_OK)
        {
            status = start();
        }

        if (status != HAL_OK)
        {
            taskENTER_CRITICAL();
            recovery_pending_ = true;
            taskEXIT_CRITICAL();
        }
    }

    if (need_ack)
    {
        uint8_t message[] = "ACK\r\n";

        HAL_StatusTypeDef status = HAL_UART_Transmit(
            uart_,
            message,
            sizeof(message) - 1,
            20
        );

        if (status != HAL_OK)
        {
            taskENTER_CRITICAL();
            ack_pending_ = true;
            taskEXIT_CRITICAL();
        }
    }
}

bool CVReceiver::hasResult() const
{
    taskENTER_CRITICAL();
    bool result = has_result_;
    taskEXIT_CRITICAL();

    return result;
}

CVData CVReceiver::getData() const
{
    taskENTER_CRITICAL();
    CVData result = data_;
    taskEXIT_CRITICAL();

    return result;
}

void CVReceiver::reset()
{
    taskENTER_CRITICAL();
    data_ = {};
    has_result_ = false;
    ack_pending_ = false;
    taskEXIT_CRITICAL();
}

void CVReceiver::onError()
{
    recovery_pending_ = true;
}

} // namespace Modules