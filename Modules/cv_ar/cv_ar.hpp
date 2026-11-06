#pragma once

#include "usart.h"

namespace Control
{

struct CVData
{
    uint8_t position1;
    uint8_t position2;
};

class CVReceiver
{
   public:
    explicit CVReceiver(UART_HandleTypeDef *uart);

    HAL_StatusTypeDef start();

    bool onReceive(uint16_t size);
    void onError();

    CVData getData() const;

   private:
    UART_HandleTypeDef *uart_;
    uint8_t rx_buffer_[16]{};
    uint8_t frame_[4]{};
    uint8_t frame_size_{};

    CVData data_{};
};

}  // namespace Control