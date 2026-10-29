#pragma once

#include "usart.h"

namespace Modules
{

struct CVData
{
    uint8_t position1 : 3;
    uint8_t position2 : 3;
};

class CVReceiver
{
   public:
    explicit CVReceiver(UART_HandleTypeDef *uart);

    HAL_StatusTypeDef start();
    void update();

    void onReceive(uint16_t size);
    void onError();

    CVData getData() const;

   private:
    bool parse(uint8_t byte);

    UART_HandleTypeDef *uart_;
    uint8_t rx_buffer_[16]{};

    CVData data_{};
};

}  // namespace Modules