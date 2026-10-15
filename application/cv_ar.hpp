#pragma once

#include <stdint.h>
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
    explicit CVReceiver(UART_HandleTypeDef* uart);

    HAL_StatusTypeDef start();
    void update();

    void onReceive(uint16_t size);
    void onError();

    bool hasResult() const;
    CVData getData() const;
    void reset();

private:
    bool parse(uint8_t byte);

    UART_HandleTypeDef* uart_;
    uint8_t rx_buffer_[16]{};

    CVData data_{};
    bool has_result_{false};
    volatile bool recovery_pending_{false};
    volatile bool ack_pending_{false};
};

} // namespace Modules