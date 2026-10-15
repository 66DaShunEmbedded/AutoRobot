#include "cv_ar.hpp"

namespace Modules
{

CVReceiver::CVReceiver(UART_HandleTypeDef* uart)
    : uart_(uart)
{
}

bool CVReceiver::parse(uint8_t byte)
{
    // 最高两位按协议应为 0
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

    // 两个位置不能相同
    if (position1 == position2)
    {
        return false;
    }

    data_.position1 = position1;
    data_.position2 = position2;
    has_result_ = true;

    return true;
}

bool CVReceiver::hasResult() const
{
    return has_result_;
}

CVData CVReceiver::getData() const
{
    return data_;
}

void CVReceiver::reset()
{
    data_ = {};
    has_result_ = false;
}

} // namespace Modules