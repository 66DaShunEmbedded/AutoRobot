#include "timencoder.hpp"

namespace Modules
{
    TimEncoder::TimEncoder(const Config& init_config)
    {
        config = init_config;
    }

    void TimEncoder::Init()
    {
        HAL_TIM_Encoder_Start(config.tim,TIM_CHANNEL_ALL);
        last_count_ = static_cast<uint16_t>( __HAL_TIM_GET_COUNTER(config.tim));  
    }

    int32_t TimEncoder::ReadDelta ()
    {
        const uint16_t count =static_cast<uint16_t>(__HAL_TIM_GET_COUNTER(config.tim));
        const int16_t delta = static_cast<int16_t>(static_cast<uint16_t>(count - last_count_));
        last_count_ = count;

        return config.invert ? -delta : delta;
        /*
        if (!config.invert)
        {
            uint16_t count = __HAL_TIM_GET_COUNTER(config.tim);
            uint16_t delta = count-last_count_;
            last_count_ = count;
            return delta;
        }
        else
        {
            uint16_t count = __HAL_TIM_GET_COUNTER(config.tim);
            uint16_t delta = last_count_-count;
            last_count_ = count;
            return delta;
        }*/
    }//
}//namespace Modules