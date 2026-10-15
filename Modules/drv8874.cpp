#include "drv8874.hpp"

namespace Modules
{
    Drv8874::Drv8874(const Config &init_config)
    {
        config = init_config;
    }

    void Drv8874::Init()
    {
        __HAL_TIM_SET_COMPARE(config.pwm_tim, config.pwm_channel,0U);//在开始输出前将占空比设为0
        HAL_TIM_PWM_Start(config.pwm_tim, config.pwm_channel);//让定时器真的开始输出PWM
    }

    void Drv8874::SetDuty(float duty)
    {
        if (config.invert){duty = -duty;}//镜像


        if (duty>1) duty = 1;
        else if (duty<-1) duty = -1;
        //保险起见再夹一遍
        float duty_abs = (duty>=0)?duty:(-duty);

        if (duty < 0)
            HAL_GPIO_WritePin(config.ph_port,config.ph_pin,GPIO_PIN_SET);
        else
            HAL_GPIO_WritePin(config.ph_port,config.ph_pin,GPIO_PIN_RESET);
        
        int arr = __HAL_TIM_GET_AUTORELOAD(config.pwm_tim);
        int crr = (arr+1)*duty_abs;
        __HAL_TIM_SET_COMPARE(config.pwm_tim, config.pwm_channel,crr);
    }

}// namespace Modules