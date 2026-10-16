/*
 * DRV8874 驱动（PH/EN 模式）
 * EN：接定时器 PWM，控制转速
 * PH：接普通 GPIO，控制方向
 * 实现 MotorDriver 接口，具体用哪个定时器和引脚由外部通过 Config 传入
 */
/*
注意正转在电机和编码器两边是独立的约定！！！
*/

#pragma once

#include <stm32f1xx_hal.h>

#include "main.h"
#include "motor_driver.hpp"

namespace Modules
{
class Drv8874 : public MotorDriver
{
   public:
    struct Config
    {
        TIM_HandleTypeDef *pwm_tim;  // 哪个定时器
        uint32_t pwm_channel;        // 哪个channel
        GPIO_TypeDef *ph_port;
        uint16_t ph_pin;

        bool invert;  // 左右电机镜像

    } config;

    explicit Drv8874(const Config &init_config);
    void Init();
    void SetDuty(float duty) override;
};

}  // namespace Modules
