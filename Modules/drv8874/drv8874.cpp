#include "drv8874.hpp"

namespace Hardware
{
Drv8874::Drv8874(const Config &init_config) { config = init_config; }

void Drv8874::Init() const
{
    __HAL_TIM_SET_COMPARE(config.pwm_tim, config.pwm_channel, 0U);
    HAL_TIM_PWM_Start(config.pwm_tim, config.pwm_channel);
}

void Drv8874::SetDuty(float duty)
{
    if (config.invert)
    {
        duty = -duty;
    }

    if (duty > 1)
        duty = 1;
    else if (duty < -1)
        duty = -1;
    const float duty_abs = (duty >= 0) ? duty : (-duty);

    if (duty < 0)
        HAL_GPIO_WritePin(config.ph_port, config.ph_pin, GPIO_PIN_SET);
    else
        HAL_GPIO_WritePin(config.ph_port, config.ph_pin, GPIO_PIN_RESET);

    const int arr = __HAL_TIM_GET_AUTORELOAD(config.pwm_tim);
    const int crr = static_cast<int>(static_cast<float>(arr) * duty_abs);
    __HAL_TIM_SET_COMPARE(config.pwm_tim, config.pwm_channel, crr);
}

}  // namespace Hardware