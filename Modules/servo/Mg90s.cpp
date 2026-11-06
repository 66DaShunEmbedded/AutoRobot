#include "Mg90s.hpp"

namespace Hardware
{
Mg90s::Mg90s(const Config &init_config) { config = init_config; }

void Mg90s::Init()
{
    __HAL_TIM_SET_COMPARE(config.tim, config.channel, 0U);
    HAL_TIM_PWM_Start(config.tim, config.channel);
    SetAngle(0);
}

void Mg90s::SetAngle(float angle_deg)
{
    if (angle_deg > config.max_angle_deg)
        angle_deg = config.max_angle_deg;
    else if (angle_deg < config.min_angle_deg)
        angle_deg = config.min_angle_deg;
    state.angle_deg = angle_deg;
    float pulse     = 0.0f;
    pulse = config.min_pulse_us + ((angle_deg - config.min_angle_deg) / (config.max_angle_deg - config.min_angle_deg)) *
                                      (config.max_pulse_us - config.min_pulse_us);
    SetPulseUs(pulse);
}

void Mg90s::deltaAngle(float delta_deg) { SetAngle(state.angle_deg + delta_deg); }

void Mg90s::SetPulseUs(float pulse_us)
{
    if (config.period_us <= 0.0f)
        return;

    if (pulse_us < 0.0f)
    {
        pulse_us = 0.0f;
    }
    else if (pulse_us > config.period_us)
    {
        pulse_us = config.period_us;
    }
    state.pulse_us = pulse_us;
    int arr        = __HAL_TIM_GET_AUTORELOAD(config.tim);
    int crr        = (arr + 1) * (pulse_us / config.period_us);
    __HAL_TIM_SET_COMPARE(config.tim, config.channel, crr);
}

}  // namespace Hardware