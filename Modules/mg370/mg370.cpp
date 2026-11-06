#include "mg370.hpp"

#include <math.h>

#include "drv8874/drv8874.hpp"
#include "timencoder/timencoder.hpp"

namespace Hardware
{

Mg370::Mg370(Drv8874 &driver, TimEncoder &encoder) : driver_(driver), encoder_(encoder) {}

void Mg370::init()
{
    driver_.Init();
    encoder_.Init();
}

void Mg370::setTargetRpm(float rpm)
{
    state.target_rpm    = rpm;
    state.enabled       = true;
    state.isConnected   = true;
    last_feedback_tick_ = HAL_GetTick();
}

void Mg370::stop()
{
    pid.Reset();
    state.enabled    = false;
    state.target_rpm = 0.0f;
    state.duty       = 0.0f;
    driver_.SetDuty(0.0f);
}

void Mg370::update()
{
    if (pid.config.dt <= 0.0f)
    {
        return;
    }

    pid.setTarget(fabsf(state.target_rpm));

    const int16_t delta = encoder_.ReadDelta();
    if (delta != 0)
        last_feedback_tick_ = HAL_GetTick();

    state.rpm = static_cast<float>(delta) / kCountsPerRev / pid.config.dt * 60.0f;  // 每分多少圈

    state.total_counts += delta;

    if (!state.enabled)
    {
        return;
    }
    if (state.target_rpm != 0.0f && HAL_GetTick() - last_feedback_tick_ >= kFeedbackTimeoutMs)
    {
        stop();
        state.isConnected = false;
        return;
    }

    state.duty = pid.update(fabsf(state.rpm));
    if (state.target_rpm < 0)
    {
        state.duty = -state.duty;
    }
    driver_.SetDuty(state.duty);
}

void Mg370::setDuty(float duty)
{
    state.duty = duty;
    driver_.SetDuty(duty);
}

}  // namespace Hardware