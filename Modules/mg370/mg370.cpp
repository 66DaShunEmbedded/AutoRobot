#include "mg370.hpp"

#include <cmath>

#include "drv8874/drv8874.hpp"
#include "timencoder/timencoder.hpp"

namespace Hardware
{

Mg370::Mg370(Drv8874 &driver, TimEncoder &encoder) : driver_(driver), encoder_(encoder) {}

void Mg370::SetTargetRpm(float rpm)
{
    state.target_rpm    = rpm;
    state.enabled       = true;
    state.isConnected   = true;
    last_feedback_tick_ = HAL_GetTick();
}

void Mg370::Stop()
{
    pid.Reset();
    state.enabled    = false;
    state.target_rpm = 0.0f;
    state.duty       = 0.0f;
    driver_.SetDuty(0.0f);
}

void Mg370::Update()
{
    if (pid.config.dt <= 0.0f)
    {
        return;
    }

    if (state.target_rpm < 0)
    {
        driver_.config.invert  = true;
        encoder_.config.invert = true;
    }
    else
    {
        driver_.config.invert  = false;
        encoder_.config.invert = false;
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
        Stop();
        state.isConnected = false;
        return;
    }

    state.duty = pid.update(fabsf(state.rpm));
    driver_.SetDuty(state.duty);
}

}  // namespace Hardware