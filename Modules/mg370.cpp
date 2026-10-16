#include "mg370.hpp"

namespace Modules
{
namespace
{
constexpr uint32_t kFeedbackTimeoutMs = 500U;
}

mg370::mg370(MotorDriver &driver, Encoder &encoder, const Config &init_config, const Pid::Config &pid_config)
    : config(init_config), pid(pid_config), driver_(driver), encoder_(encoder)
{
}

void mg370::SetTargetRpm(float rpm)
{
    state.target_rpm    = rpm;
    state.enabled       = true;
    state.isConnected   = true;
    last_feedback_tick_ = HAL_GetTick();
}

void mg370::Stop()
{
    pid.Reset();
    state.enabled    = false;
    state.target_rpm = 0.0f;
    state.duty       = 0.0f;
    driver_.SetDuty(0.0f);
}

void mg370::Update()
{
    if (config.counts_per_rev <= 0.0f || pid.config.dt <= 0.0f)
    {
        return;
    }
    int32_t delta = encoder_.ReadDelta();
    if (delta != 0)
    {
        last_feedback_tick_ = HAL_GetTick();
    }

    state.rpm = delta / config.counts_per_rev / pid.config.dt * 60.0f;  // 每分多少圈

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

    state.duty = pid.Update(state.target_rpm, state.rpm);
    driver_.SetDuty(state.duty);
}

}  // namespace Modules