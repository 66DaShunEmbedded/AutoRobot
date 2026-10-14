#include "mg370.hpp"

namespace Modules
{
    mg370::mg370(MotorDriver &driver, 
        Encoder &encoder, const Config &init_config, 
        const Pid::Config &pid_config):
        config(init_config),
        pid(pid_config),driver_(driver),encoder_(encoder) {}
    
    void mg370::SetTargetRpm(float rpm)
    {
        state.target_rpm = rpm;
        state.enabled = true;
    }

    void mg370::Stop()
    {
        pid.Reset();
        state.enabled = false;
        state.target_rpm = 0.0f;
        state.duty = 0.0f;
        driver_.SetDuty(0.0f);
    }

    void mg370::Update()
    {
        if (config.counts_per_rev <= 0.0f || pid.config.dt <= 0.0f)
        {
        return;
        }
        int32_t a = encoder_.ReadDelta();
        state.total_counts += a;
        state.rpm = a/config.counts_per_rev/pid.config.dt*60.0f; //每分多少圈
        if (!state.enabled)
        {
        return;
        }
        state.duty = pid.Update(state.target_rpm,state.rpm);
        driver_.SetDuty(state.duty);
    }

}//namespace Modules