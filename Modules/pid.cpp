#include "pid.hpp"

namespace Modules
{

Pid::Pid(const Config &init_config)
{
    config = init_config;
}

float Pid::Update(float target, float measurement)
{
    if (config.dt <= 0.0f)
    {
        return 0.0f;
    }

    state.target = target;
    state.measurement = measurement;

    state.last_error = state.error;
    state.error = target-measurement;

    state.p_output = config.kp*state.error;
    state.d_output = config.kd*(state.error-state.last_error)/config.dt;
    state.integral += state.error*config.dt;
    state.integral = Clamp(state.integral,config.integral_limit);//夹积分
    state.i_output = config.ki*state.integral;

    state.output = state.p_output+state.d_output+state.i_output;
    state.output = Clamp(state.output,config.output_limit);//夹输出
    return state.output;
}

void Pid::Reset()
{
    state = State{};
}

float Pid::Clamp(float value, float limit)
{
    if (value >= limit)
        return limit;
    else if (value <= -limit)
        return -limit;
    else return value;
}

}//namespace Modules