#include "action.hpp"

#include "servo/Mg90s.hpp"

namespace Control
{
extern "C"
{
    extern TIM_HandleTypeDef htim4;  // 舵机 PWM
}

Hardware::Mg90s down(Hardware::Mg90s::Config{
    &htim4,
    TIM_CHANNEL_3,
});

Hardware::Mg90s up(Hardware::Mg90s::Config{
    &htim4,
    TIM_CHANNEL_4,
});

void init() { down.Init(); }

void releaseBallDown() { down.SetAngle(0.0); }
void releaseBallUp() { up.SetAngle(180.0); }
void resetRelease()
{
    down.SetAngle(90.0);
    up.SetAngle(90.0);
}

}  // namespace Control