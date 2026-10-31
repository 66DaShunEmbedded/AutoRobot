#include "action.hpp"

#include "drv8874/drv8874.hpp"
#include "mg370/mg370.hpp"
#include "servo/Mg90s.hpp"
#include "timencoder/timencoder.hpp"

namespace Control
{
extern "C"
{
    extern TIM_HandleTypeDef htim1;
    extern TIM_HandleTypeDef htim2;
    extern TIM_HandleTypeDef htim3;
    extern TIM_HandleTypeDef htim4;  // 舵机 PWM
}

Hardware::Drv8874 motor1_driver(Hardware::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_1,  // pwm_channel
    GPIOC,          // ph_port
    GPIO_PIN_14,    // ph_pin
    false,          // invert
});

Hardware::TimEncoder motor1_encoder(Hardware::TimEncoder::Config{
    &htim2,  // tim
    false,   // invert
});

Hardware::Mg370 motor1(motor1_driver, motor1_encoder);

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