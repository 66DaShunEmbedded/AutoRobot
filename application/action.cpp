#include "action.hpp"

#include "drv8874.hpp"
#include "mg370.hpp"
#include "mg90s.hpp"
#include "timencoder.hpp"


namespace Modules
{
extern "C"
{
    extern TIM_HandleTypeDef htim1;
    extern TIM_HandleTypeDef htim2;
    extern TIM_HandleTypeDef htim3;
    extern TIM_HandleTypeDef htim4;  // 舵机 PWM
}

Modules::Drv8874 motor1_driver(Modules::Drv8874::Config{
    &htim1,         // pwm_tim
    TIM_CHANNEL_1,  // pwm_channel
    GPIOC,          // ph_port
    GPIO_PIN_14,    // ph_pin
    false,          // invert
});

Modules::TimEncoder motor1_encoder(Modules::TimEncoder::Config{
    &htim2,  // tim
    false,   // invert
});

Modules::mg370 motor1(motor1_driver, motor1_encoder);

Modules::mg90s down(Modules::mg90s::Config{
    &htim4,
    TIM_CHANNEL_3,
});

Modules::mg90s up(Modules::mg90s::Config{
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

}  // namespace Modules