#pragma once

#include "attitude.hpp"
#include "pid/pid.hpp"

namespace Control
{
class BalanceController
{
   public:
    struct Config
    {
        float pitch_kp    = 6.5f;
        float gyro_kd     = 0.127f;
        float gyro_alpha  = 0.4f;
        float speed_alpha = 0.99f;
        float speed_kp    = 0.014f;
        float speed_ki    = 0.0f;
        float speed_kd    = 0.0f;
        float yaw_kp      = 0.7f;
        float yaw_ki      = 0.0f;
        float yaw_kd      = 0.0f;
        float dt          = 0.001f;
    };

    struct Output
    {
        float motor1;
        float motor2;
    };

    explicit BalanceController(const Config &config);
    Output update(const Position &position, float motor1_rpm, float motor2_rpm);
    void reset();

   private:
    float target_speed = 0.0f;
    Config config_;
    Pid speed_pid_;
    Pid yaw_pid_;
    float gyro_  = 0.0f;
    float speed_ = 0.0f;
};
}  // namespace Control
