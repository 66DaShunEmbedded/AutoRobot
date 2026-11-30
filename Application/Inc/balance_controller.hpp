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
        float pitch_kp    = 7.0f;
        float pitch_kd    = 0.18f;
        float gyro_alpha  = 0.4f;
        float speed_alpha = 0.989f;
        float speed_kp    = 0.016f;
        float speed_ki    = 0.03f;
        float speed_kd    = 0.0f;
        float yaw_kp      = 0.6f;
        float yaw_ki      = 0.0f;
        float yaw_kd      = 0.03f;
        float dt          = 0.001f;
        float zero_pitch  = 0.01f;

        float ff_motor = 0.005f;
    };

    struct Output
    {
        float motor1;
        float motor2;
    };

    explicit BalanceController(const Config &config);
    Output update(const Position &position, float motor1_rpm, float motor2_rpm);
    void reset();
    void setSpeed(float speed);

   private:
    float target_speed = 0.0f;
    Config config_;
    Pid speed_pid_{config_.speed_kp, config_.speed_ki, config_.speed_kd, 0.4f, 0.2f, config_.dt};
    Pid yaw_pid_{config_.yaw_kp, config_.yaw_ki, config_.yaw_kd, 0.1f, 0.2f, config_.dt};
    float gyro_x = 0.0f;
    float gyro_z = 0.0f;
    float speed_ = 0.0f;
};
}  // namespace Control
