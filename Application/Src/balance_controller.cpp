#include "balance_controller.hpp"

#include <math.h>

namespace Control
{
BalanceController::BalanceController(const Config &config)
    : config_(config),
      speed_pid_(config.speed_kp, config.speed_ki, config.speed_kd, 0.4f, 5.0f, config.dt),
      yaw_pid_(config.yaw_kp, config.yaw_ki, config.yaw_kd, 1.0f, 1.0f, config.dt)
{
}

BalanceController::Output BalanceController::update(const Position &position, float motor1_rpm, float motor2_rpm)
{
    yaw_pid_.setTarget(0.0f);

    gyro_ = config_.gyro_alpha * gyro_ + (1.0f - config_.gyro_alpha) * position.gyro_x;

    float ground = (motor1_rpm - motor2_rpm) * M_PI / 60.0f + position.gyro_x;
    speed_       = config_.speed_alpha * speed_ + (1.0f - config_.speed_alpha) * ground;

    static float smooth_speed = 0.0f;
    float err                 = target_speed - smooth_speed;
    smooth_speed += fmaxf(-0.002f, fminf(err, 0.002f));
    speed_pid_.setTarget(smooth_speed);
    float target_angle;
    if (fabsf(position.pitch) < 0.4f && fabsf(position.gyro_x) < 2.0f)
        target_angle = -speed_pid_.update(speed_);
    else
        target_angle = 0.0f;

    float gyro_output = -config_.gyro_kd * gyro_ + config_.pitch_kp * (target_angle - position.pitch);

    if (gyro_output > 1.0f)
        gyro_output = 1.0f;
    if (gyro_output < -1.0f)
        gyro_output = -1.0f;

    const float yaw_output = yaw_pid_.update(position.yaw);
    return {-gyro_output + yaw_output, gyro_output + yaw_output};
}

void BalanceController::reset()
{
    speed_pid_.Reset();
    yaw_pid_.Reset();
    speed_ = 0.0f;
    // Preserve the gyro filter across pauses, as in the original control loop.
}
}  // namespace Control
