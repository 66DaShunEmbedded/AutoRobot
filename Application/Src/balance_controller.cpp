#include "balance_controller.hpp"

#include <math.h>

namespace Control
{
BalanceController::BalanceController(const Config &config) : config_(config) {}

BalanceController::Output BalanceController::update(const Position &position, float motor1_rpm, float motor2_rpm)
{
    float kp = 0.0f;
    float kd = 0.0f;
    if (fabsf(position.yaw) < 0.1f)
        kp = -1.0f;
    else
    {
        kp = config_.yaw_kp;
        kd = config_.yaw_kd;
    }

    yaw_pid_.setTarget(0.0f);

    gyro_x = config_.gyro_alpha * gyro_x + (1.0f - config_.gyro_alpha) * position.gyro_x;
    gyro_z = position.gyro_z;

    float wheel  = (motor1_rpm - motor2_rpm) * M_PI / 60.0f;
    float ground = wheel + position.gyro_x;
    speed_       = config_.speed_alpha * speed_ + (1.0f - config_.speed_alpha) * ground;

    static float smooth_speed = 0.0f;
    float err                 = target_speed - smooth_speed;
    smooth_speed += clamp(err, 0.002f);
    speed_pid_.setTarget(smooth_speed);

    float target_angle;
    if (fabsf(position.pitch) < 0.4f && fabsf(position.gyro_x) < 1.5f)
    {
        target_angle = -speed_pid_.update(speed_);
    }
    else
    {
        target_angle = 0.0f;
    }
    float yaw_output = kp * (0.0f - position.yaw) + kd * (0.0f - gyro_z);

    target_angle += config_.zero_pitch;

    float gyro_output = -config_.pitch_kd * gyro_x + config_.pitch_kp * (target_angle - position.pitch);
    float m1          = -gyro_output - yaw_output;
    float m2          = gyro_output - yaw_output;
    return {clamp(m1, 1.0f), clamp(m2, 1.0f)};
}

void BalanceController::reset()
{
    speed_pid_.reset();
    yaw_pid_.reset();
    speed_       = 0.0f;
    gyro_x       = 0.0f;
    gyro_z       = 0.0f;
    target_speed = 0.0f;
}

void BalanceController::setSpeed(float speed) { target_speed = speed; }
}  // namespace Control
