#include "balance_controller.hpp"

#include <math.h>

namespace Control
{
BalanceController::BalanceController(const Config &config) : config_(config) {}

BalanceController::Output BalanceController::update(const Position &position, float motor1_rpm, float motor2_rpm)
{
    float kp = 0.0f;
    float kd = 0.0f;
    if (fabsf(position.yaw) < 1.0f)
        kp = -1.0f;
    else
    {
        kp = config_.yaw_kp;
        kd = config_.yaw_kd;
    }

    yaw_pid_.setTarget(0.0f);

    gyro_x = config_.gyro_alpha * gyro_x + (1.0f - config_.gyro_alpha) * position.gyro_x;
    gyro_z = config_.gyro_alpha * gyro_z + (1.0f - config_.gyro_alpha) * position.gyro_z;

    float ground = (motor1_rpm - motor2_rpm) * M_PI / 60.0f + position.gyro_x;
    speed_       = config_.speed_alpha * speed_ + (1.0f - config_.speed_alpha) * ground;

    static float smooth_speed = 0.0f;
    float err                 = target_speed - smooth_speed;
    smooth_speed += clamp(err, 0.005f);
    speed_pid_.setTarget(smooth_speed);
    float target_angle;
    float yaw_output;
    if (fabsf(position.pitch) < 0.1f && fabsf(position.gyro_x) < 2.0f)
    {
        target_angle = -speed_pid_.update(speed_);
        yaw_output   = kp * (0.0f - position.yaw) + kd * (0.0f - gyro_z);
    }
    else
    {
        target_angle = 0.0f;
        yaw_output   = 0.0f;
    }

    target_angle += config_.zero_pitch;

    float gyro_output = -config_.pitch_kd * gyro_x + config_.pitch_kp * (target_angle - position.pitch);
    return {clamp(-gyro_output - yaw_output, 1.0f), clamp(gyro_output - yaw_output, 1.0f)};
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
