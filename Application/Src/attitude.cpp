#include "attitude.hpp"

#include <math.h>

namespace Control
{
void AttitudeEstimator::update(float accel_y, float accel_z, float gyro_x, float gyro_y, float gyro_z)
{
    constexpr float kDt    = 0.001f;
    constexpr float kAlpha = 0.999f;

    if (calibration_count_ < 200)
    {
        gyro_bias_x_ += gyro_x * 0.005f;
        gyro_bias_y_ += gyro_y * 0.005f;
        gyro_bias_z_ += gyro_z * 0.005f;
        ++calibration_count_;
        return;
    }

    float gx = gyro_x - gyro_bias_x_;
    float gy = gyro_y - gyro_bias_y_;
    float gz = gyro_z - gyro_bias_z_;

    position_.gyro_x = gx;
    if (fabsf(position_.gyro_x) < 0.002f)
        position_.gyro_x = 0.0f;
    position_.gyro_y = gy;
    if (fabsf(position_.gyro_y) < 0.002f)
        position_.gyro_y = 0.0f;
    position_.gyro_z = gz;
    if (fabsf(position_.gyro_z) < 0.002f)
        position_.gyro_z = 0.0f;

    const float accel_pitch = atan2f(accel_y, accel_z);
    if (!angle_initialized_)
    {
        position_.pitch    = accel_pitch;
        position_.yaw      = 0.0f;
        angle_initialized_ = true;
        return;
    }

    position_.pitch = kAlpha * (position_.pitch + gx * kDt) + (1.0f - kAlpha) * accel_pitch;
    position_.yaw += gz * kDt;
}
}  // namespace Control