#pragma once

#include <stdint.h>

struct Position
{
    float pitch  = 0.0f;
    float yaw    = 0.0f;
    float gyro_x = 0.0f;
    float gyro_y = 0.0f;
    float gyro_z = 0.0f;
};

namespace Control
{
class AttitudeEstimator
{
   public:
    void update(float accel_y, float accel_z, float gyro_x, float gyro_y, float gyro_z);
    const Position &position() const { return position_; }

   private:
    Position position_{};
    uint32_t calibration_count_ = 0;
    float gyro_bias_x_          = 0.0f;
    float gyro_bias_y_          = 0.0f;
    float gyro_bias_z_          = 0.00651f;
    bool angle_initialized_     = false;
};
}  // namespace Control
