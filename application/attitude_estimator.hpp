#pragma once

namespace attitude
{

struct Vector3
{
    float x = 0.0F;
    float y = 0.0F;
    float z = 0.0F;
};

// SI units, right-handed body frame: x forward, y left, z up.
// Map BOTH sensor vectors into this frame before calling Update.
// A stationary, level accelerometer must read approximately (0, 0, +9.80665).
struct ImuSample
{
    Vector3 acceleration_mps2;
    Vector3 angular_velocity_rad_s;
};

struct AttitudeEstimate
{
    float roll_rad  = 0.0F;
    float pitch_rad = 0.0F;
    float yaw_rad   = 0.0F;
    // Bias-corrected BODY rates, not derivatives of the Euler angles.
    Vector3 angular_velocity_rad_s;
    bool accelerometer_used = false;  // Whether this sample supplied a gravity reference.
    // Yaw is relative to initialization and drifts. valid does not certify
    // calibration, absolute heading or sample freshness.
    bool valid = false;
};

struct EstimatorConfig
{
    float gravity_correction_gain = 2.0F;  // Proportional gravity feedback, 1/s; no integral adaptation.
    float min_acceleration_mps2 = 0.8F * 9.80665F;
    float max_acceleration_mps2 = 1.2F * 9.80665F;
    float max_dt_s = 0.05F;
    float initialization_max_rate_rad_s = 0.2F;  // Start at rest; magnitude check is only a heuristic.
};

// Pure calculation module: no HAL, RTOS, pin assignments or motor commands.
// One owner calls this instance; cross-task publication needs synchronization.
class AttitudeEstimator
{
public:
    AttitudeEstimator() = default;
    explicit AttitudeEstimator(const EstimatorConfig &config);

    // Discards orientation (including relative yaw); retains configuration/bias.
    void Reset();

    // Measured stationary bias, in the SAME body frame, rad/s. Does not calibrate
    // automatically. A successful change resets orientation.
    bool SetGyroBias(const Vector3 &bias_rad_s);

    // Call on read failure/timeout, even when no sample is available.
    void Invalidate();

    // dt_s: elapsed seconds between consecutive samples, not a fixed guess.
    // Startup needs near-1g acceleration and low bias-corrected body rates.
    // Nonfinite data or dt outside (0, max_dt_s] resets the estimate to invalid.
    // First good sample initializes tilt with yaw=0; it is not integrated twice.
    bool Update(const ImuSample &sample, float dt_s);

    AttitudeEstimate GetEstimate() const;

private:
    bool Publish(const Vector3 &body_rate, bool accelerometer_used);

    EstimatorConfig config_{};
    Vector3 gyro_bias_{};
    AttitudeEstimate estimate_{};
    // Unit quaternion rotating body into reference coordinates, w/x/y/z.
    float q_[4] = {1.0F, 0.0F, 0.0F, 0.0F};
    bool initialized_ = false;
};

}  // namespace attitude
