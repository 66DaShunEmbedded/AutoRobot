#include "attitude_estimator.hpp"

#include <cmath>

namespace attitude
{
namespace
{
bool IsFinite(const Vector3 &v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

float Norm(const Vector3 &v)
{
    return std::sqrt(v.x * v.x + v.y * v.y + v.z * v.z);
}

bool IsValid(const EstimatorConfig &c)
{
    return std::isfinite(c.gravity_correction_gain) && c.gravity_correction_gain >= 0.0F &&
           std::isfinite(c.min_acceleration_mps2) && c.min_acceleration_mps2 > 0.0F &&
           std::isfinite(c.max_acceleration_mps2) && c.max_acceleration_mps2 >= c.min_acceleration_mps2 &&
           std::isfinite(c.max_dt_s) && c.max_dt_s > 0.0F &&
           std::isfinite(c.initialization_max_rate_rad_s) && c.initialization_max_rate_rad_s >= 0.0F;
}
}  // namespace

AttitudeEstimator::AttitudeEstimator(const EstimatorConfig &config) : config_(config) {}

void AttitudeEstimator::Reset()
{
    estimate_ = {};
    q_[0] = 1.0F;
    q_[1] = q_[2] = q_[3] = 0.0F;
    initialized_ = false;
}

bool AttitudeEstimator::SetGyroBias(const Vector3 &bias_rad_s)
{
    if (!IsFinite(bias_rad_s) || !std::isfinite(Norm(bias_rad_s)))
    {
        Invalidate();
        return false;
    }
    gyro_bias_ = bias_rad_s;
    Reset();
    return true;
}

void AttitudeEstimator::Invalidate() { Reset(); }

bool AttitudeEstimator::Update(const ImuSample &sample, float dt_s)
{
    if (!IsValid(config_) || !IsFinite(sample.acceleration_mps2) || !IsFinite(sample.angular_velocity_rad_s) ||
        !std::isfinite(dt_s) || dt_s <= 0.0F || dt_s > config_.max_dt_s)
    {
        Invalidate();
        return false;
    }

    const Vector3 body_rate{sample.angular_velocity_rad_s.x - gyro_bias_.x,
                           sample.angular_velocity_rad_s.y - gyro_bias_.y,
                           sample.angular_velocity_rad_s.z - gyro_bias_.z};
    const float acceleration_norm = Norm(sample.acceleration_mps2);
    const float rate_norm = Norm(body_rate);
    if (!std::isfinite(acceleration_norm) || !std::isfinite(rate_norm))
    {
        Invalidate();
        return false;
    }
    const bool use_acceleration = acceleration_norm >= config_.min_acceleration_mps2 &&
                                  acceleration_norm <= config_.max_acceleration_mps2;

    if (!initialized_)
    {
        if (!use_acceleration || rate_norm > config_.initialization_max_rate_rad_s)
        {
            return false;
        }
        // ZYX Euler convention: R = Rz(yaw) * Ry(pitch) * Rx(roll).
        // At rest the accelerometer's specific force points UP, not down.
        const Vector3 &a = sample.acceleration_mps2;
        const float roll = std::atan2(a.y, a.z);
        const float pitch = std::atan2(-a.x, std::sqrt(a.y * a.y + a.z * a.z));
        const float cr = std::cos(0.5F * roll);
        const float sr = std::sin(0.5F * roll);
        const float cp = std::cos(0.5F * pitch);
        const float sp = std::sin(0.5F * pitch);
        q_[0] = cr * cp;
        q_[1] = sr * cp;
        q_[2] = cr * sp;
        q_[3] = -sr * sp;
        initialized_ = true;
        return Publish(body_rate, true);
    }

    Vector3 corrected_rate = body_rate;
    if (use_acceleration)
    {
        // Mahony-style proportional feedback: measured up x predicted up.
        // References and implementation differences: docs/attitude-development.md.
        const Vector3 measured{sample.acceleration_mps2.x / acceleration_norm,
                               sample.acceleration_mps2.y / acceleration_norm,
                               sample.acceleration_mps2.z / acceleration_norm};
        const Vector3 predicted{2.0F * (q_[1] * q_[3] - q_[0] * q_[2]),
                                2.0F * (q_[2] * q_[3] + q_[0] * q_[1]),
                                1.0F - 2.0F * (q_[1] * q_[1] + q_[2] * q_[2])};
        corrected_rate.x += config_.gravity_correction_gain * (measured.y * predicted.z - measured.z * predicted.y);
        corrected_rate.y += config_.gravity_correction_gain * (measured.z * predicted.x - measured.x * predicted.z);
        corrected_rate.z += config_.gravity_correction_gain * (measured.x * predicted.y - measured.y * predicted.x);
    }

    const float speed = Norm(corrected_rate);
    const float half_angle = 0.5F * speed * dt_s;
    if (!std::isfinite(speed) || !std::isfinite(half_angle))
    {
        Invalidate();
        return false;
    }
    // Exact quaternion increment for a constant corrected body rate over dt.
    const float scale = speed > 1.0e-6F ? std::sin(half_angle) / speed : 0.5F * dt_s;
    const float dw = std::cos(half_angle);
    const float dx = corrected_rate.x * scale;
    const float dy = corrected_rate.y * scale;
    const float dz = corrected_rate.z * scale;
    const float w = q_[0], x = q_[1], y = q_[2], z = q_[3];
    q_[0] = w * dw - x * dx - y * dy - z * dz;
    q_[1] = w * dx + x * dw + y * dz - z * dy;
    q_[2] = w * dy - x * dz + y * dw + z * dx;
    q_[3] = w * dz + x * dy - y * dx + z * dw;
    return Publish(body_rate, use_acceleration);
}

bool AttitudeEstimator::Publish(const Vector3 &body_rate, bool accelerometer_used)
{
    const float norm = std::sqrt(q_[0] * q_[0] + q_[1] * q_[1] + q_[2] * q_[2] + q_[3] * q_[3]);
    if (!std::isfinite(norm) || norm < 1.0e-6F)
    {
        Invalidate();
        return false;
    }
    for (float &component : q_)
    {
        component /= norm;
    }
    const float w = q_[0], x = q_[1], y = q_[2], z = q_[3];
    float sin_pitch = 2.0F * (w * y - z * x);
    sin_pitch = sin_pitch > 1.0F ? 1.0F : (sin_pitch < -1.0F ? -1.0F : sin_pitch);
    estimate_.roll_rad = std::atan2(2.0F * (w * x + y * z), 1.0F - 2.0F * (x * x + y * y));
    estimate_.pitch_rad = std::asin(sin_pitch);
    estimate_.yaw_rad = std::atan2(2.0F * (w * z + x * y), 1.0F - 2.0F * (y * y + z * z));
    estimate_.angular_velocity_rad_s = body_rate;
    estimate_.accelerometer_used = accelerometer_used;
    estimate_.valid = true;
    return true;
}

AttitudeEstimate AttitudeEstimator::GetEstimate() const { return estimate_; }

}  // namespace attitude
