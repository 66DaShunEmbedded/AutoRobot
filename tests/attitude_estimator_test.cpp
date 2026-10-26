#include "attitude_estimator.hpp"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include <limits>

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kGravity = 9.80665;
int cases = 0;

void Check(bool ok, const char *message)
{
    if (!ok)
    {
        std::fprintf(stderr, "FAIL: %s\n", message);
        std::exit(1);
    }
}

void Near(double actual, double expected, double tolerance, const char *message)
{
    if (!std::isfinite(actual) || std::fabs(actual - expected) > tolerance)
    {
        std::fprintf(stderr, "FAIL: %s: actual=%.9f expected=%.9f tolerance=%.9f\n",
                     message, actual, expected, tolerance);
        std::exit(1);
    }
}

void Passed(const char *name)
{
    ++cases;
    std::printf("PASS: %s\n", name);
}

using Matrix = double[3][3];

// Independent oracle: rotation matrices, not the estimator's quaternion formulas.
void EulerMatrix(double roll, double pitch, double yaw, Matrix &r)
{
    const double cr = std::cos(roll), sr = std::sin(roll);
    const double cp = std::cos(pitch), sp = std::sin(pitch);
    const double cy = std::cos(yaw), sy = std::sin(yaw);
    const Matrix value = {{cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr},
                          {sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr},
                          {-sp, cp * sr, cp * cr}};
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            r[i][j] = value[i][j];
}

attitude::ImuSample Sample(const Matrix &r, attitude::Vector3 rate = {})
{
    return {{static_cast<float>(kGravity * r[2][0]),
             static_cast<float>(kGravity * r[2][1]),
             static_cast<float>(kGravity * r[2][2])}, rate};
}

attitude::ImuSample Level(attitude::Vector3 rate = {})
{
    return {{0.0F, 0.0F, static_cast<float>(kGravity)}, rate};
}

void CheckOrientation(const attitude::AttitudeEstimate &e, const Matrix &expected, double tolerance)
{
    Check(e.valid, "orientation must be valid");
    Matrix actual;
    EulerMatrix(e.roll_rad, e.pitch_rad, e.yaw_rad, actual);
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j)
            Near(actual[i][j], expected[i][j], tolerance, "rotation matrix mismatch");
}

void StaticOrientations()
{
    for (double roll : {-2.8, -0.5, 0.0, 0.5, 2.8})
    {
        for (double pitch : {-1.4, -0.4, 0.0, 0.4, 1.4})
        {
            Matrix r;
            EulerMatrix(roll, pitch, 0.0, r);
            attitude::AttitudeEstimator estimator;
            Check(!estimator.GetEstimate().valid, "default state invalid");
            for (int i = 0; i < 1000; ++i)
                Check(estimator.Update(Sample(r), 0.002F), "static sample accepted");
            CheckOrientation(estimator.GetEstimate(), r, 1.0e-5);
            Check(estimator.GetEstimate().accelerometer_used, "static gravity used");
        }
    }
    Passed("25 static orientations, signs and long stationary updates");
}

void SingleAxisMotion()
{
    for (int axis = 0; axis < 3; ++axis)
    {
        for (float sign : {-1.0F, 1.0F})
        {
            attitude::EstimatorConfig config;
            config.gravity_correction_gain = 0.0F;  // Isolate integration from gravity correction.
            attitude::AttitudeEstimator estimator(config);
            Check(estimator.Update(Level(), 0.002F), "initialize single-axis motion");
            const float speed = sign * 0.5F;
            attitude::Vector3 rate;
            if (axis == 0) rate.x = speed;
            if (axis == 1) rate.y = speed;
            if (axis == 2) rate.z = speed;
            double time = 0.0;
            for (int i = 0; i < 1000; ++i)
            {
                const float dt = i % 2 == 0 ? 0.001F : 0.003F;
                time += dt;
                const double angle = speed * time;
                Matrix r;
                EulerMatrix(axis == 0 ? angle : 0.0, axis == 1 ? angle : 0.0,
                            axis == 2 ? angle : 0.0, r);
                Check(estimator.Update(Sample(r, rate), dt), "integrate single axis");
                CheckOrientation(estimator.GetEstimate(), r, 3.0e-5);
            }
        }
    }
    Passed("positive/negative rotations on all axes with varying dt");
}

void CoupledMotion()
{
    // Analytic Rodrigues rotation for constant BODY rates from a tilted start.
    const attitude::Vector3 rate{0.3F, -0.2F, 0.4F};
    const double speed = std::sqrt(double(rate.x) * rate.x + double(rate.y) * rate.y + double(rate.z) * rate.z);
    const double v[3] = {rate.x / speed, rate.y / speed, rate.z / speed};
    const Matrix skew = {{0, -v[2], v[1]}, {v[2], 0, -v[0]}, {-v[1], v[0], 0}};
    Matrix initial;
    EulerMatrix(0.4, -0.3, 0.0, initial);
    attitude::AttitudeEstimator estimator;
    Check(estimator.Update(Sample(initial), 0.001F), "initialize coupled motion");
    constexpr float dt = 0.001F;
    for (int n = 1; n <= 10000; ++n)
    {
        const double angle = speed * n * double(dt);
        const double c = std::cos(angle), s = std::sin(angle);
        Matrix r{};
        for (int i = 0; i < 3; ++i)
            for (int j = 0; j < 3; ++j)
                for (int k = 0; k < 3; ++k)
                    r[i][j] += initial[i][k] * ((k == j ? c : 0.0) +
                                               (1.0 - c) * v[k] * v[j] + s * skew[k][j]);
        Check(estimator.Update(Sample(r, rate), dt), "coupled motion accepted");
        CheckOrientation(estimator.GetEstimate(), r, 0.003);
    }
    Passed("coupled 3-axis motion against independent Rodrigues matrix oracle");
}

void YawWrap()
{
    attitude::AttitudeEstimator estimator;
    Check(estimator.Update(Level(), 0.001F), "initialize yaw wrap");
    for (int n = 1; n <= 15000; ++n)
    {
        Check(estimator.Update(Level({0, 0, 1.0F}), 0.001F), "yaw update");
        const auto e = estimator.GetEstimate();
        Check(e.yaw_rad >= -kPi && e.yaw_rad <= kPi, "wrapped yaw range");
        const double angle = n * double(0.001F);
        Near(std::sin(e.yaw_rad), std::sin(angle), 5.0e-5, "yaw across wraps");
        Near(std::cos(e.yaw_rad), std::cos(angle), 5.0e-5, "yaw across wraps");
    }
    Passed("yaw crossing +/-pi over multiple turns");
}

void GravityCorrection()
{
    attitude::AttitudeEstimator fused;
    attitude::EstimatorConfig gyro_config;
    gyro_config.gravity_correction_gain = 0;
    attitude::AttitudeEstimator gyro_only(gyro_config);
    Check(fused.Update(Level(), 0.002F), "initialize gravity correction");
    Check(gyro_only.Update(Level(), 0.002F), "initialize gyro-only reference");
    const auto biased = Level({0.02F, -0.03F, 0.0F});
    for (int i = 0; i < 5000; ++i)
    {
        Check(fused.Update(biased, 0.002F), "gravity feedback update");
        Check(gyro_only.Update(biased, 0.002F), "gyro reference update");
    }
    const auto e = fused.GetEstimate();
    Check(std::fabs(e.roll_rad) < 0.012 && std::fabs(e.pitch_rad) < 0.017, "feedback bounds tilt drift");
    Check(std::fabs(gyro_only.GetEstimate().pitch_rad) > 0.2, "uncompensated integration accumulates drift");
    for (int i = 0; i < 5000; ++i)
        Check(fused.Update(Level(), 0.002F), "settle tilt error");
    Near(fused.GetEstimate().roll_rad, 0, 1.0e-5, "roll convergence");
    Near(fused.GetEstimate().pitch_rad, 0, 1.0e-5, "pitch convergence");
    Passed("gravity correction limits gyro-induced tilt drift and converges");
}

void RejectedAcceleration()
{
    attitude::AttitudeEstimator estimator;
    Check(!estimator.Update({{}, {}}, 0.001F), "zero acceleration cannot initialize");
    Check(!estimator.Update(Level({0, 0, 1}), 0.001F), "rapid motion cannot initialize");
    Check(!estimator.GetEstimate().valid, "startup remains invalid");
    Check(estimator.Update(Level(), 0.001F), "initialize after startup rejection");
    for (int n = 1; n <= 1000; ++n)
    {
        attitude::ImuSample s{{30, 0, 0}, {0, 0, 0.5F}};
        if (n > 500) s.acceleration_mps2 = {};  // Free fall also skips gravity correction.
        Check(estimator.Update(s, 0.001F), "gyro-only fallback remains available");
        const auto e = estimator.GetEstimate();
        Check(!e.accelerometer_used, "dynamic acceleration rejected");
        Near(e.roll_rad, 0, 1.0e-5, "rejected force must not tilt attitude");
        Near(e.yaw_rad, 0.5 * n * double(0.001F), 1.0e-5, "gyro continues during rejected force");
    }
    Passed("startup gating and gyro-only fallback for acceleration/free fall");
}

void BiasAndReset()
{
    attitude::AttitudeEstimator estimator;
    const attitude::Vector3 bias{0.01F, -0.02F, 0.03F};
    Check(estimator.SetGyroBias(bias), "set finite bias");
    for (int n = 0; n < 1000; ++n)
        Check(estimator.Update(Level(bias), 0.001F), "bias-corrected update");
    const auto e = estimator.GetEstimate();
    Near(e.yaw_rad, 0, 1.0e-6, "yaw bias removed");
    Near(e.angular_velocity_rad_s.x, 0, 1.0e-6, "output corrected body rate x");
    Near(e.angular_velocity_rad_s.y, 0, 1.0e-6, "output corrected body rate y");
    Near(e.angular_velocity_rad_s.z, 0, 1.0e-6, "output corrected body rate z");
    estimator.Reset();
    Check(!estimator.GetEstimate().valid, "reset invalidates");
    Check(estimator.Update(Level(bias), 0.001F), "reset retains bias");
    estimator.Invalidate();
    Check(!estimator.GetEstimate().valid, "timeout invalidates");
    Check(estimator.Update(Level(bias), 0.001F), "reinitialize after timeout");
    Near(estimator.GetEstimate().yaw_rad, 0, 1.0e-6, "new heading origin after timeout");
    Check(!estimator.SetGyroBias({std::numeric_limits<float>::quiet_NaN(), 0, 0}), "reject invalid bias");
    Check(!estimator.GetEstimate().valid, "bad bias invalidates");
    Passed("bias correction, output rates, reset and timeout recovery");
}

void BadInputs()
{
    const float nan = std::numeric_limits<float>::quiet_NaN();
    const float inf = std::numeric_limits<float>::infinity();
    const float huge = std::numeric_limits<float>::max();
    attitude::AttitudeEstimator estimator;
    for (float dt : {0.0F, -0.01F, 0.051F, inf, nan})
    {
        Check(estimator.Update(Level(), 0.001F), "initialize dt test");
        Check(!estimator.Update(Level(), dt), "reject invalid dt");
        Check(!estimator.GetEstimate().valid, "bad dt invalidates old state");
    }
    for (int field = 0; field < 6; ++field)
    {
        for (float value : {nan, inf, huge})
        {
            auto s = Level();
            if (field == 0) s.acceleration_mps2.x = value;
            if (field == 1) s.acceleration_mps2.y = value;
            if (field == 2) s.acceleration_mps2.z = value;
            if (field == 3) s.angular_velocity_rad_s.x = value;
            if (field == 4) s.angular_velocity_rad_s.y = value;
            if (field == 5) s.angular_velocity_rad_s.z = value;
            Check(estimator.Update(Level(), 0.001F), "initialize invalid sample test");
            Check(!estimator.Update(s, 0.001F), "reject nonfinite/overflowing sample");
            Check(!estimator.GetEstimate().valid, "invalid sample clears validity");
        }
    }
    Check(estimator.Update(Level(), 0.05F), "accept dt at configured boundary");
    Passed("invalid dt, NaN/Inf and finite overflow on every input axis");
}

void BadConfigAndSingularity()
{
    attitude::EstimatorConfig config;
    config.min_acceleration_mps2 = -1;
    Check(!attitude::AttitudeEstimator(config).Update(Level(), 0.001F), "reject bad config");
    config = {};
    config.max_dt_s = std::numeric_limits<float>::quiet_NaN();
    Check(!attitude::AttitudeEstimator(config).Update(Level(), 0.001F), "reject nonfinite config");
    for (double pitch : {-kPi / 2, kPi / 2})
    {
        Matrix r;
        EulerMatrix(0, pitch, 0, r);
        attitude::AttitudeEstimator estimator;
        Check(estimator.Update(Sample(r), 0.001F), "initialize vertical attitude");
        // Euler roll/yaw are ambiguous here; compare orientation, not separate angles.
        CheckOrientation(estimator.GetEstimate(), r, 0.001);
    }
    Passed("configuration rejection and +/-90-degree pitch singularities");
}
}  // namespace

int main()
{
    StaticOrientations();
    SingleAxisMotion();
    CoupledMotion();
    YawWrap();
    GravityCorrection();
    RejectedAcceleration();
    BiasAndReset();
    BadInputs();
    BadConfigAndSingularity();
    std::printf("All %d attitude test groups passed. Synthetic math tests only; no hardware validation.\n", cases);
}
