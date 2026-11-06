#include <assert.h>
#include <math.h>

#include "attitude.hpp"
#include "balance_controller.hpp"

namespace
{
void expectNear(float actual, float expected, float tolerance = 0.00001f)
{
    assert(fabsf(actual - expected) < tolerance);
}

void testAttitude()
{
    Control::AttitudeEstimator estimator;
    const Control::AttitudeEstimator::Sample calibration{0.0f, 1.0f, 0.1f, -0.2f, 0.3f};
    for (int i = 0; i < 199; ++i)
        estimator.update(calibration);
    estimator.update({1.0f, 1.0f, 0.1f, -0.2f, 0.3f});
    expectNear(estimator.position().pitch, 0.0f);
    expectNear(estimator.position().gyro_x, 0.0f);

    estimator.update({1.0f, 1.0f, 0.2f, -0.4f, 0.304f});
    expectNear(estimator.position().pitch, atan2f(1.0f, 1.0f));
    expectNear(estimator.position().gyro_x, 0.1f);
    expectNear(estimator.position().gyro_y, -0.2f);
    expectNear(estimator.position().gyro_z, 0.0f);
    expectNear(estimator.position().yaw, 0.0f);

    estimator.update({0.0f, 1.0f, 1.1f, -0.2f, 1.3f});
    expectNear(estimator.position().pitch, 0.999f * (atan2f(1.0f, 1.0f) + 0.001f));
    expectNear(estimator.position().yaw, 0.001f);

    for (int i = 0; i < 4000; ++i)
        estimator.update({0.0f, 1.0f, 0.1f, -0.2f, 1.3f});
    expectNear(estimator.position().yaw, 4.001f - 6.2831853f, 0.0002f);
    for (int i = 0; i < 6500; ++i)
        estimator.update({0.0f, 1.0f, 0.1f, -0.2f, -0.7f});
    expectNear(estimator.position().yaw, 4.001f - 6.5f, 0.0005f);

    Control::AttitudeEstimator independent;
    expectNear(independent.position().pitch, 0.0f);
    expectNear(independent.position().yaw, 0.0f);
}

void testBalance()
{
    Control::BalanceController controller(Control::BalanceController::Config{});
    Position position{};
    position.pitch = 0.1f;
    position.yaw = 0.2f;
    position.gyro_x = 0.5f;
    const auto first = controller.update(position, 30.0f, -30.0f);

    const float ground = static_cast<float>(60.0 * M_PI / 60.0 + 0.5f);
    const float speed = (1.0f - 0.98f) * ground;
    const float target = 0.012f * speed + 0.005f * speed * 0.001f;
    const float gyro_output = -0.127f * 0.3f + 6.2f * (target - 0.1f);
    expectNear(first.motor1, -gyro_output - 0.1f);
    expectNear(first.motor2, gyro_output - 0.1f);

    float filtered_gyro = 0.3f;
    float filtered_speed = speed;
    float integral = -0.005f * speed * 0.001f;
    for (int i = 0; i < 50; ++i)
    {
        filtered_gyro = 0.4f * filtered_gyro + 0.6f * position.gyro_x;
        filtered_speed = 0.98f * filtered_speed + (1.0f - 0.98f) * ground;
        integral -= 0.005f * filtered_speed * 0.001f;
        const float angle = 0.012f * filtered_speed - integral;
        const float expected = -0.127f * filtered_gyro + 6.2f * (angle - position.pitch);
        const auto output = controller.update(position, 30.0f, -30.0f);
        expectNear(output.motor1, -expected - 0.1f);
        expectNear(output.motor2, expected - 0.1f);
    }

    position.pitch = 10.0f;
    position.yaw = 0.4f;
    const auto limited = controller.update(position, 0.0f, 0.0f);
    expectNear(limited.motor1, 0.8f);
    expectNear(limited.motor2, -1.2f);

    controller.reset();
    controller.reset();
    position.pitch = 0.0f;
    position.yaw = 0.0f;
    position.gyro_x = 0.0f;
    const auto resumed = controller.update(position, 0.0f, 0.0f);
    // The existing pause behavior retains the gyro low-pass filter.
    const float retained_gyro = 0.4f * (0.4f * filtered_gyro + 0.6f * 0.5f);
    expectNear(resumed.motor1, 0.127f * retained_gyro);
    expectNear(resumed.motor2, -0.127f * retained_gyro);

    Control::BalanceController independent(Control::BalanceController::Config{});
    const auto zero = independent.update(position, 0.0f, 0.0f);
    expectNear(zero.motor1, 0.0f);
    expectNear(zero.motor2, 0.0f);
}
}  // namespace

int main()
{
    testAttitude();
    testBalance();
}
