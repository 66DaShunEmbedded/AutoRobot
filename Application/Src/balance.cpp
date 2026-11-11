#include "balance.hpp"

namespace Control
{
BalanceDrive::BalanceDrive(const Hardware::Mg370 &motor1,
                           const Hardware::Mg370 &motor2,
                           const BalanceController::Config &control)
    : motor1_(motor1), motor2_(motor2), controller_(control)
{
}

void BalanceDrive::init()
{
    motor1_.init();
    motor2_.init();
}

void BalanceDrive::update(const Position &position)
{
    motor1_.update();
    motor2_.update();
    const auto output = controller_.update(position, motor1_.state.rpm, motor2_.state.rpm);
    motor1_.setDuty(output.motor1);
    motor2_.setDuty(output.motor2);
}

void BalanceDrive::stop()
{
    motor1_.stop();
    motor2_.stop();
    controller_.reset();
}

void BalanceDrive::setSpeed(float speed) { controller_.setSpeed(speed); }

}  // namespace Control