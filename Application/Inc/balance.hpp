#pragma once

#include "balance_controller.hpp"
#include "drv8874/drv8874.hpp"
#include "mg370/mg370.hpp"
#include "timencoder/timencoder.hpp"

namespace Control
{
class BalanceDrive
{
   public:
    BalanceDrive(const Hardware::Mg370 &motor1,
                 const Hardware::Mg370 &motor2,
                 const BalanceController::Config &control);
    void init();
    void update(const Position &position);
    void stop();
    void setSpeed(float speed);
    BalanceController controller_;

   private:
    Hardware::Mg370 motor1_;
    Hardware::Mg370 motor2_;
};
}  // namespace Control
