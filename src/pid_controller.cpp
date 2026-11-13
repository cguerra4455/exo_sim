#include "exo_sim/pid_controller.hpp"

namespace exo_sim {

PidController::PidController(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd) {}

double PidController::update(double setpoint, double measurement, double dt) {
  const double error = setpoint - measurement;
  integral_ += error * dt;

  double derivative = 0.0;
  if (!first_call_ && dt > 0.0) {
    derivative = (error - prev_error_) / dt;
  }
  first_call_ = false;
  prev_error_ = error;

  return kp_ * error + ki_ * integral_ + kd_ * derivative;
}

void PidController::reset() {
  integral_ = 0.0;
  prev_error_ = 0.0;
  first_call_ = true;
}

}  // namespace exo_sim
