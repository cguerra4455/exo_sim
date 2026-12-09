#include "exo_sim/pid_controller.hpp"

#include <cmath>

namespace exo_sim {

PidController::PidController(double kp, double ki, double kd)
    : kp_(kp), ki_(ki), kd_(kd) {}

double PidController::update(double setpoint, double measurement, double dt,
                             double feedforward) {
  const double error = setpoint - measurement;
  const double prev_integral = integral_;
  integral_ += error * dt;

  double derivative = 0.0;
  if (!first_call_ && dt > 0.0) {
    derivative = (error - prev_error_) / dt;
  }
  first_call_ = false;
  prev_error_ = error;

  double output = feedforward + kp_ * error + ki_ * integral_ + kd_ * derivative;

  if (has_limit_ && std::abs(output) > limit_) {
    output = (output > 0.0) ? limit_ : -limit_;
    integral_ = prev_integral;  // anti-windup: stop accumulating while saturated
  }
  return output;
}

void PidController::set_output_limit(double limit) {
  limit_ = limit;
  has_limit_ = true;
}

void PidController::reset() {
  integral_ = 0.0;
  prev_error_ = 0.0;
  first_call_ = true;
}

}  // namespace exo_sim
