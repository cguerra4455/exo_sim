#include "exo_sim/knee_plant.hpp"

#include <cmath>

namespace exo_sim {

KneePlant::KneePlant(double inertia, double damping, double gravity_torque)
    : inertia_(inertia), damping_(damping), gravity_torque_(gravity_torque) {}

void KneePlant::step(double torque, double dt) {
  // Gravity pulls the shank back toward hanging straight down (angle 0).
  const double gravity = gravity_torque_ * std::sin(angle_);
  const double accel = (torque - damping_ * velocity_ - gravity) / inertia_;
  velocity_ += accel * dt;   // update speed first...
  angle_ += velocity_ * dt;  // ...then use the new speed to move

  // Hard stops: clamp the angle and stop any motion further into the stop.
  if (has_limits_) {
    if (angle_ < min_angle_) {
      angle_ = min_angle_;
      if (velocity_ < 0.0) velocity_ = 0.0;
    } else if (angle_ > max_angle_) {
      angle_ = max_angle_;
      if (velocity_ > 0.0) velocity_ = 0.0;
    }
  }
}

void KneePlant::set_joint_limits(double min_angle, double max_angle) {
  min_angle_ = min_angle;
  max_angle_ = max_angle;
  has_limits_ = true;
}

double KneePlant::angle() const { return angle_; }
double KneePlant::velocity() const { return velocity_; }

double KneePlant::torque_needed(double angle, double velocity, double accel) const {
  // The physics equation from step(), solved for torque instead of accel.
  return inertia_ * accel + damping_ * velocity + gravity_torque_ * std::sin(angle);
}

void KneePlant::reset(double angle) {
  angle_ = angle;
  velocity_ = 0.0;
}

}  // namespace exo_sim
