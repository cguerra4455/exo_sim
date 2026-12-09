#include "exo_sim/safety_limits.hpp"

namespace exo_sim {

SafetyLimits::SafetyLimits(double min_angle, double max_angle, double margin)
    : min_angle_(min_angle), max_angle_(max_angle), margin_(margin) {}

double SafetyLimits::filter(double angle, double torque, bool allow_arming) {
  const bool inside = angle >= min_angle_ && angle <= max_angle_;
  if (inside && allow_arming) armed_ = true;
  if (armed_ && !inside) faulted_ = true;  // latched: never cleared
  if (faulted_) return 0.0;

  // Positive torque bends the knee (more flexion), negative straightens it.
  if (angle < min_angle_ + margin_ && torque < 0.0) return 0.0;  // don't push it straighter
  if (angle > max_angle_ - margin_ && torque > 0.0) return 0.0;  // don't bend it further
  return torque;
}

bool SafetyLimits::faulted() const { return faulted_; }
bool SafetyLimits::armed() const { return armed_; }

}  // namespace exo_sim
