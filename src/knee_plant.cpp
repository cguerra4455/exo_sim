#include "exo_sim/knee_plant.hpp"

namespace exo_sim {

KneePlant::KneePlant(double inertia, double damping)
    : inertia_(inertia), damping_(damping) {}

void KneePlant::step(double torque, double dt) {
  const double accel = (torque - damping_ * velocity_) / inertia_;
  velocity_ += accel * dt;   // update speed first...
  angle_ += velocity_ * dt;  // ...then use the new speed to move
}

double KneePlant::angle() const { return angle_; }
double KneePlant::velocity() const { return velocity_; }

void KneePlant::reset() {
  angle_ = 0.0;
  velocity_ = 0.0;
}

}  // namespace exo_sim
