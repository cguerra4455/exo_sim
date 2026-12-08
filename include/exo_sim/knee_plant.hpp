#pragma once

namespace exo_sim {

// A simple simulated knee: a mass that spins, with friction.
// Physics: inertia * accel = torque - damping * velocity
class KneePlant {
public:
  KneePlant(double inertia, double damping);

  // Apply a torque for one time step and move the knee forward in time.
  void step(double torque, double dt);

  double angle() const;     // degrees
  double velocity() const;  // degrees per second

  // Put the knee back at rest at 0 degrees.
  void reset();

private:
  double inertia_, damping_;
  double angle_ = 0.0;
  double velocity_ = 0.0;
};

}  // namespace exo_sim
