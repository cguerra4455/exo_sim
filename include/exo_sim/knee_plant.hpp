#pragma once

namespace exo_sim {

// A simple simulated knee: the shank and foot swinging below a fixed thigh.
// Physics: inertia * accel = torque - damping * velocity - gravity_torque * sin(angle)
// With gravity_torque = 0 it is the original spinning mass with friction.
class KneePlant {
public:
  KneePlant(double inertia, double damping, double gravity_torque = 0.0);

  // Apply a torque for one time step and move the knee forward in time.
  void step(double torque, double dt);

  double angle() const;
  double velocity() const;

  // "Inverse dynamics": the torque this knee needs to have the given
  // acceleration at the given angle and velocity.
  double torque_needed(double angle, double velocity, double accel) const;

  // Put the knee at rest at the given angle (0 by default).
  void reset(double angle = 0.0);

private:
  double inertia_, damping_, gravity_torque_;
  double angle_ = 0.0;
  double velocity_ = 0.0;
};

}  // namespace exo_sim
