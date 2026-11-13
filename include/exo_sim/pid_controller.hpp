#pragma once

namespace exo_sim {

class PidController {
public:
  PidController(double kp, double ki, double kd);

  // Returns the control output (torque) for one time step.
  double update(double setpoint, double measurement, double dt);

  void reset();

private:
  double kp_, ki_, kd_;
  double integral_ = 0.0;
  double prev_error_ = 0.0;
  bool first_call_ = true;
};

}  // namespace exo_sim
