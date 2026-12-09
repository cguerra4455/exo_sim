#pragma once

namespace exo_sim {

class PidController {
public:
  PidController(double kp, double ki, double kd);

  // Returns the control output (torque) for one time step.
  // feedforward is an extra torque added before the limit is applied
  // (for example a model's prediction of the torque needed). Default 0.
  double update(double setpoint, double measurement, double dt, double feedforward = 0.0);

  void reset();

  // Optional: clamp the output to +/- limit (for example a motor's max torque).
  void set_output_limit(double limit);

private:
  double kp_, ki_, kd_;
  double integral_ = 0.0;
  double prev_error_ = 0.0;
  bool first_call_ = true;
  double limit_ = 0.0;
  bool has_limit_ = false;
};

}  // namespace exo_sim
