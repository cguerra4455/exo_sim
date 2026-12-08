#include <cstdio>
#include "exo_sim/pid_controller.hpp"

int main() {
  // Plant: J * accel = torque - b * velocity
  const double J = 0.5;    // inertia
  const double b = 0.8;    // damping
  const double dt = 0.001; // 1 kHz

  exo_sim::PidController pid(20.0, 5.0, 4.0);

  pid.set_output_limit(100.0);

  double angle = 0.0, velocity = 0.0;
  const double target = 30.0;  // degrees

  std::printf("time,angle,torque\n");
  for (int i = 0; i <= 5000; ++i) {
    const double t = i * dt;
    const double torque = pid.update(target, angle, dt);
    const double accel = (torque - b * velocity) / J;
    velocity += accel * dt;
    angle += velocity * dt;
    if (i % 50 == 0) std::printf("%.3f,%.3f,%.3f\n", t, angle, torque);
  }
  return 0;
}
