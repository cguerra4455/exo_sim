#include <cmath>
#include <cstdio>
#include "exo_sim/pid_controller.hpp"

// Target knee angle (degrees) at time t: a smooth swing between 0 and 60.
// cos(0) = 1, so the target starts at 30 - 30 = 0 and eases away from there.
double target_at(double t) {
  const double pi = 3.14159265358979323846;
  const double freq_hz = 0.5;  // one full swing every 2 seconds
  return 30.0 - 30.0 * std::cos(2.0 * pi * freq_hz * t);
}

int main() {
  // Plant: J * accel = torque - b * velocity
  const double J = 0.5;    // inertia
  const double b = 0.8;    // damping
  const double dt = 0.001; // 1 kHz

  exo_sim::PidController pid(100.0, 20.0, 10.0);
  pid.set_output_limit(300.0);

  double angle = 0.0, velocity = 0.0;
  double sum_sq_error = 0.0;  // for the RMS tracking error
  int samples = 0;

  std::printf("time,angle,torque,target\n");
  for (int i = 0; i <= 5000; ++i) {
    const double t = i * dt;
    const double target = target_at(t);
    if (t >= 1.0) {  // skip the first second while the knee gets going
      sum_sq_error += (target - angle) * (target - angle);
      ++samples;
    }
    const double torque = pid.update(target, angle, dt);
    const double accel = (torque - b * velocity) / J;
    velocity += accel * dt;
    angle += velocity * dt;
    if (i % 50 == 0) std::printf("%.3f,%.3f,%.3f,%.3f\n", t, angle, torque, target);
  }
  std::fprintf(stderr, "RMS tracking error (t >= 1 s): %.2f deg\n",
               std::sqrt(sum_sq_error / samples));
  return 0;
}
