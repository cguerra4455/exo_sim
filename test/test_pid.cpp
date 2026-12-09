// test/test_pid.cpp
// A small program with its own main() that checks PidController does what we
// expect. It prints "All tests passed" and exits with 0 if everything is right.
#include <cmath>     // std::abs
#include <iostream>  // std::cout
#include "exo_sim/pid_controller.hpp"

static int failures = 0;  // Counts how many checks failed.

// CHECK(x) is a "macro": a find-and-replace the compiler does before building.
// It prints which check failed and on which line, then counts the failure.
// #condition turns the code you wrote into text, so the message shows it.
#define CHECK(condition)                                         \
  do {                                                           \
    if (!(condition)) {                                          \
      std::cout << "FAIL: " << #condition << " (line " << __LINE__ \
                << ")\n";                                        \
      ++failures;                                                \
    }                                                            \
  } while (0)

// With only kp = 2 and an error of 10, the output must be 2 * 10 = 20.
// (Decimal numbers are never compared with ==, so we allow a tiny difference.)
void test_proportional_only() {
  exo_sim::PidController pid(2.0, 0.0, 0.0);
  CHECK(std::abs(pid.update(10.0, 0.0, 0.01) - 20.0) < 1e-9);
}

// With only ki = 1 and a constant error of 1, the integral grows by
// error * dt = 0.5 each step: 0.5 after step one, 1.0 after step two.
void test_integral_accumulates() {
  exo_sim::PidController pid(0.0, 1.0, 0.0);
  CHECK(std::abs(pid.update(1.0, 0.0, 0.5) - 0.5) < 1e-9);
  CHECK(std::abs(pid.update(1.0, 0.0, 0.5) - 1.0) < 1e-9);
}

// With only kd = 1: the first call has no previous error, so the output is 0.
// On the second call the error falls from 10 to 5 in 0.1 s, a change of
// -5 / 0.1 = -50 per second.
void test_derivative_skips_first_call() {
  exo_sim::PidController pid(0.0, 0.0, 1.0);
  CHECK(std::abs(pid.update(10.0, 0.0, 0.1)) < 1e-9);
  CHECK(std::abs(pid.update(10.0, 5.0, 0.1) - (-50.0)) < 1e-9);
}

// After reset(), the controller must behave exactly like a brand new one.
void test_reset_clears_history() {
  exo_sim::PidController pid(1.0, 1.0, 1.0);
  const double first = pid.update(10.0, 0.0, 1.0);  // 10 + 10 + 0 = 20
  pid.update(10.0, 5.0, 1.0);                       // build up some history
  pid.reset();
  CHECK(std::abs(pid.update(10.0, 0.0, 1.0) - first) < 1e-9);
}

// With a limit of 10, a big error must give exactly 10 (and -10 for a negative error).
void test_output_is_clamped() {
  exo_sim::PidController pid(100.0, 0.0, 0.0);
  pid.set_output_limit(10.0);
  CHECK(std::abs(pid.update(10.0, 0.0, 0.01) - 10.0) < 1e-9);
  CHECK(std::abs(pid.update(-10.0, 0.0, 0.01) - (-10.0)) < 1e-9);
}

// While saturated, the integral must not keep growing. After 5 clamped steps,
// an error of 0 should give 0 output. Without anti-windup it would give 50.
void test_no_windup_while_saturated() {
  exo_sim::PidController pid(100.0, 1.0, 0.0);
  pid.set_output_limit(10.0);
  for (int i = 0; i < 5; ++i) {
    pid.update(10.0, 0.0, 1.0);
  }
  CHECK(std::abs(pid.update(0.0, 0.0, 1.0)) < 1e-9);
}

// Closed loop: a made-up knee (inertia 1.0, damping 0.5, not your real model)
// driven by your gains should settle near the 30 degree target after 10 s.
void test_knee_reaches_target() {
  exo_sim::PidController pid(20.0, 5.0, 4.0);
  double angle = 0.0;
  double velocity = 0.0;
  const double inertia = 1.0;
  const double damping = 0.5;
  const double dt = 0.001;  // 1 ms steps
  for (int i = 0; i < 10000; ++i) {
    const double torque = pid.update(30.0, angle, dt);
    velocity += (torque - damping * velocity) / inertia * dt;  // F = m * a
    angle += velocity * dt;
  }
  std::cout << "final angle: " << angle << " deg\n";
  CHECK(std::abs(angle - 30.0) < 0.5);
}

// Feedforward is simply added: kp = 2, error 3, feedforward 5 -> 2 * 3 + 5 = 11.
void test_feedforward_adds() {
  exo_sim::PidController pid(2.0, 0.0, 0.0);
  CHECK(std::abs(pid.update(3.0, 0.0, 0.01, 5.0) - 11.0) < 1e-9);
}

// Feedforward counts toward the limit: 8 + 1 * 5 = 13, clamped to 10.
void test_feedforward_counts_toward_limit() {
  exo_sim::PidController pid(1.0, 0.0, 0.0);
  pid.set_output_limit(10.0);
  CHECK(std::abs(pid.update(5.0, 0.0, 0.01, 8.0) - 10.0) < 1e-9);
}

int main() {
  test_proportional_only();
  test_integral_accumulates();
  test_derivative_skips_first_call();
  test_reset_clears_history();
  test_output_is_clamped();
  test_no_windup_while_saturated();
  test_knee_reaches_target();
  test_feedforward_adds();
  test_feedforward_counts_toward_limit();

  if (failures == 0) {
    std::cout << "All tests passed\n";
  }
  return failures == 0 ? 0 : 1;  // 0 tells the shell "success".
}
