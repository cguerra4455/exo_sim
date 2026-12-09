// test/test_knee_plant.cpp
// Checks the simulated knee against answers worked out by hand.
#include <cmath>     // std::abs, std::sin
#include <iostream>  // std::cout
#include "exo_sim/knee_plant.hpp"

static int failures = 0;

#define CHECK(condition)                                         \
  do {                                                           \
    if (!(condition)) {                                          \
      std::cout << "FAIL: " #condition " (line " << __LINE__     \
                << ")\n";                                        \
      ++failures;                                                \
    }                                                            \
  } while (0)

// A new knee is at rest at 0 degrees.
void test_starts_at_rest() {
  exo_sim::KneePlant knee(0.5, 0.8);
  CHECK(knee.angle() == 0.0);
  CHECK(knee.velocity() == 0.0);
}

// One step by hand: accel = (10 - 0.8 * 0) / 0.5 = 20
// velocity = 0 + 20 * 0.01 = 0.2,  angle = 0 + 0.2 * 0.01 = 0.002
void test_one_step_by_hand() {
  exo_sim::KneePlant knee(0.5, 0.8);
  knee.step(10.0, 0.01);
  CHECK(std::abs(knee.velocity() - 0.2) < 1e-12);
  CHECK(std::abs(knee.angle() - 0.002) < 1e-12);
}

// With a steady torque, damping caps the speed at torque / damping.
// 8 / 0.8 = 10 deg/s. After 20 s (32 time constants) it should be there.
void test_damping_sets_top_speed() {
  exo_sim::KneePlant knee(0.5, 0.8);
  for (int i = 0; i < 20000; ++i) knee.step(8.0, 0.001);
  CHECK(std::abs(knee.velocity() - 10.0) < 1e-6);
}

// With no torque, a moving knee slows down but never reverses.
void test_coasts_to_a_stop() {
  exo_sim::KneePlant knee(0.5, 0.8);
  knee.step(100.0, 0.1);  // give it a push
  const double v0 = knee.velocity();
  for (int i = 0; i < 20000; ++i) knee.step(0.0, 0.001);
  CHECK(knee.velocity() > 0.0);
  CHECK(knee.velocity() < 0.001 * v0);
}

// reset() puts it back at rest.
void test_reset() {
  exo_sim::KneePlant knee(0.5, 0.8);
  knee.step(50.0, 0.1);
  knee.reset();
  CHECK(knee.angle() == 0.0);
  CHECK(knee.velocity() == 0.0);
}

// Gravity by hand: start at 0.5 rad, no torque, inertia 0.5, gravity_torque 10.
// accel = -10 * sin(0.5) / 0.5,  velocity = accel * 0.01,  angle = 0.5 + velocity * 0.01
void test_gravity_one_step_by_hand() {
  exo_sim::KneePlant knee(0.5, 0.8, 10.0);
  knee.reset(0.5);
  knee.step(0.0, 0.01);
  const double accel = -10.0 * std::sin(0.5) / 0.5;
  CHECK(std::abs(knee.velocity() - accel * 0.01) < 1e-12);
  CHECK(std::abs(knee.angle() - (0.5 + accel * 0.01 * 0.01)) < 1e-12);
}

// A torque that exactly cancels gravity holds the knee still.
void test_torque_balances_gravity() {
  exo_sim::KneePlant knee(0.5, 0.8, 10.0);
  knee.reset(0.5);
  for (int i = 0; i < 1000; ++i) knee.step(10.0 * std::sin(0.5), 0.001);
  CHECK(std::abs(knee.angle() - 0.5) < 1e-12);
  CHECK(std::abs(knee.velocity()) < 1e-12);
}

// torque_needed() is the exact inverse of step(): asking for an acceleration
// of 2 rad/s^2 from rest at 0.3 rad gives velocity 2 * dt after one step.
void test_torque_needed_matches_step() {
  exo_sim::KneePlant knee(0.5, 0.8, 10.0);
  knee.reset(0.3);
  knee.step(knee.torque_needed(0.3, 0.0, 2.0), 0.001);
  CHECK(std::abs(knee.velocity() - 2.0 * 0.001) < 1e-12);
}

// A hard stop at 0: pushing straighter just holds the knee at 0, at rest.
void test_joint_limit_stops_motion() {
  exo_sim::KneePlant knee(0.5, 0.8, 10.0);
  knee.set_joint_limits(0.0, 2.0);
  knee.reset(0.1);
  for (int i = 0; i < 1000; ++i) knee.step(-50.0, 0.001);
  CHECK(knee.angle() == 0.0);
  CHECK(knee.velocity() == 0.0);
}

// The stop only blocks one direction: bending torque moves the knee off it.
void test_joint_limit_releases() {
  exo_sim::KneePlant knee(0.5, 0.8, 10.0);
  knee.set_joint_limits(0.0, 2.0);
  knee.step(-50.0, 0.01);  // pressed into the stop
  knee.step(50.0, 0.01);   // now bend it
  CHECK(knee.angle() > 0.0);
  CHECK(knee.velocity() > 0.0);
}

int main() {
  test_starts_at_rest();
  test_one_step_by_hand();
  test_damping_sets_top_speed();
  test_coasts_to_a_stop();
  test_reset();
  test_gravity_one_step_by_hand();
  test_torque_balances_gravity();
  test_torque_needed_matches_step();
  test_joint_limit_stops_motion();
  test_joint_limit_releases();

  if (failures == 0) {
    std::cout << "All knee tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
