// test/test_safety_limits.cpp
// Checks the exo's safety layer. Angles in radians; safe range 0.1 to 2.0, margin 0.1.
#include <iostream>
#include "exo_sim/safety_limits.hpp"

static int failures = 0;

#define CHECK(condition)                                         \
  do {                                                           \
    if (!(condition)) {                                          \
      std::cout << "FAIL: " #condition " (line " << __LINE__     \
                << ")\n";                                        \
      ++failures;                                                \
    }                                                            \
  } while (0)

// In the middle of the range, torque passes through unchanged, both ways.
void test_passes_torque_in_range() {
  exo_sim::SafetyLimits safety(0.1, 2.0, 0.1);
  CHECK(safety.filter(1.0, 15.0) == 15.0);
  CHECK(safety.filter(1.0, -15.0) == -15.0);
  CHECK(!safety.faulted());
}

// Near the straight end (below 0.2), straightening torque is blocked but
// bending torque is still allowed. Near the bent end, the reverse.
void test_blocks_torque_toward_a_limit() {
  exo_sim::SafetyLimits safety(0.1, 2.0, 0.1);
  CHECK(safety.filter(0.15, -10.0) == 0.0);
  CHECK(safety.filter(0.15, 10.0) == 10.0);
  CHECK(safety.filter(1.95, 10.0) == 0.0);
  CHECK(safety.filter(1.95, -10.0) == -10.0);
  CHECK(!safety.faulted());
}

// Leaving the range latches a fault: torque stays 0 even after coming back.
void test_fault_latches() {
  exo_sim::SafetyLimits safety(0.1, 2.0, 0.1);
  safety.filter(1.0, 5.0);               // inside: arms the check
  CHECK(safety.filter(0.05, 5.0) == 0.0);  // outside: fault
  CHECK(safety.faulted());
  CHECK(safety.filter(1.0, 5.0) == 0.0);   // back inside: still off
}

// Starting outside the range (knee hanging straight) is not a fault; the check
// arms only once the knee has been inside.
void test_not_armed_at_start() {
  exo_sim::SafetyLimits safety(0.1, 2.0, 0.1);
  CHECK(safety.filter(0.0, 10.0) == 10.0);  // bending it into range is allowed
  CHECK(!safety.armed());
  CHECK(!safety.faulted());
  safety.filter(0.5, 10.0);
  CHECK(safety.armed());
}

// During a start-up grace period (allow_arming = false) the knee can pass through
// the range and back out without a fault; the check arms only once allowed.
void test_grace_period() {
  exo_sim::SafetyLimits safety(0.1, 2.0, 0.1);
  safety.filter(0.5, 5.0, false);           // inside, but not allowed to arm yet
  CHECK(safety.filter(0.05, 5.0, false) == 5.0);
  CHECK(!safety.faulted());
  safety.filter(0.5, 5.0, true);            // grace period over: arms
  CHECK(safety.armed());
  CHECK(safety.filter(0.05, 5.0, true) == 0.0);
  CHECK(safety.faulted());
}

int main() {
  test_passes_torque_in_range();
  test_blocks_torque_toward_a_limit();
  test_fault_latches();
  test_not_armed_at_start();
  test_grace_period();

  if (failures == 0) {
    std::cout << "All safety tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
