// test/test_gait_trajectory.cpp
// Checks loading and playing back a gait cycle.
#include <cmath>
#include <cstdio>    // std::remove
#include <fstream>
#include <iostream>
#include <stdexcept>
#include "exo_sim/gait_trajectory.hpp"

static int failures = 0;

#define CHECK(condition)                                         \
  do {                                                           \
    if (!(condition)) {                                          \
      std::cout << "FAIL: " #condition " (line " << __LINE__     \
                << ")\n";                                        \
      ++failures;                                                \
    }                                                            \
  } while (0)

const double kPi = 3.14159265358979323846;
const double kDeg = kPi / 180.0;  // one degree in radians

// 4 samples per stride, stride 4 s: one sample per second.
void test_samples_and_interpolation() {
  exo_sim::GaitTrajectory traj({0.0, 90.0, 180.0, 90.0}, 4.0);
  CHECK(traj.size() == 4);
  CHECK(std::abs(traj.angle_at(0.0) - 0.0) < 1e-12);
  CHECK(std::abs(traj.angle_at(1.0) - 90.0 * kDeg) < 1e-12);
  CHECK(std::abs(traj.angle_at(0.5) - 45.0 * kDeg) < 1e-12);   // halfway 0 -> 90
  CHECK(std::abs(traj.angle_at(3.5) - 45.0 * kDeg) < 1e-12);   // halfway 90 -> back to 0
}

// After one stride it starts over.
void test_repeats_every_stride() {
  exo_sim::GaitTrajectory traj({0.0, 90.0, 180.0, 90.0}, 4.0);
  CHECK(std::abs(traj.angle_at(5.0) - traj.angle_at(1.0)) < 1e-12);
  CHECK(std::abs(traj.angle_at(42.5) - traj.angle_at(2.5)) < 1e-12);
}

// Reads the right column from a tab-separated file and drops the 100% row.
void test_load_from_file() {
  const char * path = "test_gait_tmp.txt";
  {
    std::ofstream f(path);
    f << "PercGcycle\tOther\tKnee\n";
    for (int i = 0; i <= 100; ++i) f << i << "\t" << -1 << "\t" << 2.0 * i << "\n";
  }
  exo_sim::GaitTrajectory traj(path, "Knee", 1.0);
  CHECK(traj.size() == 100);
  CHECK(std::abs(traj.angle_at(0.25) - 50.0 * kDeg) < 1e-9);  // 25% -> 2 * 25 = 50 deg
  std::remove(path);
}

// Asking for a column that does not exist is an error, not a silent zero.
void test_missing_column_throws() {
  const char * path = "test_gait_tmp.txt";
  {
    std::ofstream f(path);
    f << "PercGcycle\tKnee\n0\t1\n1\t2\n";
  }
  bool threw = false;
  try {
    exo_sim::GaitTrajectory traj(path, "Ankle", 1.0);
  } catch (const std::runtime_error &) {
    threw = true;
  }
  CHECK(threw);
  std::remove(path);
}

int main() {
  test_samples_and_interpolation();
  test_repeats_every_stride();
  test_load_from_file();
  test_missing_column_throws();

  if (failures == 0) {
    std::cout << "All gait tests passed\n";
  }
  return failures == 0 ? 0 : 1;
}
