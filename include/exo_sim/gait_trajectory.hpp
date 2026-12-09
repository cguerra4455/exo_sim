#pragma once

#include <cstddef>
#include <string>
#include <vector>

namespace exo_sim {

// One gait cycle of a joint angle, played back on repeat.
// The cycle is stored as evenly spaced samples (0%, 1%, ..., 99% of the stride);
// angles in between are found by straight-line interpolation.
class GaitTrajectory {
public:
  // Load one column (for example "RkneeAngZ25") from a tab-separated file such as
  // Fukuchi et al. (2017) "RBDSxxxprocessed.txt". Values in the file are in degrees.
  // Throws std::runtime_error if the file or column cannot be found.
  GaitTrajectory(const std::string & path, const std::string & column, double stride_time);

  // Build directly from a list of angles in degrees (used by the tests).
  GaitTrajectory(const std::vector<double> & degrees, double stride_time);

  // Target angle in radians at time t (seconds). Repeats every stride_time.
  double angle_at(double t) const;

  // Its rate of change (rad/s) and acceleration (rad/s^2), from finite differences.
  double velocity_at(double t) const;
  double acceleration_at(double t) const;

  double stride_time() const;
  std::size_t size() const;  // samples per stride

private:
  double interpolate(const std::vector<double> & samples, double t) const;

  std::vector<double> radians_;
  std::vector<double> velocity_;
  std::vector<double> acceleration_;
  double stride_time_;
};

}  // namespace exo_sim
