#include "exo_sim/gait_trajectory.hpp"

#include <cmath>
#include <fstream>
#include <sstream>
#include <stdexcept>

namespace exo_sim {

namespace {

const double kPi = 3.14159265358979323846;

// Split one line of a tab-separated file into its fields.
std::vector<std::string> split_tabs(std::string line) {
  if (!line.empty() && line.back() == '\r') line.pop_back();  // Windows line endings
  std::vector<std::string> fields;
  std::stringstream ss(line);
  std::string field;
  while (std::getline(ss, field, '\t')) fields.push_back(field);
  return fields;
}

}  // namespace

GaitTrajectory::GaitTrajectory(const std::vector<double> & degrees, double stride_time)
    : stride_time_(stride_time) {
  if (degrees.size() < 2) throw std::runtime_error("trajectory needs at least 2 samples");
  if (stride_time <= 0.0) throw std::runtime_error("stride_time must be positive");
  for (double d : degrees) radians_.push_back(d * kPi / 180.0);
}

GaitTrajectory::GaitTrajectory(const std::string & path, const std::string & column,
                               double stride_time)
    : stride_time_(stride_time) {
  std::ifstream file(path);
  if (!file) throw std::runtime_error("could not open " + path);

  std::string line;
  std::getline(file, line);
  const std::vector<std::string> header = split_tabs(line);
  std::size_t col = header.size();
  for (std::size_t i = 0; i < header.size(); ++i) {
    if (header[i] == column) col = i;
  }
  if (col == header.size()) throw std::runtime_error("no column " + column + " in " + path);

  std::vector<double> degrees;
  while (std::getline(file, line)) {
    const std::vector<std::string> fields = split_tabs(line);
    if (col < fields.size() && !fields[col].empty()) degrees.push_back(std::stod(fields[col]));
  }
  // The file runs 0% to 100%. The 100% point is the start of the next stride,
  // so drop it to avoid repeating that sample.
  if (degrees.size() == 101) degrees.pop_back();

  *this = GaitTrajectory(degrees, stride_time);
}

double GaitTrajectory::angle_at(double t) const {
  double phase = std::fmod(t / stride_time_, 1.0);  // fraction of the stride, 0 to 1
  if (phase < 0.0) phase += 1.0;
  const double x = phase * static_cast<double>(radians_.size());
  const std::size_t i = static_cast<std::size_t>(x) % radians_.size();
  const std::size_t next = (i + 1) % radians_.size();  // wraps 99% back to 0%
  const double frac = x - std::floor(x);
  return radians_[i] * (1.0 - frac) + radians_[next] * frac;
}

double GaitTrajectory::stride_time() const { return stride_time_; }
std::size_t GaitTrajectory::size() const { return radians_.size(); }

}  // namespace exo_sim
