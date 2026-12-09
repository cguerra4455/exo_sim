#pragma once

namespace exo_sim {

// Safety layer for the exo's torque, based on the knee angle (radians).
//  - Near either end of the safe range (within `margin`), torque that would push
//    the knee further toward that end is blocked.
//  - If the knee leaves the safe range, a fault is latched: the torque is 0 from
//    then on, until the node is restarted.
//  - The fault check is only "armed" once the knee has been inside the safe range,
//    so starting outside it (for example hanging straight at 0) is not a fault.
class SafetyLimits {
public:
  SafetyLimits(double min_angle, double max_angle, double margin);

  // Returns the torque that is safe to apply at this angle.
  // allow_arming = false keeps the fault check off (used for a start-up grace period).
  double filter(double angle, double torque, bool allow_arming = true);

  bool faulted() const;
  bool armed() const;

private:
  double min_angle_, max_angle_, margin_;
  bool armed_ = false;
  bool faulted_ = false;
};

}  // namespace exo_sim
