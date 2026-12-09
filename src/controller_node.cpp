// controller_node: the exoskeleton's controller.
// Listens for the knee state on /knee/state and answers with the exo's torque on
// /knee/torque. It never sees the knee's physics, only the measured state.
//   exo torque = assist_ratio x torque needed (feedforward from the leg model)
//              + PID correction on the tracking error,
// all clamped to the motor's torque limit.
// Units: angles in radians and torque in N*m on the topics; logs show degrees.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/gait_trajectory.hpp"
#include "exo_sim/knee_plant.hpp"
#include "exo_sim/pid_controller.hpp"
#include "exo_sim/safety_limits.hpp"

const double kDegToRad = 3.14159265358979323846 / 180.0;

class ControllerNode : public rclcpp::Node {
public:
  ControllerNode()
      : Node("controller"),
        pid_(declare_parameter("kp", 400.0),
             declare_parameter("ki", 200.0),
             declare_parameter("kd", 25.0)),
        leg_(declare_parameter("inertia", 0.5),
             declare_parameter("damping", 0.8),
             declare_parameter("gravity_torque", 0.0)),
        target_(declare_parameter("data_file", std::string("")),
                declare_parameter("data_column", std::string("RkneeAngZ25")),
                declare_parameter("stride_time", 0.742)),
        assist_ratio_(declare_parameter("assist_ratio", 0.0)),
        torque_limit_(declare_parameter("torque_limit", 300.0)),
        safety_(declare_parameter("safe_min_deg", 5.0) * kDegToRad,
                declare_parameter("safe_max_deg", 120.0) * kDegToRad,
                declare_parameter("safety_margin_deg", 5.0) * kDegToRad),
        safety_arm_time_(declare_parameter("safety_arm_time_s", 1.0)) {
    pid_.set_output_limit(torque_limit_);
    RCLCPP_INFO(get_logger(), "gains kp = %.1f  ki = %.1f  kd = %.1f  torque limit = %.1f Nm",
                get_parameter("kp").as_double(), get_parameter("ki").as_double(),
                get_parameter("kd").as_double(), torque_limit_);
    RCLCPP_INFO(get_logger(), "target: %s, stride %.3f s, exo assists with %.0f%% of the needed torque",
                get_parameter("data_column").as_string().c_str(), target_.stride_time(),
                100.0 * assist_ratio_);

    torque_pub_ = create_publisher<std_msgs::msg::Float64>("knee/torque", 10);
    target_pub_ = create_publisher<std_msgs::msg::Float64>("knee/target", 10);
    state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "knee/state", 10,
        [this](const sensor_msgs::msg::JointState & msg) { on_state(msg); });
    RCLCPP_INFO(get_logger(), "controller started, waiting for /knee/state");
  }

private:
  static double deg(double rad) { return rad * 180.0 / 3.14159265358979323846; }

  void on_state(const sensor_msgs::msg::JointState & msg) {
    if (msg.position.empty()) return;
    const double t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    const double angle = msg.position[0];
    const double dt = (last_t_ < 0.0) ? 0.01 : t - last_t_;  // normally 0.01 s
    last_t_ = t;
    if (dt <= 0.0) return;

    // Feedforward: the exo's share of the torque the leg model says is needed.
    // The torque is held for the next 10 ms, so aim at the middle of that window.
    const double tm = t + 0.005;
    const double needed = leg_.torque_needed(target_.angle_at(tm), target_.velocity_at(tm),
                                             target_.acceleration_at(tm));
    const double target = target_.angle_at(t);
    const double pid_torque = pid_.update(target, angle, dt, assist_ratio_ * needed);

    // Safety layer: block torque that pushes toward a limit; stop for good if the
    // knee leaves the safe range.
    // The fault check only arms after a short start-up grace period (counted from
    // this node's first message), so the knee swinging into place while the nodes
    // connect is not mistaken for a fault.
    if (start_t_ < 0.0) {
      start_t_ = t;
      next_log_ = std::floor(t) + 1.0;
    }
    const double torque = safety_.filter(angle, pid_torque, t - start_t_ >= safety_arm_time_);
    if (safety_.faulted() && !fault_reported_) {
      fault_reported_ = true;
      pid_.reset();
      RCLCPP_ERROR(get_logger(), "SAFETY STOP at t = %.2f s: knee at %.1f deg is outside the safe "
                   "range. Exo torque is now 0 until restart.", t, deg(angle));
    }

    std_msgs::msg::Float64 out;
    out.data = torque;
    torque_pub_->publish(out);
    out.data = target;
    target_pub_->publish(out);

    if (t - start_t_ >= 2.0) {  // skip the start-up while the nodes connect and the knee catches up
      sum_sq_error_ += (target - angle) * (target - angle);
      ++samples_;
      peak_torque_ = std::max(peak_torque_, std::abs(torque));
      if (std::abs(torque) >= torque_limit_) ++saturated_;
    }
    if (t >= next_log_) {
      next_log_ += 1.0;
      if (samples_ > 0) {
        RCLCPP_INFO(get_logger(),
                    "t = %.0f s  angle = %.1f  target = %.1f  RMS error = %.2f deg  "
                    "peak exo torque = %.1f Nm  (at limit %.0f%% of the time)%s",
                    t, deg(angle), deg(target), deg(std::sqrt(sum_sq_error_ / samples_)),
                    peak_torque_, 100.0 * saturated_ / samples_,
                    safety_.faulted() ? "  SAFETY STOP" : "");
      }
    }
  }

  exo_sim::PidController pid_;
  exo_sim::KneePlant leg_;  // used only as a model, to compute the torque needed
  exo_sim::GaitTrajectory target_;
  const double assist_ratio_;
  const double torque_limit_;
  exo_sim::SafetyLimits safety_;
  const double safety_arm_time_;
  double start_t_ = -1.0;  // time of the first knee state this node received
  bool fault_reported_ = false;
  double last_t_ = -1.0;
  double sum_sq_error_ = 0.0;
  long samples_ = 0;
  long saturated_ = 0;
  double peak_torque_ = 0.0;
  double next_log_ = 1.0;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr torque_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
