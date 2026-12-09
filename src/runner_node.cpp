// runner_node: the runner's own muscles.
// Supplies its share of the torque the knee needs to follow the recorded gait:
//   muscle torque = (1 - assist_ratio) x torque needed
// where "torque needed" comes from inverse dynamics of the leg model.
// This is an idealized runner: perfect timing, no reflexes, no fatigue.
#include <algorithm>
#include <cmath>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/gait_trajectory.hpp"
#include "exo_sim/knee_plant.hpp"

class RunnerNode : public rclcpp::Node {
public:
  RunnerNode()
      : Node("runner"),
        leg_(declare_parameter("inertia", 0.5),
             declare_parameter("damping", 0.8),
             declare_parameter("gravity_torque", 0.0)),
        gait_(declare_parameter("data_file", std::string("")),
              declare_parameter("data_column", std::string("RkneeAngZ25")),
              declare_parameter("stride_time", 0.742)),
        assist_ratio_(declare_parameter("assist_ratio", 0.0)) {
    torque_pub_ = create_publisher<std_msgs::msg::Float64>("knee/human_torque", 10);
    state_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "knee/state", 10,
        [this](const sensor_msgs::msg::JointState & msg) { on_state(msg); });
    RCLCPP_INFO(get_logger(), "runner started: muscles supply %.0f%% of the needed torque",
                100.0 * (1.0 - assist_ratio_));
  }

private:
  void on_state(const sensor_msgs::msg::JointState & msg) {
    const double t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    if (start_t_ < 0.0) {
      start_t_ = t;
      next_log_ = std::floor(t) + 1.0;
    }
    // This torque is held for the next 10 ms, so aim at the middle of that window.
    const double tm = t + 0.005;
    const double needed = leg_.torque_needed(gait_.angle_at(tm), gait_.velocity_at(tm),
                                             gait_.acceleration_at(tm));
    const double muscle = (1.0 - assist_ratio_) * needed;

    std_msgs::msg::Float64 out;
    out.data = muscle;
    torque_pub_->publish(out);

    if (t - start_t_ >= 2.0) {
      peak_ = std::max(peak_, std::abs(muscle));
      sum_sq_ += muscle * muscle;
      ++samples_;
    }
    if (t >= next_log_) {
      next_log_ += 1.0;
      if (samples_ > 0) {
        RCLCPP_INFO(get_logger(), "t = %.0f s  muscle torque: peak %.1f Nm, RMS %.1f Nm",
                    t, peak_, std::sqrt(sum_sq_ / samples_));
      }
    }
  }

  exo_sim::KneePlant leg_;  // used only as a model, to compute the torque needed
  exo_sim::GaitTrajectory gait_;
  const double assist_ratio_;
  double peak_ = 0.0;
  double sum_sq_ = 0.0;
  long samples_ = 0;
  double next_log_ = 1.0;
  double start_t_ = -1.0;  // time of the first knee state this node received

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr torque_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr state_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<RunnerNode>());
  rclcpp::shutdown();
  return 0;
}
