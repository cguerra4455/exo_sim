// controller_node: the PID controller on its own.
// Listens for the knee angle on /knee/angle and answers with a torque on
// /knee/torque. It never sees the knee's physics, only the measured angle.
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/pid_controller.hpp"

class ControllerNode : public rclcpp::Node {
public:
  // declare_parameter("kp", 100.0) means: "this node has a setting called kp.
  // Use the value given at launch, or 100.0 if none was given."
  ControllerNode()
      : Node("controller"),
        pid_(declare_parameter("kp", 100.0),
             declare_parameter("ki", 20.0),
             declare_parameter("kd", 10.0)) {
    pid_.set_output_limit(declare_parameter("torque_limit", 300.0));
    RCLCPP_INFO(get_logger(), "gains kp = %.1f  ki = %.1f  kd = %.1f  torque limit = %.1f",
                get_parameter("kp").as_double(), get_parameter("ki").as_double(),
                get_parameter("kd").as_double(), get_parameter("torque_limit").as_double());

    torque_pub_ = create_publisher<std_msgs::msg::Float64>("knee/torque", 10);
    target_pub_ = create_publisher<std_msgs::msg::Float64>("knee/target", 10);

    // No timer here: the controller runs once per angle message it receives.
    angle_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/angle", 10,
        [this](const std_msgs::msg::Float64 & msg) { on_angle(msg.data); });
    RCLCPP_INFO(get_logger(), "controller started, waiting for /knee/angle");
  }

private:
  static double target_at(double t) {
    const double pi = 3.14159265358979323846;
    const double freq_hz = 0.5;
    return 30.0 - 30.0 * std::cos(2.0 * pi * freq_hz * t);
  }

  void on_angle(double angle) {
    ++count_;
    const double t = count_ * dt_;  // each angle message is 10 ms of sim time
    const double target = target_at(t);
    const double torque = pid_.update(target, angle, dt_);

    publish(torque_pub_, torque);
    publish(target_pub_, target);

    if (t >= 1.0) {  // same RMS rule as hello_node: skip the first second
      sum_sq_error_ += (target - angle) * (target - angle);
      ++samples_;
    }
    if (count_ % 100 == 0) {  // once per simulated second
      const double rms = samples_ > 0 ? std::sqrt(sum_sq_error_ / samples_) : 0.0;
      RCLCPP_INFO(get_logger(), "t = %.0f s  angle = %.2f  target = %.2f  RMS error = %.2f deg",
                  t, angle, target, rms);
    }
  }

  static void publish(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & pub,
                      double value) {
    std_msgs::msg::Float64 msg;
    msg.data = value;
    pub->publish(msg);
  }

  exo_sim::PidController pid_;
  const double dt_ = 0.01;  // the controller runs at 100 Hz
  long count_ = 0;
  double sum_sq_error_ = 0.0;
  long samples_ = 0;

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr torque_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr angle_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ControllerNode>());
  rclcpp::shutdown();
  return 0;
}
