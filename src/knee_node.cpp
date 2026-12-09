// knee_node: the simulated knee on its own.
// Adds up the torques it receives (the exo on /knee/torque, the runner's
// muscles on /knee/human_torque) and publishes the knee's state.
// Units: radians, radians per second, N*m.
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/knee_plant.hpp"

using namespace std::chrono_literals;

const double kDegToRad = 3.14159265358979323846 / 180.0;

class KneeNode : public rclcpp::Node {
public:
  KneeNode()
      : Node("knee"),
        knee_(declare_parameter("inertia", 0.5),
              declare_parameter("damping", 0.8),
              declare_parameter("gravity_torque", 0.0)) {
    const double min_deg = declare_parameter("joint_min_deg", 0.0);
    const double max_deg = declare_parameter("joint_max_deg", 140.0);
    knee_.set_joint_limits(min_deg * kDegToRad, max_deg * kDegToRad);
    RCLCPP_INFO(get_logger(), "joint stops at %.0f and %.0f deg", min_deg, max_deg);
    RCLCPP_INFO(get_logger(), "inertia = %.4f kg*m^2  damping = %.3f Nm*s/rad  gravity torque = %.3f Nm",
                get_parameter("inertia").as_double(), get_parameter("damping").as_double(),
                get_parameter("gravity_torque").as_double());

    // /knee/state carries the simulated time with the angle and velocity, so every
    // node agrees on "when" a measurement was taken, even if it joined late.
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("knee/state", 10);
    angle_pub_ = create_publisher<std_msgs::msg::Float64>("knee/angle", 10);  // handy for plotting

    exo_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/torque", 10,
        [this](const std_msgs::msg::Float64 & msg) { exo_torque_ = msg.data; });
    human_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/human_torque", 10,
        [this](const std_msgs::msg::Float64 & msg) { human_torque_ = msg.data; });

    timer_ = create_wall_timer(10ms, [this]() { on_timer(); });
    RCLCPP_INFO(get_logger(), "knee started");
  }

private:
  void on_timer() {
    // 10 ms of physics in 1 ms steps, holding the latest torques constant.
    const double torque = exo_torque_ + human_torque_;
    for (int k = 0; k < 10; ++k) {
      knee_.step(torque, 0.001);
      ++step_;
    }

    sensor_msgs::msg::JointState state;
    state.header.stamp.sec = static_cast<int32_t>(step_ / 1000);  // simulated time,
    state.header.stamp.nanosec = static_cast<uint32_t>((step_ % 1000) * 1000000);  // exact
    state.name = {"knee"};
    state.position = {knee_.angle()};
    state.velocity = {knee_.velocity()};
    state.effort = {torque};
    state_pub_->publish(state);

    std_msgs::msg::Float64 angle;
    angle.data = knee_.angle();
    angle_pub_->publish(angle);
  }

  exo_sim::KneePlant knee_;
  long step_ = 0;  // how many 1 ms physics steps have run
  double exo_torque_ = 0.0;
  double human_torque_ = 0.0;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr angle_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr exo_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr human_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KneeNode>());
  rclcpp::shutdown();
  return 0;
}
