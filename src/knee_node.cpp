// knee_node: the simulated knee on its own.
// Listens for torque on /knee/torque and publishes the angle on /knee/angle.
// Units: radians, radians per second, N*m.
#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/knee_plant.hpp"

using namespace std::chrono_literals;

class KneeNode : public rclcpp::Node {
public:
  KneeNode()
      : Node("knee"),
        knee_(declare_parameter("inertia", 0.5),
              declare_parameter("damping", 0.8),
              declare_parameter("gravity_torque", 0.0)) {
    RCLCPP_INFO(get_logger(), "inertia = %.4f kg*m^2  damping = %.3f Nm*s/rad  gravity torque = %.3f Nm",
                get_parameter("inertia").as_double(), get_parameter("damping").as_double(),
                get_parameter("gravity_torque").as_double());
    angle_pub_ = create_publisher<std_msgs::msg::Float64>("knee/angle", 10);

    // A subscription runs this lambda every time a torque message arrives.
    // It just remembers the latest torque; the timer below uses it.
    torque_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/torque", 10,
        [this](const std_msgs::msg::Float64 & msg) { torque_ = msg.data; });

    timer_ = create_wall_timer(10ms, [this]() { on_timer(); });
    RCLCPP_INFO(get_logger(), "knee started");
  }

private:
  void on_timer() {
    // 10 ms of physics in 1 ms steps, holding the latest torque constant.
    for (int k = 0; k < 10; ++k) {
      knee_.step(torque_, dt_);
    }
    std_msgs::msg::Float64 msg;
    msg.data = knee_.angle();
    angle_pub_->publish(msg);
  }

  exo_sim::KneePlant knee_;
  const double dt_ = 0.001;
  double torque_ = 0.0;  // no torque until the controller sends one

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr angle_pub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr torque_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<KneeNode>());
  rclcpp::shutdown();
  return 0;
}
