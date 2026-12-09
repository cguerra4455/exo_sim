// knee_sim_node: runs the PID + knee simulation as a ROS 2 node and
// publishes the knee angle, target and torque on topics.
#include <chrono>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

#include "exo_sim/knee_plant.hpp"
#include "exo_sim/pid_controller.hpp"

using namespace std::chrono_literals;  // lets us write 10ms

class KneeSimNode : public rclcpp::Node {
public:
  KneeSimNode()
      : Node("knee_sim"), knee_(0.5, 0.8), pid_(100.0, 20.0, 10.0) {
    pid_.set_output_limit(300.0);

    // A publisher sends messages on a named topic. 10 = queue size.
    angle_pub_ = create_publisher<std_msgs::msg::Float64>("knee/angle", 10);
    target_pub_ = create_publisher<std_msgs::msg::Float64>("knee/target", 10);
    torque_pub_ = create_publisher<std_msgs::msg::Float64>("knee/torque", 10);

    // Call on_timer() every 10 ms (100 times per second).
    timer_ = create_wall_timer(10ms, [this]() { on_timer(); });
    RCLCPP_INFO(get_logger(), "knee_sim started");
  }

private:
  // Same target as hello_node: a 0 to 60 degree swing every 2 seconds.
  static double target_at(double t) {
    const double pi = 3.14159265358979323846;
    const double freq_hz = 0.5;
    return 30.0 - 30.0 * std::cos(2.0 * pi * freq_hz * t);
  }

  void on_timer() {
    // Physics still runs at 1 kHz: 10 small steps of 1 ms per 10 ms tick.
    double target = 0.0;
    double torque = 0.0;
    for (int k = 0; k < 10; ++k) {
      const double t = step_ * dt_;
      target = target_at(t);
      torque = pid_.update(target, knee_.angle(), dt_);
      knee_.step(torque, dt_);
      ++step_;
    }

    publish(angle_pub_, knee_.angle());
    publish(target_pub_, target);
    publish(torque_pub_, torque);

    // Print a status line once per simulated second.
    if (step_ % 1000 == 0) {
      RCLCPP_INFO(get_logger(), "t = %.0f s  angle = %.2f deg  target = %.2f deg",
                  step_ * dt_, knee_.angle(), target);
    }
  }

  static void publish(const rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr & pub,
                      double value) {
    std_msgs::msg::Float64 msg;
    msg.data = value;
    pub->publish(msg);
  }

  exo_sim::KneePlant knee_;
  exo_sim::PidController pid_;
  const double dt_ = 0.001;
  long step_ = 0;  // how many 1 ms steps have run

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr angle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr target_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr torque_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);                       // start ROS 2
  rclcpp::spin(std::make_shared<KneeSimNode>());  // run until Ctrl+C
  rclcpp::shutdown();
  return 0;
}
