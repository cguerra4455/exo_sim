// gz_knee_node: connects the Gazebo leg to the rest of the system, so Gazebo can
// stand in for knee_node without changing the runner or the controller.
//  - Gazebo's knee joint state (bridged to /gz/joint_states, every 1 ms of sim time)
//    is forwarded as /knee/state every 10 ms of sim time, like knee_node does.
//  - The exo torque (/knee/torque) and muscle torque (/knee/human_torque) are added
//    and sent to Gazebo (/gz/knee_cmd), which applies the sum to the knee joint.
#include <algorithm>
#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "std_msgs/msg/float64.hpp"

class GzKneeNode : public rclcpp::Node {
public:
  GzKneeNode() : Node("gz_knee") {
    state_pub_ = create_publisher<sensor_msgs::msg::JointState>("knee/state", 10);
    angle_pub_ = create_publisher<std_msgs::msg::Float64>("knee/angle", 10);
    cmd_pub_ = create_publisher<std_msgs::msg::Float64>("gz/knee_cmd", 10);

    gz_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "gz/joint_states", 10,
        [this](const sensor_msgs::msg::JointState & msg) { on_gz_state(msg); });
    exo_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/torque", 10,
        [this](const std_msgs::msg::Float64 & msg) { exo_torque_ = msg.data; send_torque(); });
    human_sub_ = create_subscription<std_msgs::msg::Float64>(
        "knee/human_torque", 10,
        [this](const std_msgs::msg::Float64 & msg) { human_torque_ = msg.data; send_torque(); });
    RCLCPP_INFO(get_logger(), "gz_knee started, waiting for Gazebo on /gz/joint_states");
  }

private:
  void send_torque() {
    std_msgs::msg::Float64 cmd;
    cmd.data = exo_torque_ + human_torque_;
    cmd_pub_->publish(cmd);
  }

  void on_gz_state(const sensor_msgs::msg::JointState & msg) {
    const auto it = std::find(msg.name.begin(), msg.name.end(), "knee");
    if (it == msg.name.end()) return;
    const std::size_t i = static_cast<std::size_t>(it - msg.name.begin());
    if (i >= msg.position.size()) return;

    // Forward one state every 10 ms of simulated time.
    const double t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9;
    if (t + 0.5 < last_t_ && !warned_) {
      warned_ = true;
      RCLCPP_WARN(get_logger(), "simulated time jumped back from %.3f to %.3f s: is a second "
                  "Gazebo running? Close all Gazebo windows and relaunch.", last_t_, t);
    }
    last_t_ = std::max(last_t_, t);
    if (t + 1e-6 < next_publish_) return;
    next_publish_ = std::floor(t / 0.01 + 0.5) * 0.01 + 0.01;
    if (!started_) {
      started_ = true;
      RCLCPP_INFO(get_logger(), "receiving Gazebo knee state (sim time %.3f s)", t);
    }

    sensor_msgs::msg::JointState state;
    state.header.stamp = msg.header.stamp;  // Gazebo's simulated time
    state.name = {"knee"};
    state.position = {msg.position[i]};
    state.velocity = {i < msg.velocity.size() ? msg.velocity[i] : 0.0};
    state.effort = {exo_torque_ + human_torque_};
    state_pub_->publish(state);

    std_msgs::msg::Float64 angle;
    angle.data = msg.position[i];
    angle_pub_->publish(angle);
  }

  double exo_torque_ = 0.0;
  double human_torque_ = 0.0;
  double next_publish_ = 0.0;
  bool started_ = false;
  double last_t_ = 0.0;
  bool warned_ = false;

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr angle_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr gz_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr exo_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr human_sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GzKneeNode>());
  rclcpp::shutdown();
  return 0;
}
