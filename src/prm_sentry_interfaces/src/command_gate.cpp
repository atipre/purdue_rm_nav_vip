// SPDX-License-Identifier: Apache-2.0
#include <chrono>
#include <csignal>
#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include "prm_sentry_interfaces/command_policy.hpp"

namespace
{
volatile std::sig_atomic_t stop_requested = 0;
void signal_stop(int) {stop_requested = 1;}
double steady_seconds()
{
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
}

class CommandGate : public rclcpp::Node
{
public:
  CommandGate() : Node("command_gate")
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    const auto max_v = declare_parameter("max_linear_speed", 0.5, descriptor);
    const auto max_w = declare_parameter("max_angular_speed", 1.0, descriptor);
    const auto timeout = declare_parameter("command_timeout", 0.3, descriptor);
    const auto drive = declare_parameter<std::string>("drive_model", "omni", descriptor);
    if (drive != "omni" && drive != "differential") {
      throw std::invalid_argument("drive_model must be omni or differential");
    }
    policy_ = std::make_unique<prm_sentry::CommandPolicy>(max_v, max_w, timeout, drive == "omni");
    publisher_ = create_publisher<geometry_msgs::msg::Twist>("/sim/chassis/cmd_vel", 1);
    subscription_ = create_subscription<geometry_msgs::msg::Twist>(
      "command", rclcpp::QoS(1), [this](geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!policy_->receive({m->linear.x, m->linear.y, m->linear.z,
            m->angular.x, m->angular.y, m->angular.z}, steady_seconds())) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
            "Rejected nonfinite or unsupported axes for selected drive_model");
        }
      });
    // Deliberately steady/wall time: watchdog still expires if simulation is paused.
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() {publish();});
  }
  void stop() {timer_->cancel(); policy_->clear(); publish();}
private:
  void publish()
  {
    const auto c = policy_->sample(steady_seconds());
    geometry_msgs::msg::Twist m;
    m.linear.x = c[0]; m.linear.y = c[1]; m.angular.z = c[5];
    publisher_->publish(m);
  }
  std::unique_ptr<prm_sentry::CommandPolicy> policy_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr publisher_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  // Keep ROS context alive while publishing the final zero on SIGINT/SIGTERM.
  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  std::signal(SIGINT, signal_stop);
  std::signal(SIGTERM, signal_stop);
  try {
    auto node = std::make_shared<CommandGate>();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    while (!stop_requested && rclcpp::ok()) {
      executor.spin_once(std::chrono::milliseconds(20));
    }
    if (rclcpp::ok()) {
      node->stop();
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    executor.remove_node(node);
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("command_gate"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
}
