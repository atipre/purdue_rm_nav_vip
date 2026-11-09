// SPDX-License-Identifier: Apache-2.0
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include "prm_sentry_sim/scan_stress.hpp"
class ScanStressNode : public rclcpp::Node
{
public:
  ScanStressNode() : Node("synthetic_scan_stress")
  {
    if (!get_parameter("use_sim_time").as_bool()) {throw std::invalid_argument("Scan stress is simulation-only");}
    const auto seed = declare_parameter<int64_t>("seed", 1);
    if (seed < 0 || seed >= (1LL<<31)) {throw std::invalid_argument("Invalid stress seed");}
    stress_ = std::make_unique<prm_sentry_sim::ScanStress>(seed,
      declare_parameter<double>("range_stddev", 0.), declare_parameter<double>("scan_drop_probability", 0.));
    publisher_ = create_publisher<sensor_msgs::msg::LaserScan>("/sim/scan_nav", rclcpp::SensorDataQoS());
    subscription_ = create_subscription<sensor_msgs::msg::LaserScan>("/sim/scan", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::LaserScan::ConstSharedPtr msg) {
        try {auto output = stress_->apply(*msg); if (output) {publisher_->publish(*output);}}
        catch (const std::exception & e) {RCLCPP_ERROR(get_logger(), "%s", e.what());}
      });
    RCLCPP_WARN(get_logger(), "SYNTHETIC scan stress enabled; not calibrated sensor fidelity; seed=%ld", seed);
  }
private:
  std::unique_ptr<prm_sentry_sim::ScanStress> stress_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
};
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<ScanStressNode>());}
  catch (const std::exception & e) {RCLCPP_ERROR(rclcpp::get_logger("scan_stress"), "%s", e.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}
