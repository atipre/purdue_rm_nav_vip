// SPDX-License-Identifier: Apache-2.0
#include <map>
#include <memory>
#include <iterator>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "prm_sentry_interfaces/ground_truth.hpp"

class GroundTruthCorrection : public rclcpp::Node
{
public:
  GroundTruthCorrection() : Node("ground_truth_correction")
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("Ground-truth correction is simulation-only");
    }
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    // Match stamps exactly or interpolate bracketing odom samples. Publisher
    // phases can differ; never compose latest poses from different times.
    odom_ = create_subscription<nav_msgs::msg::Odometry>("/sim/odom", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {receive(msg, false);});
    truth_ = create_subscription<nav_msgs::msg::Odometry>("/sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {receive(msg, true);});
    diagnostics_ = create_wall_timer(std::chrono::seconds(2), [this]() {
      if (last_pair_steady_ == std::chrono::steady_clock::time_point{} ||
        std::chrono::steady_clock::now()-last_pair_steady_ > std::chrono::seconds(1)) {
        RCLCPP_WARN(get_logger(), "No fresh timestamp-aligned GT/odom pair; map->odom is not being refreshed");
      }
    });
  }
private:
  void receive(nav_msgs::msg::Odometry::ConstSharedPtr msg, bool truth)
  {
    if (msg->header.frame_id != (truth ? "world" : "odom") || msg->child_frame_id != "base_link") {
      RCLCPP_WARN(get_logger(), "Rejecting unexpected ground-truth/odom frames"); return;
    }
    const auto now = get_clock()->now().nanoseconds();
    if (now < last_clock_) {gt_buffer_.clear(); odom_buffer_.clear(); last_published_=0;}
    last_clock_ = now;
    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (stamp <= last_published_ || now-stamp > 500000000LL || stamp-now > 100000000LL) {return;}
    auto & own = truth ? gt_buffer_ : odom_buffer_;
    own[stamp] = msg;
    while (own.size() > 100) {own.erase(own.begin());}
    publish_ready();
  }
  void publish_ready()
  {
    while (!gt_buffer_.empty() && !odom_buffer_.empty()) {
      const auto gt = gt_buffer_.begin()->second;
      const auto stamp = gt_buffer_.begin()->first;
      const auto upper = odom_buffer_.lower_bound(stamp);
      if (upper == odom_buffer_.end()) {return;}  // Wait for a future bracket.
      if (upper->first != stamp && upper == odom_buffer_.begin()) {
        gt_buffer_.erase(gt_buffer_.begin()); continue;  // No past bracket.
      }
      try {
        auto odom_pose = upper->second->pose.pose;
        if (upper->first != stamp) {
          const auto lower = std::prev(upper);
          const auto gap = upper->first-lower->first;
          if (gap > 50000000LL) {gt_buffer_.erase(gt_buffer_.begin()); continue;}
          odom_pose = prm_sentry::interpolate_pose(lower->second->pose.pose, odom_pose,
            static_cast<double>(stamp-lower->first)/gap);
        }
        geometry_msgs::msg::TransformStamped transform;
        transform.header.stamp = gt->header.stamp;
        transform.header.frame_id = "map"; transform.child_frame_id = "odom";
        // Map coordinates equal maze world coordinates. Preserve physical base Z.
        transform.transform = tf2::toMsg(prm_sentry::global_correction(gt->pose.pose, odom_pose));
        broadcaster_->sendTransform(transform);
        last_pair_steady_ = std::chrono::steady_clock::now();
        last_published_ = stamp;
        // Keep the most recent past odom sample as a bracket for the next GT.
        auto keep = odom_buffer_.upper_bound(stamp);
        if (keep != odom_buffer_.begin()) {--keep; odom_buffer_.erase(odom_buffer_.begin(), keep);}
      } catch (const std::exception & e) {
        RCLCPP_WARN(get_logger(), "Rejecting pose pair: %s", e.what());
      }
      gt_buffer_.erase(gt_buffer_.begin());
    }
  }
  std::map<int64_t, nav_msgs::msg::Odometry::ConstSharedPtr> gt_buffer_, odom_buffer_;
  int64_t last_clock_{0};
  int64_t last_published_{0};
  std::chrono::steady_clock::time_point last_pair_steady_{};
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_, truth_;
  rclcpp::TimerBase::SharedPtr diagnostics_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<GroundTruthCorrection>());}
  catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("ground_truth_correction"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
