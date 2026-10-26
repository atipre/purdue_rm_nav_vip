// SPDX-License-Identifier: Apache-2.0
// Read-only evaluation branch: never publishes TF, poses or commands to Nav2.
#include <cerrno>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <map>
#include <memory>
#include <system_error>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "prm_sentry_interfaces/localization_metrics.hpp"

class LocalizationErrorRecorder : public rclcpp::Node
{
public:
  LocalizationErrorRecorder() : Node("localization_error_recorder")
  {
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::invalid_argument("Localization evaluation is simulation-only");
    }
    mode_ = declare_parameter<std::string>("localization_mode", "amcl");
    if (mode_ != "amcl" && mode_ != "ground_truth") {throw std::invalid_argument("Unknown localization mode");}
    const auto directory = std::filesystem::path(declare_parameter<std::string>("output_directory", "results"));
    if (directory.empty()) {throw std::invalid_argument("Empty evaluation output directory");}
    std::filesystem::create_directories(directory);
    const auto id = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count();
    path_ = directory/ ("localization_"+mode_+"_"+std::to_string(id)+".csv");
    csv_.reset(std::fopen(path_.c_str(), "wx"));  // Exclusive create; never overwrite evidence.
    if (!csv_) {throw std::system_error(errno, std::generic_category(), "Cannot create evaluation CSV");}
    std::fprintf(csv_.get(), "epoch,simulation_seconds,gt_x,gt_y,gt_z,gt_yaw,estimated_x,estimated_y,estimated_z,estimated_yaw,xy_error_m,yaw_error_rad\n");
    std::fflush(csv_.get());
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    truth_ = create_subscription<nav_msgs::msg::Odometry>("/sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr msg) {receive(msg);});
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this]() {record_ready();});
    diagnostics_ = create_wall_timer(std::chrono::seconds(5), [this]() {
      RCLCPP_INFO(get_logger(), "Evaluation: %zu matched / %zu requested, %zu dropped, %zu pending",
        stats_.count, requested_, dropped_, pending_.size());
    });
    RCLCPP_INFO(get_logger(), "Read-only map/base_link vs world/base_link evaluation CSV: %s", path_.c_str());
  }
  ~LocalizationErrorRecorder() override
  {
    try {save_summary();}
    catch (const std::exception & e) {RCLCPP_ERROR(get_logger(), "Could not save evaluation summary: %s", e.what());}
  }
private:
  using File = std::unique_ptr<FILE, int (*)(FILE *)>;
  void receive(nav_msgs::msg::Odometry::ConstSharedPtr msg)
  {
    if (msg->header.frame_id != "world" || msg->child_frame_id != "base_link") {
      ++invalid_; return;
    }
    const auto now = get_clock()->now().nanoseconds();
    if (now < last_clock_) {
      dropped_ += pending_.size(); pending_.clear(); last_requested_ = 0; ++epoch_;
      RCLCPP_WARN(get_logger(), "Clock moved backward: new CSV epoch; restart is recommended");
    }
    last_clock_ = now;
    const auto stamp = rclcpp::Time(msg->header.stamp).nanoseconds();
    if (stamp <= 0 || stamp < last_requested_+100000000LL) {return;}  // Up to 10 Hz sim.
    ++requested_; last_requested_ = stamp;
    if (now-stamp > 1000000000LL || stamp-now > 100000000LL) {++dropped_; return;}
    try {prm_sentry::pose_transform(msg->pose.pose);}
    catch (const std::exception &) {++invalid_; ++dropped_; return;}
    pending_[stamp] = msg;
    while (pending_.size() > 100) {pending_.erase(pending_.begin()); ++dropped_;}
  }
  void record_ready()
  {
    while (!pending_.empty()) {
      const auto stamp = pending_.begin()->first;
      const auto & physical = pending_.begin()->second->pose.pose;
      if (get_clock()->now().nanoseconds()-stamp > 1000000000LL) {
        pending_.erase(pending_.begin()); ++dropped_; continue;
      }
      geometry_msgs::msg::Pose estimate;
      try {
        // An exact requested time, not TimePointZero/latest. TF may interpolate
        // internally, but extrapolation is never substituted for missing data.
        estimate = prm_sentry::timed_estimate(*buffer_, stamp);
      } catch (const tf2::TransformException &) {return;}  // Give late TF up to 1 sim second.
      try {
        const auto error = prm_sentry::planar_error(physical, estimate);
        const double truth_yaw = tf2::getYaw(prm_sentry::pose_transform(physical).getRotation());
        const double estimated_yaw = tf2::getYaw(prm_sentry::pose_transform(estimate).getRotation());
        if (std::fprintf(csv_.get(), "%zu,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f,%.9f\n",
            epoch_, stamp*1e-9, physical.position.x, physical.position.y, physical.position.z, truth_yaw,
            estimate.position.x, estimate.position.y, estimate.position.z, estimated_yaw, error.xy, error.yaw) < 0) {
          throw std::runtime_error("Evaluation CSV write failed");
        }
        stats_.add(error);
        if (stats_.count%10 == 0 && std::fflush(csv_.get()) != 0) {throw std::runtime_error("Evaluation flush failed");}
      } catch (const std::invalid_argument &) {++invalid_; ++dropped_;}
      pending_.erase(pending_.begin());
    }
  }
  void save_summary()
  {
    if (!csv_) {return;}
    if (std::fflush(csv_.get()) != 0) {throw std::runtime_error("Final evaluation flush failed");}
    auto summary = path_; summary.replace_extension(".json");
    File file(std::fopen(summary.c_str(), "wx"), &std::fclose);
    if (!file) {throw std::system_error(errno, std::generic_category(), "Cannot create evaluation summary");}
    std::fprintf(file.get(), "{\n  \"localization\": \"%s\",\n  \"requested_samples\": %zu,\n  \"matched_samples\": %zu,\n  \"dropped_samples\": %zu,\n  \"pending_samples\": %zu,\n  \"invalid_messages\": %zu,\n  \"clock_epochs\": %zu,\n  \"method\": \"map->base_link TF at physical world/base_link timestamp; XY and wrapped yaw\",\n  \"collisions\": null,\n", mode_.c_str(), requested_, stats_.count, dropped_, pending_.size(), invalid_, epoch_+1);
    if (stats_.count) {
      std::fprintf(file.get(), "  \"rms_xy_error_m\": %.9f,\n  \"max_xy_error_m\": %.9f,\n  \"rms_yaw_error_rad\": %.9f,\n  \"max_yaw_error_rad\": %.9f\n", stats_.rms_xy(), stats_.max_xy, stats_.rms_yaw(), stats_.max_yaw);
    } else {
      std::fprintf(file.get(), "  \"rms_xy_error_m\": null,\n  \"max_xy_error_m\": null,\n  \"rms_yaw_error_rad\": null,\n  \"max_yaw_error_rad\": null\n");
    }
    std::fprintf(file.get(), "}\n");
    RCLCPP_INFO(get_logger(), "Saved evaluation summary: %s", summary.c_str());
  }
  std::string mode_;
  std::filesystem::path path_;
  File csv_{nullptr, &std::fclose};
  prm_sentry::ErrorStatistics stats_;
  std::size_t requested_{0}, dropped_{0}, invalid_{0}, epoch_{0};
  int64_t last_clock_{0}, last_requested_{0};
  std::map<int64_t, nav_msgs::msg::Odometry::ConstSharedPtr> pending_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_;
  rclcpp::TimerBase::SharedPtr timer_, diagnostics_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<LocalizationErrorRecorder>());}
  catch (const std::exception & e) {
    RCLCPP_ERROR(rclcpp::get_logger("localization_error_recorder"), "%s", e.what());
    rclcpp::shutdown(); return 1;
  }
  rclcpp::shutdown(); return 0;
}
