// SPDX-License-Identifier: Apache-2.0
// Evaluation ONLY. Maze map XY equals world XY; no truth is sent back to Nav2.
#include <chrono>
#include <cstdio>
#include <deque>
#include <filesystem>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include "prm_sentry_evaluation/path_metrics.hpp"

class TrajectoryRecorder : public rclcpp::Node
{
public:
  TrajectoryRecorder() : Node("trajectory_recorder")
  {
    if (!get_parameter("use_sim_time").as_bool()) {throw std::invalid_argument("Simulation-only recorder");}
    const auto directory = declare_parameter<std::string>("output_directory", "results");
    if (directory.empty()) {throw std::invalid_argument("Empty output directory");}
    std::filesystem::create_directories(directory);
    auto id = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count();
    path_ = std::filesystem::path(directory)/("trajectory_"+std::to_string(id));
    csv_.reset(std::fopen((path_.string()+".csv").c_str(), "wx"));
    if (!csv_) {throw std::runtime_error("Cannot exclusively create trajectory CSV");}
    std::fputs("epoch,simulation_seconds,x,y,yaw,speed_mps,path_stamp_seconds,path_distance_m\n", csv_.get());
    std::fflush(csv_.get());
    plans_sub_ = create_subscription<nav_msgs::msg::Path>("/plan", rclcpp::QoS(10),
      [this](nav_msgs::msg::Path::ConstSharedPtr m) {
        if (m->header.frame_id != "map" || m->poses.empty()) {++invalid_; return;}
        Plan plan; plan.stamp = rclcpp::Time(m->header.stamp).nanoseconds();
        if (plan.stamp <= 0) {++invalid_; return;}
        for (const auto & p : m->poses) {
          if (!std::isfinite(p.pose.position.x) || !std::isfinite(p.pose.position.y)) {++invalid_; return;}
          plan.points.push_back({p.pose.position.x, p.pose.position.y});
        }
        plans_.push_back(std::move(plan));
        while (plans_.size() > 256) {plans_.pop_front();}
      });
    truth_ = create_subscription<nav_msgs::msg::Odometry>("/sim/ground_truth", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {sample(*m);});
    RCLCPP_INFO(get_logger(), "Read-only trajectory CSV: %s.csv", path_.c_str());
  }
  ~TrajectoryRecorder() override
  {
    if (!csv_) {return;}
    const bool good = std::fflush(csv_.get()) == 0 && !std::ferror(csv_.get());
    File file(std::fopen((path_.string()+".json").c_str(), "wx"), &std::fclose);
    if (!file) {return;}
    std::fprintf(file.get(), "{\n  \"method\": \"XY distance to newest received causal map polyline, max age 5 sim s; map=world in maze\",\n  \"samples\": %zu,\n  \"path_samples\": %zu,\n  \"moving_path_samples\": %zu,\n  \"invalid_messages\": %zu,\n  \"clock_epochs\": %zu,\n  \"file_ok\": %s,\n", samples_, all_.count, moving_.count, invalid_, epoch_+1, good ? "true" : "false");
    if (good && epoch_ == 0 && moving_.count) {
      std::fprintf(file.get(), "  \"moving_path_rms_m\": %.9f,\n  \"moving_path_max_m\": %.9f\n", moving_.rms(), moving_.maximum);
    } else {std::fputs("  \"moving_path_rms_m\": null,\n  \"moving_path_max_m\": null\n", file.get());}
    std::fputs("}\n", file.get());
  }
private:
  using File = std::unique_ptr<FILE, int (*)(FILE *)>;
  struct Plan {int64_t stamp; std::vector<prm_sentry_evaluation::Point> points;};
  void sample(const nav_msgs::msg::Odometry & m)
  {
    if (m.header.frame_id != "world" || m.child_frame_id != "base_link") {++invalid_; return;}
    const auto stamp = rclcpp::Time(m.header.stamp).nanoseconds();
    const auto clock = get_clock()->now().nanoseconds();
    if (clock < last_clock_) {++epoch_; last_sample_ = 0; last_pose_stamp_ = 0; plans_.clear();}
    last_clock_ = clock;
    if (stamp <= 0 || stamp-last_sample_ < 100000000) {return;}
    if (clock-stamp > 1000000000 || stamp-clock > 100000000) {++invalid_; return;}
    const auto & p = m.pose.pose.position; const auto & q = m.pose.pose.orientation;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(q.x) || !std::isfinite(q.y) ||
      !std::isfinite(q.z) || !std::isfinite(q.w) || std::abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > .001) {++invalid_; return;}
    const double speed = last_pose_stamp_ > 0 && stamp > last_pose_stamp_ ?
      std::hypot(p.x-last_x_, p.y-last_y_)/((stamp-last_pose_stamp_)*1e-9) : NAN;
    last_x_ = p.x; last_y_ = p.y; last_pose_stamp_ = stamp; last_sample_ = stamp; ++samples_;
    const double yaw = std::atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z));
    const Plan * selected = nullptr;
    for (const auto & plan : plans_) {
      if (plan.stamp <= stamp && stamp-plan.stamp <= 5000000000LL && (!selected || plan.stamp >= selected->stamp)) {selected = &plan;}
    }
    std::fprintf(csv_.get(), "%zu,%.9f,%.9f,%.9f,%.9f,", epoch_, stamp*1e-9, p.x, p.y, yaw);
    if (std::isfinite(speed)) {std::fprintf(csv_.get(), "%.9f,", speed);} else {std::fputs(",", csv_.get());}
    if (selected) {
      const double error = prm_sentry_evaluation::path_distance({p.x, p.y}, selected->points);
      all_.add(error); if (std::isfinite(speed) && speed > .02) {moving_.add(error);}
      std::fprintf(csv_.get(), "%.9f,%.9f\n", selected->stamp*1e-9, error);
    } else {std::fputs(",\n", csv_.get());}
    if (std::ferror(csv_.get()) || std::fflush(csv_.get()) != 0) {throw std::runtime_error("Trajectory write failed");}
  }
  std::filesystem::path path_;
  File csv_{nullptr, &std::fclose};
  std::deque<Plan> plans_;
  prm_sentry_evaluation::ErrorSummary all_, moving_;
  size_t samples_{0}, invalid_{0}, epoch_{0};
  int64_t last_clock_{0}, last_sample_{0}, last_pose_stamp_{0};
  double last_x_{0}, last_y_{0};
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr plans_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr truth_;
};
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {rclcpp::spin(std::make_shared<TrajectoryRecorder>());}
  catch (const std::exception & e) {RCLCPP_ERROR(rclcpp::get_logger("trajectory_recorder"), "%s", e.what()); rclcpp::shutdown(); return 1;}
  rclcpp::shutdown(); return 0;
}
