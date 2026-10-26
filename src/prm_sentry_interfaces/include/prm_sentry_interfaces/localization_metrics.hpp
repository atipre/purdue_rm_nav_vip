// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <chrono>
#include <cstdint>
#include <tf2/utils.h>
#include <tf2/buffer_core.h>
#include "prm_sentry_interfaces/ground_truth.hpp"

namespace prm_sentry
{
inline geometry_msgs::msg::Pose timed_estimate(const tf2::BufferCore & buffer, int64_t stamp_ns)
{
  if (stamp_ns <= 0) {throw std::invalid_argument("Evaluation needs a nonzero exact timestamp");}
  const auto transform = buffer.lookupTransform("map", "base_link", tf2::TimePoint(std::chrono::nanoseconds(stamp_ns)));
  geometry_msgs::msg::Pose result;
  result.position.x=transform.transform.translation.x;
  result.position.y=transform.transform.translation.y;
  result.position.z=transform.transform.translation.z;
  result.orientation=transform.transform.rotation;
  return result;
}
struct PlanarError {double xy; double yaw;};
inline PlanarError planar_error(const geometry_msgs::msg::Pose & truth,
  const geometry_msgs::msg::Pose & estimate)
{
  const auto a = pose_transform(truth), b = pose_transform(estimate);
  const double angle = tf2::getYaw(b.getRotation())-tf2::getYaw(a.getRotation());
  return {std::hypot(b.getOrigin().x()-a.getOrigin().x(), b.getOrigin().y()-a.getOrigin().y()),
    std::abs(std::atan2(std::sin(angle), std::cos(angle)))};
}
struct ErrorStatistics
{
  std::size_t count{0};
  double xy_squared_sum{0}, yaw_squared_sum{0}, max_xy{0}, max_yaw{0};
  void add(PlanarError error)
  {
    if (!std::isfinite(error.xy) || !std::isfinite(error.yaw) || error.xy < 0 || error.yaw < 0) {
      throw std::invalid_argument("Invalid localization error");
    }
    ++count; xy_squared_sum += error.xy*error.xy; yaw_squared_sum += error.yaw*error.yaw;
    max_xy = std::max(max_xy, error.xy); max_yaw = std::max(max_yaw, error.yaw);
  }
  double rms_xy() const {return count ? std::sqrt(xy_squared_sum/count) : NAN;}
  double rms_yaw() const {return count ? std::sqrt(yaw_squared_sum/count) : NAN;}
};
}  // namespace prm_sentry
