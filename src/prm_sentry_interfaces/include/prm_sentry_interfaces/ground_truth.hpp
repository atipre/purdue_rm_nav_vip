// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>
#include <stdexcept>
#include <geometry_msgs/msg/pose.hpp>
#include <tf2/LinearMath/Transform.h>

namespace prm_sentry
{
inline tf2::Transform pose_transform(const geometry_msgs::msg::Pose & p)
{
  for (double value : {p.position.x, p.position.y, p.position.z, p.orientation.x,
      p.orientation.y, p.orientation.z, p.orientation.w}) {
    if (!std::isfinite(value)) {throw std::invalid_argument("Nonfinite pose");}
  }
  tf2::Quaternion q(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w);
  if (q.length2() < 1e-12 || std::abs(q.length2()-1) > 0.01) {
    throw std::invalid_argument("Invalid pose quaternion");
  }
  q.normalize();
  return tf2::Transform(q, {p.position.x, p.position.y, p.position.z});
}
inline tf2::Transform global_correction(const geometry_msgs::msg::Pose & map_base,
  const geometry_msgs::msg::Pose & odom_base)
{
  return pose_transform(map_base)*pose_transform(odom_base).inverse();
}
inline geometry_msgs::msg::Pose interpolate_pose(const geometry_msgs::msg::Pose & a,
  const geometry_msgs::msg::Pose & b, double fraction)
{
  if (!std::isfinite(fraction) || fraction < 0 || fraction > 1) {
    throw std::invalid_argument("Interpolation must not extrapolate");
  }
  const auto first = pose_transform(a), second = pose_transform(b);
  const auto p = first.getOrigin().lerp(second.getOrigin(), fraction);
  const auto q = first.getRotation().slerp(second.getRotation(), fraction);
  geometry_msgs::msg::Pose result;
  result.position.x=p.x(); result.position.y=p.y(); result.position.z=p.z();
  result.orientation.x=q.x(); result.orientation.y=q.y();
  result.orientation.z=q.z(); result.orientation.w=q.w();
  return result;
}
}  // namespace prm_sentry
