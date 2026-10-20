// SPDX-License-Identifier: Apache-2.0
#include <limits>
#include <gtest/gtest.h>
#include "prm_sentry_interfaces/ground_truth.hpp"

geometry_msgs::msg::Pose make_pose(double x, double y, double z, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x=x; p.position.y=y; p.position.z=z;
  p.orientation.z=std::sin(yaw/2); p.orientation.w=std::cos(yaw/2);
  return p;
}
TEST(GroundTruth, DoesNotDoubleMotion)
{
  auto truth=make_pose(4, 2, .18, .6), odom=make_pose(4, 2, 0, .6);
  auto correction=prm_sentry::global_correction(truth, odom);
  EXPECT_NEAR(correction.getOrigin().x(), 0, 1e-12);
  EXPECT_NEAR(correction.getOrigin().z(), .18, 1e-12);
  auto result=correction*prm_sentry::pose_transform(odom);
  EXPECT_NEAR(result.getOrigin().x(), 4, 1e-12);
}
TEST(GroundTruth, RotatedDisplacedAndDriftingOdometry)
{
  auto truth=make_pose(-3, 5, .18, 1.2), odom=make_pose(7, -2, 0, -.8);
  auto result=prm_sentry::global_correction(truth, odom)*prm_sentry::pose_transform(odom);
  auto expected=prm_sentry::pose_transform(truth);
  EXPECT_NEAR((result.getOrigin()-expected.getOrigin()).length(), 0, 1e-10);
  EXPECT_NEAR(result.getRotation().angleShortestPath(expected.getRotation()), 0, 1e-7);
}
TEST(GroundTruth, RejectsInvalidPose)
{
  geometry_msgs::msg::Pose p;
  p.orientation.w=0;  // ROS's default Quaternion is the valid identity, not zero.
  EXPECT_THROW(prm_sentry::pose_transform(p), std::invalid_argument);
  p.orientation.w=2;
  EXPECT_THROW(prm_sentry::pose_transform(p), std::invalid_argument);
  p.orientation.w=1; p.position.x=std::numeric_limits<double>::infinity();
  EXPECT_THROW(prm_sentry::pose_transform(p), std::invalid_argument);
}
TEST(GroundTruth, InterpolationHandlesYawWrapWithoutExtrapolation)
{
  const auto a=make_pose(0, -2, 0, 3.0), b=make_pose(2, 2, .2, -3.0);
  const auto middle=prm_sentry::interpolate_pose(a, b, .5);
  EXPECT_NEAR(middle.position.x, 1, 1e-12);
  EXPECT_NEAR(middle.position.y, 0, 1e-12);
  EXPECT_NEAR(middle.position.z, .1, 1e-12);
  EXPECT_NEAR(std::abs(middle.orientation.z), 1, 1e-10);
  EXPECT_THROW(prm_sentry::interpolate_pose(a, b, 1.01), std::invalid_argument);
  EXPECT_THROW(prm_sentry::interpolate_pose(a, b, -.1), std::invalid_argument);
}
