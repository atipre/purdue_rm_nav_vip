// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "prm_sentry_interfaces/localization_metrics.hpp"

geometry_msgs::msg::Pose pose(double x, double y, double yaw)
{
  geometry_msgs::msg::Pose p;
  p.position.x=x; p.position.y=y;
  p.orientation.z=std::sin(yaw/2); p.orientation.w=std::cos(yaw/2);
  return p;
}
TEST(LocalizationMetrics, PositionAndYawUseIndependentTruthAndWrap)
{
  const auto result=prm_sentry::planar_error(pose(1, 2, 3.1), pose(4, 6, -3.1));
  EXPECT_NEAR(result.xy, 5, 1e-12);
  EXPECT_NEAR(result.yaw, 2*std::acos(-1)-6.2, 1e-12);
}
TEST(LocalizationMetrics, EmptyMetricsAreNotZeroErrorEvidence)
{
  prm_sentry::ErrorStatistics stats;
  EXPECT_TRUE(std::isnan(stats.rms_xy()));
  EXPECT_TRUE(std::isnan(stats.rms_yaw()));
  stats.add({3, .1}); stats.add({4, .2});
  EXPECT_EQ(stats.count, 2U);
  EXPECT_NEAR(stats.rms_xy(), std::sqrt(12.5), 1e-12);
  EXPECT_NEAR(stats.rms_yaw(), std::sqrt(.025), 1e-12);
  EXPECT_DOUBLE_EQ(stats.max_xy, 4);
  EXPECT_THROW(stats.add({NAN, 0}), std::invalid_argument);
  EXPECT_EQ(stats.count, 2U);
}
TEST(LocalizationMetrics, ExactTimeLookupInterpolatesAndNeverUsesLatestOrExtrapolation)
{
  tf2::BufferCore buffer;
  geometry_msgs::msg::TransformStamped t;
  t.header.frame_id="map"; t.child_frame_id="odom";
  t.transform.rotation.w=1;
  t.header.stamp.sec=1; t.transform.translation.x=1;
  ASSERT_TRUE(buffer.setTransform(t, "test"));
  t.header.stamp.sec=2; t.transform.translation.x=3;
  ASSERT_TRUE(buffer.setTransform(t, "test"));
  t.header.frame_id="odom"; t.child_frame_id="base_footprint";
  t.transform.translation.x=0;
  ASSERT_TRUE(buffer.setTransform(t, "test", true));
  t.header.frame_id="base_footprint"; t.child_frame_id="base_link";
  t.transform.translation.z=.18;
  ASSERT_TRUE(buffer.setTransform(t, "test", true));
  const auto middle=prm_sentry::timed_estimate(buffer, 1500000000LL);
  EXPECT_NEAR(middle.position.x, 2, 1e-12);  // Latest would incorrectly be 3.
  EXPECT_NEAR(middle.position.z, .18, 1e-12);
  EXPECT_THROW(prm_sentry::timed_estimate(buffer, 0), std::invalid_argument);
  EXPECT_THROW(prm_sentry::timed_estimate(buffer, 2500000000LL), tf2::TransformException);
}
