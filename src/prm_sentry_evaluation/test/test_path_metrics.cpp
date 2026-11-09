// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "prm_sentry_evaluation/path_metrics.hpp"
using namespace prm_sentry_evaluation;
TEST(PathMetrics, SegmentProjectionNotNearestVertex)
{
  EXPECT_DOUBLE_EQ(path_distance({5, 2}, {{0, 0}, {10, 0}}), 2);
  EXPECT_NEAR(path_distance({-1, 1}, {{0, 0}, {10, 0}}), std::sqrt(2.), 1e-12);
  EXPECT_DOUBLE_EQ(path_distance({2, 1}, {{0, 0}, {0, 0}, {0, 3}, {4, 3}}), 2);
  EXPECT_DOUBLE_EQ(path_distance({3, 4}, {{0, 0}}), 5);
}
TEST(PathMetrics, MissingAndInvalidSamplesAreNotZero)
{
  EXPECT_THROW(path_distance({0, 0}, {}), std::invalid_argument);
  EXPECT_THROW(path_distance({NAN, 0}, {{0, 0}}), std::invalid_argument);
  EXPECT_THROW(path_distance({0, 0}, {{NAN, 0}}), std::invalid_argument);
  ErrorSummary stats; EXPECT_TRUE(std::isnan(stats.rms()));
  stats.add(3); stats.add(4); EXPECT_NEAR(stats.rms(), std::sqrt(12.5), 1e-12);
  EXPECT_THROW(stats.add(NAN), std::invalid_argument);
}
