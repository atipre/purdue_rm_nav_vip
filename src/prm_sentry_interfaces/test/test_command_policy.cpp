// SPDX-License-Identifier: Apache-2.0
#include <limits>
#include <gtest/gtest.h>
#include "prm_sentry_interfaces/command_policy.hpp"
using prm_sentry::Command;
using prm_sentry::CommandPolicy;

TEST(CommandPolicy, SignsLimitsAndTimeout)
{
  CommandPolicy p(0.5, 1.0, 0.3);
  EXPECT_EQ(p.sample(0), Command{});
  ASSERT_TRUE(p.receive({-2, 0, 0, 0, 0, 3}, 10));
  EXPECT_EQ(p.sample(10.1), (Command{-0.5, 0, 0, 0, 0, 1}));
  EXPECT_EQ(p.sample(10.31), Command{});
  ASSERT_TRUE(p.receive({0.2, 0, 0, 0, 0, -0.4}, 11));
  EXPECT_DOUBLE_EQ(p.sample(11)[5], -0.4);
  EXPECT_EQ(p.sample(10), Command{});
  p.clear();
  EXPECT_EQ(p.sample(11), Command{});
}
TEST(CommandPolicy, InvalidCommandsInvalidateOldMotion)
{
  CommandPolicy p(1, 1, 0.3);
  for (int axis = 0; axis < 6; ++axis) {
    ASSERT_TRUE(p.receive({1, 0, 0, 0, 0, 0}, 1));
    Command bad{};
    bad[axis] = std::numeric_limits<double>::quiet_NaN();
    EXPECT_FALSE(p.receive(bad, 1));
    EXPECT_EQ(p.sample(1), Command{});
  }
  for (int axis : {1, 2, 3, 4}) {
    Command bad{}; bad[axis] = 0.1;
    EXPECT_FALSE(p.receive(bad, 1));
  }
}
TEST(CommandPolicy, RejectInvalidLimits)
{
  EXPECT_THROW(CommandPolicy(0, 1, 1), std::invalid_argument);
  EXPECT_THROW(CommandPolicy(1, -1, 1), std::invalid_argument);
  EXPECT_THROW(CommandPolicy(1, 1, std::numeric_limits<double>::infinity()), std::invalid_argument);
}

TEST(CommandPolicy, OmniDirectionAndRadialSaturation)
{
  CommandPolicy p(0.5, 1.0, 0.3, true);
  ASSERT_TRUE(p.receive({0, -0.2, 0, 0, 0, 0.4}, 1));
  EXPECT_DOUBLE_EQ(p.sample(1)[1], -0.2);
  ASSERT_TRUE(p.receive({3, 4, 0, 0, 0, -2}, 1));
  EXPECT_NEAR(p.sample(1)[0], 0.3, 1e-12);
  EXPECT_NEAR(p.sample(1)[1], 0.4, 1e-12);
  EXPECT_DOUBLE_EQ(p.sample(1)[5], -1);
  EXPECT_EQ(p.sample(1.31), Command{});
  ASSERT_TRUE(p.receive({std::numeric_limits<double>::max(),
    std::numeric_limits<double>::max(), 0, 0, 0, 0}, 2));
  EXPECT_NEAR(std::hypot(p.sample(2)[0], p.sample(2)[1]), 0.5, 1e-12);
  for (int axis : {2, 3, 4}) {
    Command bad{}; bad[axis] = 0.1;
    EXPECT_FALSE(p.receive(bad, 2));
    EXPECT_EQ(p.sample(2), Command{});
  }
  ASSERT_TRUE(p.receive({0.2, 0.1, 0, 0, 0, 0}, 3));
  p.clear();
  EXPECT_EQ(p.sample(3), Command{});
}
