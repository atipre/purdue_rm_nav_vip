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
