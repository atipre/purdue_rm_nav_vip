// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "prm_sentry_sim/planar.hpp"
using namespace prm_sentry_sim;
TEST(Planar, BodyAxesAtRotatedHeading)
{
  const double pi = std::acos(-1.0);
  auto p = integrate({0, 0, pi/2}, 1, 0, 0, 2);
  EXPECT_NEAR(p.x, 0, 1e-12); EXPECT_NEAR(p.y, 2, 1e-12);
  p = integrate({0, 0, pi/2}, 0, 1, 0, 2);
  EXPECT_NEAR(p.x, -2, 1e-12); EXPECT_NEAR(p.y, 0, 1e-12);
  auto body = world_to_body(0, 1, pi/2);
  EXPECT_NEAR(body.x, 1, 1e-12); EXPECT_NEAR(body.y, 0, 1e-12);
  auto world = body_to_world(body.x, body.y, pi/2);
  EXPECT_NEAR(world.x, 0, 1e-12); EXPECT_NEAR(world.y, 1, 1e-12);
}
TEST(Planar, CircularAndCombinedTwist)
{
  const double pi = std::acos(-1.0);
  auto p = integrate({}, 1, 0, 1, pi/2);
  EXPECT_NEAR(p.x, 1, 1e-12); EXPECT_NEAR(p.y, 1, 1e-12);
  auto split = PlanarPose{};
  for (int i=0; i<100; ++i) {split=integrate(split, .3, -.2, -.7, .01);}
  auto whole=integrate({}, .3, -.2, -.7, 1);
  EXPECT_NEAR(split.x, whole.x, 1e-12); EXPECT_NEAR(split.y, whole.y, 1e-12);
  EXPECT_NEAR(split.yaw, whole.yaw, 1e-12);
  auto tiny=integrate({}, .3, .2, 1e-12, 1);
  EXPECT_NEAR(tiny.x, .3, 1e-10); EXPECT_NEAR(tiny.y, .2, 1e-10);
}
