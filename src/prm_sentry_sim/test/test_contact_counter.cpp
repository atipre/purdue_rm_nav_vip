// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include "prm_sentry_sim/contact_counter.hpp"
using namespace prm_sentry_sim;
namespace
{
const std::map<uint64_t, CollisionIdentity> registry{
  {1, {"robot::support", true, true, false}}, {2, {"robot::body", true, false, false}},
  {3, {"ground", false, false, true}}, {4, {"obstacle_ground_named", false, false, false}},
  {5, {"robot::tower", true, false, false}}, {6, {"other robot", false, false, false}}};
constexpr int64_t ms = 1000000;
}
TEST(ContactCounter, NoContactIsUnverifiedUntilNormalGroundExercisesPhysics)
{
  ContactCounter c;
  c.observe(ms, ms, {}, registry);
  EXPECT_FALSE(c.ready()); EXPECT_EQ(c.episodes, 0u);
  auto step = c.observe(2*ms, ms, {{1, 3}, {3, 1}, {1, 3}}, registry);
  EXPECT_TRUE(c.ready()); EXPECT_TRUE(step.normal_ground);
  EXPECT_EQ(c.normal_ground_steps, 1u); EXPECT_EQ(c.episodes, 0u);
}
TEST(ContactCounter, ExcludesSelfAndExternalButCountsBodyGroundAndSupportWall)
{
  ContactCounter c;
  auto s = c.observe(ms, ms, {{1, 2}, {3, 4}, {2, 3}, {1, 4}, {4, 1}, {5, 6}}, registry);
  EXPECT_TRUE(s.self); EXPECT_EQ(s.obstacles.size(), 3u);
  EXPECT_TRUE(s.new_episode); EXPECT_EQ(c.episodes, 1u);
  EXPECT_EQ(c.contact_steps, 1u); EXPECT_EQ(c.contact_ns, ms);
}
TEST(ContactCounter, SustainedAndChatteringContactsAreNotThousandsOfCollisions)
{
  ContactCounter c;
  c.observe(ms, ms, {{2, 4}}, registry);
  c.observe(2*ms, ms, {{2, 4}, {5, 4}}, registry);
  c.observe(50*ms, 48*ms, {}, registry);
  EXPECT_TRUE(c.active(50*ms));
  c.observe(99*ms, 49*ms, {{4, 2}}, registry);
  EXPECT_EQ(c.episodes, 1u); EXPECT_EQ(c.contact_ns, 51*ms);
  c.observe(199*ms, 100*ms, {{2, 4}}, registry);
  EXPECT_EQ(c.episodes, 2u);  // Exactly the declared separation boundary.
  EXPECT_FALSE(c.active(299*ms));
}
TEST(ContactCounter, InvalidIdentityLatchesMeasurementInvalid)
{
  ContactCounter c;
  c.observe(ms, ms, {{1, 3}}, registry); ASSERT_TRUE(c.ready());
  c.observe(2*ms, ms, {{2, 99}, {0, 2}, {2, 2}}, registry);
  EXPECT_EQ(c.invalid_contacts, 3u); EXPECT_FALSE(c.ready());
  c.observe(3*ms, ms, {{1, 3}}, registry); EXPECT_FALSE(c.ready());
  EXPECT_EQ(c.episodes, 0u);
}
TEST(ContactCounter, RejectsInvalidOrReorderedTimeAndSupportsExplicitNewEpoch)
{
  ContactCounter c;
  EXPECT_THROW(c.observe(0, ms, {}, registry), std::invalid_argument);
  c.observe(10*ms, ms, {{2, 4}}, registry);
  EXPECT_THROW(c.observe(9*ms, ms, {}, registry), std::invalid_argument);
  EXPECT_THROW(c.observe(10*ms, ms, {}, registry), std::invalid_argument);
  EXPECT_THROW(c.observe(11*ms, 0, {}, registry), std::invalid_argument);
  c = ContactCounter(); EXPECT_EQ(c.episodes, 0u); EXPECT_FALSE(c.ready());
  EXPECT_THROW(ContactCounter(0), std::invalid_argument);
}
TEST(ContactCounter, MissingPhysicsObservationLatchesUnhealthy)
{
  ContactCounter c;
  c.observe(ms, ms, {{1, 3}}, registry); ASSERT_TRUE(c.ready());
  c.observe(3*ms, ms, {{1, 3}}, registry);
  EXPECT_TRUE(c.fault); EXPECT_FALSE(c.ready());
}
