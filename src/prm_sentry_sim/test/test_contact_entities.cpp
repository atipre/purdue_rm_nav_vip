// SPDX-License-Identifier: Apache-2.0
#include <gtest/gtest.h>
#include <ignition/gazebo/components/Name.hh>
#include <ignition/gazebo/components/World.hh>
#include <ignition/gazebo/components/Model.hh>
#include <ignition/gazebo/components/Link.hh>
#include "prm_sentry_sim/contact_entities.hpp"
namespace
{
namespace gz = ignition::gazebo;
using namespace prm_sentry_sim;
template<class Kind>
gz::Entity entity(gz::EntityComponentManager & ecm, const std::string & name, gz::Entity parent = gz::kNullEntity)
{
  auto result = ecm.CreateEntity();
  ecm.CreateComponent(result, Kind());
  ecm.CreateComponent(result, gz::components::Name(name));
  if (parent != gz::kNullEntity) {ecm.CreateComponent(result, gz::components::ParentEntity(parent));}
  return result;
}
TEST(ContactEntities, ExactAncestryScopeAndFeedbackRequests)
{
  gz::EntityComponentManager ecm;
  const auto world = entity<gz::components::World>(ecm, "training");
  const auto robot = entity<gz::components::Model>(ecm, "provisional_sentry", world);
  const auto link = entity<gz::components::Link>(ecm, "base", robot);
  const auto body = entity<gz::components::Collision>(ecm, "shape", link);
  const auto support_link = entity<gz::components::Link>(ecm, "support", robot);
  const auto support = entity<gz::components::Collision>(ecm, "shape", support_link);
  const auto floor = entity<gz::components::Model>(ecm, "floor", world);
  const auto floor_link = entity<gz::components::Link>(ecm, "solid", floor);
  const auto ground = entity<gz::components::Collision>(ecm, "solid", floor_link);
  const auto other_robot = entity<gz::components::Model>(ecm, "provisional_sentry2", world);
  const auto other_link = entity<gz::components::Link>(ecm, "support", other_robot);
  const auto other = entity<gz::components::Collision>(ecm, "shape", other_link);
  auto r = request_contact_feedback(robot, "training::floor::solid::solid", {"support::shape"}, ecm);
  EXPECT_TRUE(r.ground_found);
  EXPECT_EQ(r.robot_shapes, (std::set<std::string>{"base::shape", "support::shape"}));
  EXPECT_EQ(r.identities.at(body).name, "training::provisional_sentry::base::shape");
  EXPECT_TRUE(r.identities.at(body).robot); EXPECT_FALSE(r.identities.at(body).support);
  EXPECT_TRUE(r.identities.at(support).support); EXPECT_TRUE(r.identities.at(ground).ground);
  EXPECT_FALSE(r.identities.at(other).robot); EXPECT_FALSE(r.identities.at(other).support);
  EXPECT_NE(ecm.Component<gz::components::ContactSensorData>(body), nullptr);
  EXPECT_NE(ecm.Component<gz::components::ContactSensorData>(support), nullptr);
  EXPECT_EQ(ecm.Component<gz::components::ContactSensorData>(ground), nullptr);
  EXPECT_EQ(ecm.Component<gz::components::ContactSensorData>(other), nullptr);
  r = request_contact_feedback(robot, "floor", {"shape"}, ecm);
  EXPECT_FALSE(r.ground_found); EXPECT_FALSE(r.identities.at(support).support);
}
}  // namespace
