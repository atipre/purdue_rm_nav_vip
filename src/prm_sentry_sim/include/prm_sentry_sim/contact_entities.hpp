// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <map>
#include <set>
#include <string>
#include <ignition/gazebo/EntityComponentManager.hh>
#include <ignition/gazebo/Util.hh>
#include <ignition/gazebo/components/Collision.hh>
#include <ignition/gazebo/components/ContactSensorData.hh>
#include <ignition/gazebo/components/ParentEntity.hh>
#include "prm_sentry_sim/contact_counter.hpp"

namespace prm_sentry_sim
{
struct ContactRegistry
{
  std::map<uint64_t, CollisionIdentity> identities;
  std::set<std::string> robot_shapes;
  bool ground_found{false};
};
inline ContactRegistry request_contact_feedback(ignition::gazebo::Entity model, const std::string & ground,
  const std::set<std::string> & supports, ignition::gazebo::EntityComponentManager & ecm)
{
  namespace gz = ignition::gazebo;
  ContactRegistry result;
  const auto prefix = gz::scopedName(model, ecm, "::", false)+"::";
  ecm.Each<gz::components::Collision>([&](const gz::Entity & entity, const gz::components::Collision *) {
    auto parent = entity;
    bool robot = false;
    while (parent != gz::kNullEntity) {
      if (parent == model) {robot = true; break;}
      const auto * p = ecm.Component<gz::components::ParentEntity>(parent);
      parent = p ? p->Data() : gz::kNullEntity;
    }
    const auto full = gz::scopedName(entity, ecm, "::", false);
    std::string relative;
    if (robot) {
      relative = full.substr(prefix.size());
      result.robot_shapes.insert(relative);
      if (!ecm.Component<gz::components::ContactSensorData>(entity)) {
        ecm.CreateComponent(entity, gz::components::ContactSensorData());
      }
    }
    const bool is_ground = full == ground;
    result.ground_found = result.ground_found || is_ground;
    result.identities.emplace(entity, CollisionIdentity{full, robot, robot && supports.count(relative) != 0, is_ground});
    return true;
  });
  return result;
}
}  // namespace prm_sentry_sim
