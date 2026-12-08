// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <set>
#include <stdexcept>
#include <string>
#include <sdf/Element.hh>

namespace prm_sentry_sim
{
struct ContactShapes
{
  std::set<std::string> robot;
  std::set<std::string> supports;
};

inline ContactShapes read_contact_shapes(const sdf::Element & plugin)
{
  // GetNextElement follows the child's weak parent pointer. Keep the original
  // plugin element alive for the whole walk so repeated entries aren't lost.
  ContactShapes shapes;
  for (auto item = plugin.GetFirstElement(); item; item = item->GetNextElement()) {
    const auto & name = item->GetName();
    if (name != "robot_collision" && name != "support_collision") {
      continue;
    }
    auto & entries = name == "robot_collision" ? shapes.robot : shapes.supports;
    const auto collision = item->Get<std::string>();
    if (collision.empty() || !entries.insert(collision).second) {
      throw std::invalid_argument("Empty or duplicate " + name + " entry");
    }
  }
  if (shapes.robot.empty() || shapes.supports.empty() ||
    !std::includes(shapes.robot.begin(), shapes.robot.end(), shapes.supports.begin(), shapes.supports.end()))
  {
    throw std::invalid_argument("Ground supports must be monitored robot collisions");
  }
  return shapes;
}
}  // namespace prm_sentry_sim
