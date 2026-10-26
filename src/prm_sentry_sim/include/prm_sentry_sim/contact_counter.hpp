// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cstdint>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace prm_sentry_sim
{
using ContactPair = std::pair<uint64_t, uint64_t>;
struct CollisionIdentity
{
  std::string name;
  bool robot{false}, support{false}, ground{false};
};
struct ContactObservation
{
  std::set<ContactPair> obstacles;
  bool normal_ground{false}, self{false}, new_episode{false};
};

// Counts robot-wide episodes, not manifold points, impulses or unique impacts.
// A new episode needs >=100 ms since the last obstacle-contact physics step.
// Contact duration includes only actual contact steps, not this debounce tail.
class ContactCounter
{
public:
  explicit ContactCounter(int64_t separation_ns = 100000000) : separation_ns_(separation_ns)
  {
    if (separation_ns <= 0) {throw std::invalid_argument("Contact separation must be positive");}
  }
  ContactObservation observe(int64_t stamp, int64_t dt,
    const std::vector<ContactPair> & contacts, const std::map<uint64_t, CollisionIdentity> & identities)
  {
    if (stamp <= 0 || dt <= 0 || (last_step_ns >= 0 && stamp <= last_step_ns)) {
      throw std::invalid_argument("Contact observations require increasing positive simulation time");
    }
    if (last_step_ns >= 0 && stamp-last_step_ns != dt) {fault = true;}
    last_step_ns = stamp; ++observed_steps;
    ContactObservation result;
    std::set<ContactPair> unique;
    for (auto pair : contacts) {
      if (pair.second < pair.first) {std::swap(pair.first, pair.second);}
      if (!unique.insert(pair).second) {continue;}
      const auto a = identities.find(pair.first), b = identities.find(pair.second);
      if (!pair.first || pair.first == pair.second || a == identities.end() || b == identities.end()) {
        ++invalid_contacts; continue;
      }
      const auto & x = a->second; const auto & y = b->second;
      if (x.robot && y.robot) {result.self = true; continue;}
      if (!x.robot && !y.robot) {continue;}
      const auto & robot = x.robot ? x : y;
      const auto & other = x.robot ? y : x;
      if (robot.support && other.ground) {result.normal_ground = true; continue;}
      result.obstacles.insert(pair);  // Includes body/tower against the floor.
    }
    if (result.normal_ground) {ground_seen = true; ++normal_ground_steps;}
    if (result.self) {++self_steps;}
    if (!result.obstacles.empty()) {
      result.new_episode = last_contact_ns < 0 || stamp-last_contact_ns >= separation_ns_;
      if (result.new_episode) {++episodes;}
      if (first_contact_ns < 0) {first_contact_ns = stamp;}
      last_contact_ns = stamp; ++contact_steps; contact_ns += dt;
    }
    return result;
  }
  bool active(int64_t stamp) const
  {return last_contact_ns >= 0 && stamp >= last_contact_ns && stamp-last_contact_ns < separation_ns_;}
  bool ready() const {return observed_steps > 0 && ground_seen && invalid_contacts == 0 && !fault;}
  int64_t separation_ns() const {return separation_ns_;}
  uint64_t episodes{0}, observed_steps{0}, contact_steps{0}, normal_ground_steps{0}, self_steps{0};
  uint64_t invalid_contacts{0};
  int64_t contact_ns{0}, last_step_ns{-1}, first_contact_ns{-1}, last_contact_ns{-1};
  bool ground_seen{false}, fault{false};
private:
  int64_t separation_ns_;
};
}  // namespace prm_sentry_sim
