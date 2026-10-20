// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace prm_sentry
{
// vx, vy, vz, wx, wy, wz at base_link origin, expressed in base_link.
using Command = std::array<double, 6>;
class CommandPolicy
{
public:
  CommandPolicy(double max_v, double max_w, double timeout, bool holonomic = false)
  : max_v_(max_v), max_w_(max_w), timeout_(timeout), holonomic_(holonomic)
  {
    for (double x : {max_v, max_w, timeout}) {
      if (!std::isfinite(x) || x <= 0) {throw std::invalid_argument("limits must be finite and positive");}
    }
  }
  bool receive(Command command, double steady_seconds)
  {
    clear();  // Invalid traffic stops rather than retaining a preceding command.
    for (double x : command) {if (!std::isfinite(x)) {return false;}}
    for (auto i : {2, 3, 4}) {if (std::abs(command[i]) > 1e-6) {return false;}}
    if (!holonomic_ && std::abs(command[1]) > 1e-6) {return false;}
    if (!std::isfinite(steady_seconds)) {return false;}
    // Scale before hypot to avoid overflow even for finite DBL_MAX inputs.
    const double largest = std::max(std::abs(command[0]), std::abs(command[1]));
    const double norm = largest == 0 ? 0 : std::hypot(command[0]/largest, command[1]/largest);
    const double scale = largest == 0 ? 1 : std::min(1.0, (max_v_/largest)/norm);
    command_ = {command[0]*scale, holonomic_ ? command[1]*scale : 0, 0, 0, 0,
      std::clamp(command[5], -max_w_, max_w_)};
    received_ = steady_seconds;
    valid_ = true;
    return true;
  }
  Command sample(double steady_seconds) const
  {
    const double age = steady_seconds - received_;
    if (!valid_ || !std::isfinite(age) || age < 0 || age >= timeout_) {return {};}
    return command_;
  }
  void clear() {valid_ = false; command_ = {};}
private:
  double max_v_, max_w_, timeout_, received_{0};
  bool valid_{false};
  bool holonomic_;
  Command command_{};
};
}  // namespace prm_sentry
