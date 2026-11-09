// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <optional>
#include <random>
#include <stdexcept>
#include <sensor_msgs/msg/laser_scan.hpp>
namespace prm_sentry_sim
{
class ScanStress
{
public:
  ScanStress(uint32_t seed, double sigma, double drop) : rng_(seed), sigma_(sigma), drop_(drop)
  {
    if (!std::isfinite(sigma) || sigma < 0 || sigma > .5 || !std::isfinite(drop) || drop < 0 || drop > .9) {
      throw std::invalid_argument("Invalid synthetic scan stress settings");
    }
  }
  std::optional<sensor_msgs::msg::LaserScan> apply(const sensor_msgs::msg::LaserScan & input)
  {
    if (std::bernoulli_distribution(drop_)(rng_)) {return std::nullopt;}
    if (!std::isfinite(input.range_min) || !std::isfinite(input.range_max) || input.range_max <= input.range_min) {
      throw std::invalid_argument("Invalid scan bounds");
    }
    auto output = input;
    if (sigma_ > 0) {
      std::normal_distribution<double> noise(0, sigma_);
      for (auto & range : output.ranges) {
        if (std::isfinite(range) && range >= input.range_min && range <= input.range_max) {
          range = std::clamp(static_cast<float>(range+noise(rng_)), input.range_min, input.range_max);
        }
      }
    }
    return output;  // Preserve acquisition stamps, frame, angle/rate metadata and nonreturns.
  }
private:
  std::mt19937 rng_;
  double sigma_, drop_;
};
}
