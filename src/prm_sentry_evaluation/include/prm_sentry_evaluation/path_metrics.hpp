// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <vector>
namespace prm_sentry_evaluation
{
struct Point {double x, y;};
inline double path_distance(Point p, const std::vector<Point> & path)
{
  if (path.empty()) {throw std::invalid_argument("Empty reference path");}
  for (const auto q : path) {
    if (!std::isfinite(q.x) || !std::isfinite(q.y)) {throw std::invalid_argument("Nonfinite path");}
  }
  if (!std::isfinite(p.x) || !std::isfinite(p.y)) {throw std::invalid_argument("Nonfinite position");}
  double best = std::hypot(p.x-path[0].x, p.y-path[0].y);
  for (size_t i = 1; i < path.size(); ++i) {
    const auto a = path[i-1], b = path[i];
    const double dx = b.x-a.x, dy = b.y-a.y, length2 = dx*dx+dy*dy;
    const double t = length2 > 0 ? std::clamp(((p.x-a.x)*dx+(p.y-a.y)*dy)/length2, 0., 1.) : 0.;
    best = std::min(best, std::hypot(p.x-(a.x+t*dx), p.y-(a.y+t*dy)));
  }
  return best;
}
struct ErrorSummary
{
  size_t count{0}; double squared{0}, maximum{0};
  void add(double value) {
    if (!std::isfinite(value) || value < 0) {throw std::invalid_argument("Invalid distance sample");}
    ++count; squared += value*value; maximum = std::max(maximum, value);
  }
  double rms() const {return count ? std::sqrt(squared/count) : std::numeric_limits<double>::quiet_NaN();}
};
}
