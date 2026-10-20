// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>

namespace prm_sentry_sim
{
struct PlanarPose {double x{0}, y{0}, yaw{0};};
// Exact constant-twist SE(2) integration at base origin, body axes.
inline PlanarPose integrate(PlanarPose p, double vx, double vy, double wz, double dt)
{
  const double angle = wz*dt;
  const double a = std::abs(angle) < 1e-8 ? dt : std::sin(angle)/wz;
  const double b = std::abs(angle) < 1e-8 ? 0.5*wz*dt*dt : (1-std::cos(angle))/wz;
  const double dx = a*vx-b*vy, dy = b*vx+a*vy;
  p.x += std::cos(p.yaw)*dx-std::sin(p.yaw)*dy;
  p.y += std::sin(p.yaw)*dx+std::cos(p.yaw)*dy;
  p.yaw = std::remainder(p.yaw+angle, 2*std::acos(-1.0));
  return p;
}
struct XY {double x, y;};
inline XY world_to_body(double x, double y, double yaw)
{
  return {std::cos(yaw)*x+std::sin(yaw)*y, -std::sin(yaw)*x+std::cos(yaw)*y};
}
inline XY body_to_world(double x, double y, double yaw)
{
  return {std::cos(yaw)*x-std::sin(yaw)*y, std::sin(yaw)*x+std::cos(yaw)*y};
}
}  // namespace prm_sentry_sim
