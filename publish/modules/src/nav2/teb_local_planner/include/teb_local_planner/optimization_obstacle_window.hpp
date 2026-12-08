// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#ifndef TEB_LOCAL_PLANNER__OPTIMIZATION_OBSTACLE_WINDOW_HPP_
#define TEB_LOCAL_PLANNER__OPTIMIZATION_OBSTACLE_WINDOW_HPP_
#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Core>
namespace teb_local_planner { namespace detail {
inline double segmentDistanceSquared(
  const Eigen::Vector2d & p, const Eigen::Vector2d & a, const Eigen::Vector2d & b)
{
  const Eigen::Vector2d d = b - a;
  const double length = d.squaredNorm();
  const double t = length > 1e-12 ? std::clamp((p - a).dot(d) / length, 0.0, 1.0) : 0.0;
  return (p - a - t * d).squaredNorm();
}

// This selects soft optimization inputs only. The full costmap remains the
// authority for trajectory feasibility and the independent chassis guard.
inline bool keepOptimizationCell(
  const Eigen::Vector2d & center, double resolution, double radius,
  const Eigen::Vector2d & robot, const std::vector<Eigen::Vector2d> & reference,
  const std::vector<Eigen::Vector2d> & previous)
{
  if (radius <= 0.0) return true;
  const double bound = radius + resolution * std::sqrt(0.5);
  const double bound_squared = bound * bound;
  if ((center - robot).squaredNorm() <= bound_squared) return true;
  const auto near = [&](const auto & line) {
      if (line.size() == 1 && (center - line.front()).squaredNorm() <= bound_squared) return true;
      for (std::size_t i = 1; i < line.size(); ++i) {
        if (segmentDistanceSquared(center, line[i - 1], line[i]) <= bound_squared) return true;
      }
      return false;
    };
  return near(reference) || near(previous);
}
}}  // namespace teb_local_planner::detail
#endif
