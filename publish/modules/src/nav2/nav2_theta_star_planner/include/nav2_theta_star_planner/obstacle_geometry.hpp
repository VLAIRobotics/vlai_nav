// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#ifndef NAV2_THETA_STAR_PLANNER__OBSTACLE_GEOMETRY_HPP_
#define NAV2_THETA_STAR_PLANNER__OBSTACLE_GEOMETRY_HPP_

#include <array>
#include <cmath>
#include <algorithm>
#include <vector>
#include <geometry_msgs/msg/point.hpp>
#include <nav2_costmap_2d/costmap_layer.hpp>

namespace nav2_obstacle_geometry
{
struct Bounds
{
  double min_x, min_y, max_x, max_y;
  bool operator==(const Bounds & b) const {
    return min_x == b.min_x && min_y == b.min_y && max_x == b.max_x && max_y == b.max_y;
  }
  bool valid() const {
    return std::isfinite(min_x + min_y + max_x + max_y) &&
      min_x <= max_x && min_y <= max_y;
  }
  double distance(double x, double y) const {
    return std::hypot(std::max({min_x - x, 0.0, x - max_x}),
      std::max({min_y - y, 0.0, y - max_y}));
  }
};

// Called with the owning layered costmap locked. False retains the entire
// lethal cell; true supplies all the supporting geometry for that cell.
class Source
{
public:
  virtual ~Source() = default;
  virtual bool obstacleGeometry(double x, double y, std::vector<Bounds> & out) const = 0;
};

inline std::vector<geometry_msgs::msg::Point> convexHull(
  std::vector<geometry_msgs::msg::Point> points)
{
  std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {
    return a.x < b.x || (a.x == b.x && a.y < b.y);
  });
  points.erase(std::unique(points.begin(), points.end(), [](const auto & a, const auto & b) {
    return a.x == b.x && a.y == b.y;
  }), points.end());
  if (points.size() < 3) return points;
  const auto cross = [](const auto & a, const auto & b, const auto & c) {
    return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x);
  };
  std::vector<geometry_msgs::msg::Point> hull;
  for (const auto & p : points) {
    while (hull.size() >= 2 && cross(hull[hull.size() - 2], hull.back(), p) <= 0) hull.pop_back();
    hull.push_back(p);
  }
  const auto lower = hull.size();
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (hull.size() > lower && cross(hull[hull.size() - 2], hull.back(), *it) <= 0) hull.pop_back();
    hull.push_back(*it);
  }
  hull.pop_back();
  return hull;
}

inline Bounds cellBounds(const nav2_costmap_2d::Costmap2D & map, unsigned int x, unsigned int y)
{
  const double low_x = map.getOriginX() + x * map.getResolution();
  const double low_y = map.getOriginY() + y * map.getResolution();
  return {low_x, low_y, low_x + map.getResolution(), low_y + map.getResolution()};
}

inline bool resolve(
  const nav2_costmap_2d::Costmap2D & map, unsigned int x, unsigned int y,
  const std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> & layers,
  std::vector<Bounds> & out)
{
  out.clear();
  double wx, wy; map.mapToWorld(x, y, wx, wy);
  bool contributed = false;
  std::vector<Bounds> part;
  for (const auto & layer : layers) {
    const auto * grid = dynamic_cast<const nav2_costmap_2d::CostmapLayer *>(layer.get());
    if (!grid || !layer->isEnabled()) continue;
    unsigned int lx, ly;
    if (!grid->worldToMap(wx, wy, lx, ly) || grid->getCost(lx, ly) != 254) continue;
    const auto * source = dynamic_cast<const Source *>(layer.get());
    part.clear();
    if (!source || !source->obstacleGeometry(wx, wy, part) || part.empty() ||
      std::any_of(part.begin(), part.end(), [](const Bounds & b) {return !b.valid();}))
    {
      out.clear();
      return false;
    }
    out.insert(out.end(), part.begin(), part.end());
    contributed = true;
  }
  return contributed;
}

inline bool intersects(
  const std::vector<geometry_msgs::msg::Point> & polygon, const Bounds & b,
  double margin = 0.0)
{
  if (polygon.size() < 3 || !b.valid()) return true;
  const std::array<std::array<double, 2>, 4> corners{{
    {{b.min_x - margin, b.min_y - margin}}, {{b.max_x + margin, b.min_y - margin}},
    {{b.max_x + margin, b.max_y + margin}}, {{b.min_x - margin, b.max_y + margin}}}};
  const auto separated = [&](double nx, double ny) {
      double lo = INFINITY, hi = -INFINITY, box_lo = INFINITY, box_hi = -INFINITY;
      for (const auto & p : polygon) {
        if (!std::isfinite(p.x + p.y)) return false;
        const double d = p.x * nx + p.y * ny;
        lo = std::min(lo, d); hi = std::max(hi, d);
      }
      for (const auto & p : corners) {
        const double d = p[0] * nx + p[1] * ny;
        box_lo = std::min(box_lo, d); box_hi = std::max(box_hi, d);
      }
      return hi < box_lo - 1e-9 || box_hi < lo - 1e-9;
    };
  if (separated(1, 0) || separated(0, 1)) return false;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i]; const auto & next = polygon[(i + 1) % polygon.size()];
    if (separated(a.y - next.y, next.x - a.x)) return false;
  }
  return true;
}

inline bool footprintClear(
  const nav2_costmap_2d::Costmap2D & map,
  const std::vector<geometry_msgs::msg::Point> & footprint,
  const std::vector<std::vector<Bounds>> * geometry = nullptr,
  const std::vector<unsigned char> * start_unknown = nullptr, bool allow_unknown = false)
{
  if (footprint.size() < 3) return false;
  unsigned int x0 = map.getSizeInCellsX(), y0 = map.getSizeInCellsY(), x1 = 0, y1 = 0;
  for (const auto & p : footprint) {
    unsigned int x, y;
    if (!std::isfinite(p.x + p.y) || !map.worldToMap(p.x, p.y, x, y)) return false;
    x0 = std::min(x0, x); y0 = std::min(y0, y); x1 = std::max(x1, x); y1 = std::max(y1, y);
  }
  x0 = x0 ? x0 - 1 : 0; y0 = y0 ? y0 - 1 : 0;
  x1 = std::min(x1 + 1, map.getSizeInCellsX() - 1);
  y1 = std::min(y1 + 1, map.getSizeInCellsY() - 1);
  for (unsigned int y = y0; y <= y1; ++y) {
    for (unsigned int x = x0; x <= x1; ++x) {
      const auto cost = map.getCost(x, y);
      const auto index = static_cast<std::size_t>(y) * map.getSizeInCellsX() + x;
      if (cost != 254 && cost != 255) continue;
      if (cost == 255 && (allow_unknown ||
        (start_unknown && index < start_unknown->size() && (*start_unknown)[index]))) continue;
      if (cost == 254 && geometry && index < geometry->size() && !(*geometry)[index].empty()) {
        for (const auto & b : (*geometry)[index]) if (intersects(footprint, b)) return false;
      } else if (intersects(footprint, cellBounds(map, x, y))) return false;
    }
  }
  return true;
}

inline std::vector<geometry_msgs::msg::Point> orientedFootprint(
  const std::vector<geometry_msgs::msg::Point> & footprint, double x, double y, double theta)
{
  auto result = footprint;
  for (auto & p : result) {
    const double px = p.x;
    p.x = x + std::cos(theta) * px - std::sin(theta) * p.y;
    p.y = y + std::sin(theta) * px + std::cos(theta) * p.y;
  }
  return result;
}
}  // namespace nav2_obstacle_geometry
#endif
