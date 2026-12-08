// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#ifndef TEB_LOCAL_PLANNER__GRID_MOTION_CHECK_HPP_
#define TEB_LOCAL_PLANNER__GRID_MOTION_CHECK_HPP_

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <unordered_map>
#include <vector>
#include <dwb_critics/obstacle_footprint.hpp>
#include <nav2_costmap_2d/costmap_2d.hpp>
#include <nav2_theta_star_planner/obstacle_geometry.hpp>

namespace teb_local_planner
{
using GeometryCheckCache = std::unordered_map<std::size_t,
  std::vector<nav2_obstacle_geometry::Bounds>>;
struct GridContact
{
  bool valid{false};
  unsigned int x{0}, y{0};
  unsigned char cost{0};
  bool precise{false};
};

// The robot footprint is convex. Test complete occupied cell rectangles,
// including cells wholly inside the footprint, without treating inflation as geometry.
inline bool cellIntersectsFootprint(
  const dwb_critics::Footprint & polygon, double x, double y, double half)
{
  const std::array<std::array<double, 2>, 4> cell{{
    {{x - half, y - half}}, {{x + half, y - half}},
    {{x + half, y + half}}, {{x - half, y + half}}}};
  const auto separated = [&](double nx, double ny) {
      double low = INFINITY, high = -INFINITY;
      for (const auto & p : polygon) {
        const double dot = p.x * nx + p.y * ny;
        low = std::min(low, dot); high = std::max(high, dot);
      }
      double cell_low = INFINITY, cell_high = -INFINITY;
      for (const auto & p : cell) {
        const double dot = p[0] * nx + p[1] * ny;
        cell_low = std::min(cell_low, dot); cell_high = std::max(cell_high, dot);
      }
      return high < cell_low - 1e-9 || cell_high < low - 1e-9;
    };
  if (separated(1, 0) || separated(0, 1)) return false;
  for (std::size_t i = 0; i < polygon.size(); ++i) {
    const auto & a = polygon[i]; const auto & b = polygon[(i + 1) % polygon.size()];
    if (separated(a.y - b.y, b.x - a.x)) return false;
  }
  return true;
}

inline bool footprintClear(
  const nav2_costmap_2d::Costmap2D & map, const dwb_critics::Footprint & polygon,
  GridContact * contact = nullptr, double margin = 0.0,
  const std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> * layers = nullptr,
  GeometryCheckCache * geometry_cache = nullptr)
{
  if (contact) *contact = {};
  if (polygon.size() < 3 || !(map.getResolution() > 0)) return false;
  double min_x = INFINITY, min_y = INFINITY, max_x = -INFINITY, max_y = -INFINITY;
  for (const auto & p : polygon) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y)) return false;
    min_x = std::min(min_x, p.x); max_x = std::max(max_x, p.x);
    min_y = std::min(min_y, p.y); max_y = std::max(max_y, p.y);
  }
  unsigned int x0, y0, x1, y1;
  if (!map.worldToMap(min_x - margin, min_y - margin, x0, y0) ||
    !map.worldToMap(max_x + margin, max_y + margin, x1, y1)) return false;
  // Include cells touching the lower grid boundary as well.
  x0 = x0 > 0 ? x0 - 1 : 0; y0 = y0 > 0 ? y0 - 1 : 0;
  for (unsigned int y = y0; y <= y1; ++y) {
    for (unsigned int x = x0; x <= x1; ++x) {
      const auto cost = map.getCost(x, y);
      if (cost != 254 && cost != 255) continue;
      if (cost == 254 && layers) {
        std::vector<nav2_obstacle_geometry::Bounds> local_bounds;
        const std::vector<nav2_obstacle_geometry::Bounds> * bounds = &local_bounds;
        const auto index = static_cast<std::size_t>(y) * map.getSizeInCellsX() + x;
        if (geometry_cache) {
          auto entry = geometry_cache->try_emplace(index);
          if (entry.second && !nav2_obstacle_geometry::resolve(
              map, x, y, *layers, entry.first->second)) entry.first->second.clear();
          bounds = &entry.first->second;
        } else if (!nav2_obstacle_geometry::resolve(map, x, y, *layers, local_bounds)) {
          local_bounds.clear();
        }
        if (!bounds->empty()) {
          bool collision = false;
          for (const auto & b : *bounds) {
            collision |= nav2_obstacle_geometry::intersects(polygon, b, margin);
          }
          if (collision) {
            if (contact) *contact = {true, x, y, cost, true};
            return false;
          }
          continue;
        }
      }
      double wx, wy; map.mapToWorld(x, y, wx, wy);
      if (cellIntersectsFootprint(polygon, wx, wy, map.getResolution() * 0.5 + margin)) {
        if (contact) *contact = {true, x, y, cost};
        return false;
      }
    }
  }
  return true;
}

inline unsigned int sweepIntervals(
  double translation, double rotation, double radius, double resolution)
{
  if (!(resolution > 0) || !std::isfinite(translation + rotation + radius)) return 0;
  return std::max(1U, static_cast<unsigned int>(std::ceil(
      (std::abs(translation) + std::abs(rotation) * radius) / (0.5 * resolution))));
}

class GridFootprintCritic : public dwb_critics::ObstacleFootprintCritic
{
public:
  using dwb_critics::ObstacleFootprintCritic::scorePose;
  double scorePose(
    const geometry_msgs::msg::Pose2D &,
    const dwb_critics::Footprint & oriented) override
  {
    return clear(oriented) ? 0.0 : -1.0;
  }
  void setGeometryLayers(const std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> * layers) {
    layers_ = layers;
  }
  // Only share results while the same master costmap lock is held. Never carry
  // precise geometry (including unavailable evidence) into a new control cycle.
  void beginCheck() { geometry_cache_.clear(); }
  bool clear(const dwb_critics::Footprint & oriented, GridContact * contact = nullptr) const {
    return footprintClear(*costmap_, oriented, contact, 0.0, layers_, &geometry_cache_);
  }
  double resolution() const {
    if (layers_) {
      for (const auto & layer : *layers_) {
        if (layer->isEnabled() && dynamic_cast<const nav2_obstacle_geometry::Source *>(layer.get())) {
          return std::min(0.01, costmap_->getResolution());
        }
      }
    }
    return costmap_->getResolution();
  }
private:
  const std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> * layers_{nullptr};
  mutable GeometryCheckCache geometry_cache_;
};
}  // namespace teb_local_planner
#endif  // TEB_LOCAL_PLANNER__GRID_MOTION_CHECK_HPP_
