// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include "nav2_theta_star_planner/obstacle_geometry.hpp"

namespace geo = nav2_obstacle_geometry;

class GeometryLayer : public nav2_costmap_2d::CostmapLayer, public geo::Source
{
public:
  GeometryLayer() {resizeMap(10, 10, 0.05, 0, 0); enabled_ = true;}
  bool isClearable() override {return false;}
  void reset() override {}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override {}
  bool obstacleGeometry(double, double, std::vector<geo::Bounds> & out) const override {
    out = support; return available;
  }
  std::vector<geo::Bounds> support;
  bool available{true};
};

TEST(ObstacleGeometry, CompleteEvidenceRefinesButMissingEvidenceRetainsWholeCell)
{
  nav2_costmap_2d::Costmap2D map(10, 10, .05, 0, 0, 0);
  auto layer = std::make_shared<GeometryLayer>();
  layer->setCost(1, 1, 254); map.setCost(1, 1, 254);
  layer->support = {{.09, .05, .10, .10}};
  std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> layers{layer};
  std::vector<geo::Bounds> bounds;
  ASSERT_TRUE(geo::resolve(map, 1, 1, layers, bounds));
  std::vector<geometry_msgs::msg::Point> polygon(4);
  polygon[0].x = .02; polygon[0].y = .02;
  polygon[1].x = .07; polygon[1].y = .02;
  polygon[2].x = .07; polygon[2].y = .12;
  polygon[3].x = .02; polygon[3].y = .12;
  EXPECT_TRUE(geo::intersects(polygon, geo::cellBounds(map, 1, 1)));
  EXPECT_FALSE(geo::intersects(polygon, bounds.front()));
  layer->available = false;
  EXPECT_FALSE(geo::resolve(map, 1, 1, layers, bounds));
  EXPECT_TRUE(bounds.empty());
}

TEST(ObstacleGeometry, AnotherUnresolvedLethalLayerCannotBeOverridden)
{
  nav2_costmap_2d::Costmap2D map(10, 10, .05, 0, 0, 0);
  map.setCost(1, 1, 254);
  auto a = std::make_shared<GeometryLayer>(), b = std::make_shared<GeometryLayer>();
  a->setCost(1, 1, 254); b->setCost(1, 1, 254);
  a->support = {{.09, .05, .10, .10}}; b->available = false;
  std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> layers{a, b};
  std::vector<geo::Bounds> bounds;
  EXPECT_FALSE(geo::resolve(map, 1, 1, layers, bounds));
}

TEST(ObstacleGeometry, HullAndUnknownRemainConservative)
{
  std::vector<geometry_msgs::msg::Point> points(5);
  points[1].x = 1; points[2].x = 1; points[2].y = 1; points[3].y = 1;
  points[4].x = .5; points[4].y = .5;
  const auto hull = geo::convexHull(points);
  ASSERT_EQ(hull.size(), 4U);
  EXPECT_TRUE(geo::intersects(hull, {.4, .4, .6, .6}));
  nav2_costmap_2d::Costmap2D map(20, 20, .1, -.5, -.5, 0);
  map.setCost(10, 10, 255);
  EXPECT_FALSE(geo::footprintClear(map, hull));
}
