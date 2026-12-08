// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include "teb_local_planner/safe_forward_retry.hpp"

namespace
{
using teb_local_planner::SafeForwardRetry;
dwb_critics::Footprint rectangle()
{
  dwb_critics::Footprint result;
  for (auto xy : {std::pair<double, double>{.285, .23}, {.285, -.23}, {-.285, -.23}, {-.285, .23}}) {
    geometry_msgs::msg::Point point; point.x = xy.first; point.y = xy.second;
    result.push_back(point);
  }
  return result;
}
std::vector<geometry_msgs::msg::PoseStamped> route(double x = 1.0, double y = 0.0)
{
  geometry_msgs::msg::PoseStamped end; end.pose.position.x = x; end.pose.position.y = y;
  return {geometry_msgs::msg::PoseStamped{}, end};
}
void obstacle(nav2_costmap_2d::Costmap2D & map, double x, double y, unsigned char cost)
{
  unsigned int mx, my; ASSERT_TRUE(map.worldToMap(x, y, mx, my)); map.setCost(mx, my, cost);
}

TEST(GridMotionCheck, DetectsSmallObstacleWhollyInsideFootprintButIgnoresInflation)
{
  nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
  const auto poly = rectangle();
  obstacle(map, .05, .05, 253);
  EXPECT_TRUE(teb_local_planner::footprintClear(map, poly));
  obstacle(map, .05, .05, 254);
  teb_local_planner::GridContact contact;
  EXPECT_FALSE(teb_local_planner::footprintClear(map, poly, &contact));
  EXPECT_TRUE(contact.valid); EXPECT_EQ(contact.cost, 254);
  obstacle(map, .05, .05, 255);
  EXPECT_FALSE(teb_local_planner::footprintClear(map, poly));
}

TEST(GridMotionCheck, RotationEndpointsClearButIntermediateCornerHitsThinColumn)
{
  nav2_costmap_2d::Costmap2D map(200, 200, .01, -1, -1, 0);
  obstacle(map, .34, .01, 254);
  geometry_msgs::msg::Pose2D pose;
  const auto footprint = rectangle();
  EXPECT_TRUE(teb_local_planner::footprintClear(map,
    dwb_critics::getOrientedFootprint(pose, footprint)));
  pose.theta = M_PI / 2;
  EXPECT_TRUE(teb_local_planner::footprintClear(map,
    dwb_critics::getOrientedFootprint(pose, footprint)));
  const auto steps = teb_local_planner::sweepIntervals(0, M_PI / 2, .367, .01);
  bool detected = false;
  for (unsigned int i = 1; i < steps; ++i) {
    pose.theta = (M_PI / 2) * i / steps;
    detected |= !teb_local_planner::footprintClear(map,
      dwb_critics::getOrientedFootprint(pose, footprint));
  }
  EXPECT_TRUE(detected);
}

TEST(SafeForwardRetry, NearbySideWallAllowsCheckedForwardMotion)
{
  nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
  for (double x = -.5; x < .8; x += .05) obstacle(map, x, .33, 254);
  SafeForwardRetry retry; geometry_msgs::msg::Pose2D pose;
  geometry_msgs::msg::Twist measured, previous, command;
  EXPECT_TRUE(retry.command(map, rectangle(), pose, measured, previous, route(),
    SafeForwardRetry::Clock::now(), command));
  EXPECT_DOUBLE_EQ(command.linear.x, .05); EXPECT_DOUBLE_EQ(command.angular.z, 0);
}

TEST(SafeForwardRetry, RefusesCurrentCollisionForwardObstacleUnknownAndMapBoundary)
{
  for (auto cost : {254, 255}) {
    for (double x : {0.0, .40}) {
      nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
      obstacle(map, x, .05, static_cast<unsigned char>(cost));
      SafeForwardRetry retry; geometry_msgs::msg::Pose2D pose;
      geometry_msgs::msg::Twist measured, previous, command;
      EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(),
        SafeForwardRetry::Clock::now(), command));
      EXPECT_DOUBLE_EQ(command.linear.x, 0);
    }
  }
  nav2_costmap_2d::Costmap2D map(10, 10, .05, 0, 0, 0);
  SafeForwardRetry retry; geometry_msgs::msg::Pose2D pose;
  geometry_msgs::msg::Twist measured, previous, command;
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(),
    SafeForwardRetry::Clock::now(), command));
}

TEST(SafeForwardRetry, RefusesMovingRobotTurningRobotWrongDirectionAndNearGoal)
{
  nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
  geometry_msgs::msg::Pose2D pose; geometry_msgs::msg::Twist measured, previous, command;
  SafeForwardRetry retry; const auto now = SafeForwardRetry::Clock::now();
  measured.linear.x = .1;
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
  measured = {}; measured.angular.z = .1;
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
  measured = {}; previous.linear.x = .3;
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
  previous = {};
  for (const auto & path : {route(0, 1), route(-1, 0), route(.2, 0)}) {
    EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, path, now, command));
  }
}

TEST(SafeForwardRetry, EnforcesTimeAndDistanceBudgetsUntilReset)
{
  nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
  geometry_msgs::msg::Pose2D pose; geometry_msgs::msg::Twist measured, previous, command;
  SafeForwardRetry retry; const auto now = SafeForwardRetry::Clock::now();
  ASSERT_TRUE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(),
    now + std::chrono::seconds(2), command));
  retry.reset();
  ASSERT_TRUE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
  pose.x = .11;
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(), now, command));
}
}  // namespace

TEST(SafeForwardRetry, RetainsExistingClearanceInsteadOfSqueezingPastSideObstacle)
{
  nav2_costmap_2d::Costmap2D map(80, 80, .05, -2, -2, 0);
  obstacle(map, 0, .28, 254);
  geometry_msgs::msg::Pose2D pose;
  geometry_msgs::msg::Twist measured, previous, command;
  SafeForwardRetry retry;
  EXPECT_TRUE(teb_local_planner::footprintClear(map, rectangle()));
  EXPECT_FALSE(retry.command(map, rectangle(), pose, measured, previous, route(),
    SafeForwardRetry::Clock::now(), command));
}

class MeasuredGeometryLayer : public nav2_costmap_2d::CostmapLayer,
  public nav2_obstacle_geometry::Source
{
public:
  MeasuredGeometryLayer(double x, double y) {resizeMap(120, 120, .05, x, y); enabled_ = true;}
  bool isClearable() override {return false;}
  void reset() override {}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(nav2_costmap_2d::Costmap2D &, int, int, int, int) override {}
  bool obstacleGeometry(double, double, std::vector<nav2_obstacle_geometry::Bounds> & out) const override {
    ++calls; out = support; return fresh;
  }
  mutable unsigned int calls{0};
  std::vector<nav2_obstacle_geometry::Bounds> support;
  bool fresh{true};
};

TEST(GridMotionCheck, GeometryCacheIsLimitedToOneLockedSnapshot)
{
  nav2_costmap_2d::Costmap2D map(120,120,.05,-3.,-3.,0);
  auto layer=std::make_shared<MeasuredGeometryLayer>(-3.,-3.);
  unsigned int x,y; ASSERT_TRUE(map.worldToMap(.05,.05,x,y));
  map.setCost(x,y,254); layer->setCost(x,y,254);
  layer->support={{.045,.045,.055,.055}};
  std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> layers{layer};
  teb_local_planner::GeometryCheckCache cache;
  for(int i=0;i<20;++i) EXPECT_FALSE(teb_local_planner::footprintClear(
    map,rectangle(),nullptr,0.,&layers,&cache));
  EXPECT_EQ(layer->calls,1U);
  cache.clear(); layer->fresh=false;
  EXPECT_FALSE(teb_local_planner::footprintClear(map,rectangle(),nullptr,0.,&layers,&cache));
  EXPECT_EQ(layer->calls,2U); // stale geometry falls back to the whole lethal cell
  map.setCost(x,y,255); cache.clear();
  EXPECT_FALSE(teb_local_planner::footprintClear(map,rectangle(),nullptr,0.,&layers,&cache));
}

TEST(GridMotionCheck, LoggedSideContactsClearOnlyWithCompleteSubcellEvidence)
{
  for (bool left : {false, true}) {
    const double ox = left ? -1.55 : -11.85, oy = left ? -4.2 : -9.1;
    nav2_costmap_2d::Costmap2D map(120, 120, .05, ox, oy, 0);
    auto layer = std::make_shared<MeasuredGeometryLayer>(ox, oy);
    const double wx = left ? 1.175 : -8.625, wy = left ? -1.425 : -5.925;
    unsigned int mx, my;
    ASSERT_TRUE(map.worldToMap(wx, wy, mx, my));
    map.setCost(mx, my, 254); layer->setCost(mx, my, 254);
    layer->support = {{wx - .005, wy - .005, wx + .005, wy + .005}};
    std::vector<std::shared_ptr<nav2_costmap_2d::Layer>> layers{layer};
    geometry_msgs::msg::Pose2D pose;
    pose.x = left ? 1.432 : -8.895;
    pose.y = left ? -1.211 : -6.108;
    pose.theta = left ? 1.507 : 2.847;
    auto body = rectangle();
    for (auto & p : body) {p.x *= .28 / .285; p.y *= .225 / .23;}
    auto polygon = dwb_critics::getOrientedFootprint(pose, body);
    EXPECT_FALSE(teb_local_planner::footprintClear(map, polygon));
    EXPECT_TRUE(teb_local_planner::footprintClear(map, polygon, nullptr, 0., &layers));
    layer->fresh = false;
    EXPECT_FALSE(teb_local_planner::footprintClear(map, polygon, nullptr, 0., &layers));
    layer->fresh = true;
    const double sign = left ? 1. : -1.;
    pose.x -= sign * std::sin(pose.theta) * .04;
    pose.y += sign * std::cos(pose.theta) * .04;
    polygon = dwb_critics::getOrientedFootprint(pose, body);
    EXPECT_FALSE(teb_local_planner::footprintClear(map, polygon, nullptr, 0., &layers));
  }
}
