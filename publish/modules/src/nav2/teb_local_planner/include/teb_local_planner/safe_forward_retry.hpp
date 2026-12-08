// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: BSD-3-Clause
#ifndef TEB_LOCAL_PLANNER__SAFE_FORWARD_RETRY_HPP_
#define TEB_LOCAL_PLANNER__SAFE_FORWARD_RETRY_HPP_

#include <chrono>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "teb_local_planner/grid_motion_check.hpp"

namespace teb_local_planner
{
class SafeForwardRetry
{
public:
  using Clock = std::chrono::steady_clock;
  void reset() {active_ = false;}

  bool command(
    const nav2_costmap_2d::Costmap2D & map, const dwb_critics::Footprint & footprint,
    const geometry_msgs::msg::Pose2D & pose, const geometry_msgs::msg::Twist & measured,
    const geometry_msgs::msg::Twist & previous,
    const std::vector<geometry_msgs::msg::PoseStamped> & path,
    Clock::time_point now, geometry_msgs::msg::Twist & output, double margin = 0.05)
  {
    output = geometry_msgs::msg::Twist();
    if (!std::isfinite(margin) || margin < 0.05) return false;
    if (!std::isfinite(measured.linear.x + measured.linear.y + measured.angular.z +
      previous.linear.x + previous.angular.z) ||
      measured.linear.x < -0.01 || measured.linear.x > 0.05 ||
      std::abs(measured.linear.y) > 0.02 || std::abs(measured.angular.z) > 0.05 ||
      std::abs(previous.linear.x) > 0.06 || std::abs(previous.angular.z) > 0.05 ||
      path.empty()) return false;
    if (std::hypot(path.back().pose.position.x - pose.x,
      path.back().pose.position.y - pose.y) < 0.25) return false;
    bool aligned = false;
    for (const auto & point : path) {
      const double dx = point.pose.position.x - pose.x, dy = point.pose.position.y - pose.y;
      if (std::hypot(dx, dy) < 0.20) continue;
      const double angle = std::atan2(std::sin(std::atan2(dy, dx) - pose.theta),
        std::cos(std::atan2(dy, dx) - pose.theta));
      aligned = std::abs(angle) <= 0.20;
      break;
    }
    if (!aligned) return false;
    if (active_ && (std::chrono::duration<double>(now - started_).count() >= 2.0 ||
      std::hypot(pose.x - origin_.x, pose.y - origin_.y) >= 0.10)) return false;
    // Check 15cm ahead while retaining at least the configured 5cm clearance.
    // At 5cm/s this exceeds the perception timeout travel plus low-speed stopping distance.
    const auto intervals = sweepIntervals(0.15, 0.0, 0.0, map.getResolution());
    if (intervals == 0) return false;
    for (unsigned int i = 0; i <= intervals; ++i) {
      auto sample = pose;
      const double distance = 0.15 * i / intervals;
      sample.x += std::cos(pose.theta) * distance;
      sample.y += std::sin(pose.theta) * distance;
      if (!footprintClear(map, dwb_critics::getOrientedFootprint(sample, footprint),
        nullptr, margin)) return false;
    }
    if (!active_) {active_ = true; started_ = now; origin_ = pose;}
    output.linear.x = 0.05;
    return true;
  }

private:
  bool active_{false};
  Clock::time_point started_;
  geometry_msgs::msg::Pose2D origin_;
};
}  // namespace teb_local_planner
#endif  // TEB_LOCAL_PLANNER__SAFE_FORWARD_RETRY_HPP_
