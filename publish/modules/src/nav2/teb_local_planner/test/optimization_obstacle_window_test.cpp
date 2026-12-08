#include <gtest/gtest.h>
#include "teb_local_planner/optimization_obstacle_window.hpp"
using teb_local_planner::detail::keepOptimizationCell;
using Vec = Eigen::Vector2d;
TEST(OptimizationObstacleWindow, DisabledPreservesAllCells) {
  EXPECT_TRUE(keepOptimizationCell(Vec(100, 100), .05, 0., Vec(0, 0), {}, {}));
}
TEST(OptimizationObstacleWindow, SparsePathUsesSegments) {
  std::vector<Vec> path{Vec(0, 0), Vec(3, 0)};
  EXPECT_TRUE(keepOptimizationCell(Vec(1.5, .49), .05, .5, Vec(0, 0), path, {}));
  EXPECT_FALSE(keepOptimizationCell(Vec(1.5, .55), .05, .5, Vec(0, 0), path, {}));
}
TEST(OptimizationObstacleWindow, RetainsRobotNeighborhoodAndPreviousTrajectory) {
  EXPECT_TRUE(keepOptimizationCell(Vec(-.3, .3), .05, .5, Vec(0, 0), {}, {}));
  std::vector<Vec> previous{Vec(2, 2), Vec(2, 3)};
  EXPECT_TRUE(keepOptimizationCell(Vec(2.1, 2.4), .05, .5, Vec(0, 0), {}, previous));
  EXPECT_FALSE(keepOptimizationCell(Vec(2.1, 2.4), .05, .5, Vec(0, 0), {}, {}));
}
TEST(OptimizationObstacleWindow, KeepsCellExtentAndCorners) {
  std::vector<Vec> path{Vec(0, 0), Vec(2, 0), Vec(2, 2)};
  EXPECT_TRUE(keepOptimizationCell(Vec(1.6, 1.6), .05, .5, Vec(0, 0), path, {}));
  EXPECT_FALSE(keepOptimizationCell(Vec(1, 1), .05, .5, Vec(0, 0), path, {}));
  EXPECT_TRUE(keepOptimizationCell(Vec(1.5, .53), .05, .5, Vec(0, 0), path, {}));
}
