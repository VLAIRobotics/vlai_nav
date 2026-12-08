#include <vector>
#include <limits>

#include <gtest/gtest.h>

#include "bringup/temporal_obstacle_grid.hpp"

namespace
{
using bringup::ObstacleGridPoint;
using bringup::TemporalObstacleGrid;
using bringup::TemporalObstacleGridParameters;

const ObstacleGridPoint kOrigin{0.05, 0.05, 0.5};
const ObstacleGridPoint kHit{1.05, 0.05, 0.5};

TemporalObstacleGrid makeGrid(int clear_ray_frames = 2)
{
  TemporalObstacleGridParameters parameters;
  parameters.confirmation_window_frames = 5;
  parameters.confirmation_hits = 2;
  parameters.clear_ray_frames = clear_ray_frames;
  return TemporalObstacleGrid(parameters);
}

TEST(TemporalObstacleGrid, ConfirmsTwoHitsWithinSlidingWindow)
{
  auto grid = makeGrid();
  EXPECT_TRUE(grid.processFrame({kHit}, {}, kOrigin).empty());
  EXPECT_EQ(grid.processFrame({}, {}, kOrigin).size(), 0U);
  const auto confirmed = grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(confirmed.size(), 1U);
  EXPECT_DOUBLE_EQ(confirmed.front().x, 1.05);
  EXPECT_DOUBLE_EQ(confirmed.front().y, 0.05);
}

TEST(TemporalObstacleGrid, CandidateExpiresOutsideHitWindow)
{
  auto grid = makeGrid();
  EXPECT_TRUE(grid.processFrame({kHit}, {}, kOrigin).empty());
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(grid.processFrame({}, {}, kOrigin).empty());
  }
  EXPECT_TRUE(grid.processFrame({kHit}, {}, kOrigin).empty());
}

TEST(TemporalObstacleGrid, ConfirmedCellPersistsWithoutRayEvidence)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  for (int i = 0; i < 8; ++i) {
    EXPECT_EQ(grid.processFrame({}, {}, kOrigin).size(), 1U);
  }
}

TEST(TemporalObstacleGrid, ExpiresConfirmedCellAfterTenFramesWithoutHits)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);

  for (int frame = 0; frame < 9; ++frame) {
    EXPECT_EQ(grid.processFrame({}, {}, kOrigin).size(), 1U);
  }
  EXPECT_TRUE(grid.processFrame({}, {}, kOrigin).empty());
  EXPECT_EQ(grid.diagnostics().stale_cleared_cells, 1U);
}

TEST(TemporalObstacleGrid, NewHitRestartsConfirmedCellExpiry)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  for (int frame = 0; frame < 9; ++frame) {
    ASSERT_EQ(grid.processFrame({}, {}, kOrigin).size(), 1U);
  }

  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  for (int frame = 0; frame < 9; ++frame) {
    EXPECT_EQ(grid.processFrame({}, {}, kOrigin).size(), 1U);
  }
  EXPECT_TRUE(grid.processFrame({}, {}, kOrigin).empty());
}

TEST(TemporalObstacleGrid, AgesConfirmedCellsWithoutTrackingTransform)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);

  for (int frame = 0; frame < 9; ++frame) {
    EXPECT_EQ(grid.ageWithoutObservation().size(), 1U);
  }
  EXPECT_TRUE(grid.ageWithoutObservation().empty());
  EXPECT_EQ(grid.diagnostics().stale_cleared_cells, 1U);
}

TEST(TemporalObstacleGrid, RequiresConsecutiveRayMissFramesToClear)
{
  auto grid = makeGrid();
  const std::vector<ObstacleGridPoint> rays{{2.05, 0.05, 0.0}};
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  EXPECT_EQ(grid.processFrame({}, rays, kOrigin).size(), 1U);
  EXPECT_TRUE(grid.takeRayClearedPoints().empty());
  EXPECT_TRUE(grid.processFrame({}, rays, kOrigin).empty());
  const auto cleared = grid.takeRayClearedPoints();
  ASSERT_EQ(cleared.size(), 1U);
  EXPECT_DOUBLE_EQ(cleared.front().x, kHit.x);
  EXPECT_DOUBLE_EQ(cleared.front().y, kHit.y);
}

TEST(TemporalObstacleGrid, StaleExpiryDoesNotCreateRayClearEvidence)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  for (int frame = 0; frame < 10; ++frame) {
    grid.processFrame({}, {}, kOrigin);
  }
  EXPECT_EQ(grid.diagnostics().stale_cleared_cells, 1U);
  EXPECT_TRUE(grid.takeRayClearedPoints().empty());
}

TEST(TemporalObstacleGrid, EndpointInCellDoesNotCountAsRayMiss)
{
  auto grid = makeGrid(1);
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  EXPECT_EQ(grid.processFrame({}, {kHit}, kOrigin).size(), 1U);
}

TEST(TemporalObstacleGrid, RayAboveObstacleHeightDoesNotCountAsMiss)
{
  auto grid = makeGrid(1);
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  const std::vector<ObstacleGridPoint> high_ray{{2.05, 0.05, 2.5}};
  EXPECT_EQ(grid.processFrame({}, high_ray, kOrigin).size(), 1U);
}

TEST(TemporalObstacleGrid, CurrentHitWinsOverCrossingRay)
{
  auto grid = makeGrid(1);
  const std::vector<ObstacleGridPoint> rays{{2.05, 0.05, 0.0}};
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  EXPECT_EQ(grid.processFrame({kHit}, rays, kOrigin).size(), 1U);
}

TEST(TemporalObstacleGrid, PrunesCellsOutsideLocalWindow)
{
  auto grid = makeGrid();
  grid.processFrame({kHit}, {}, kOrigin);
  ASSERT_EQ(grid.processFrame({kHit}, {}, kOrigin).size(), 1U);
  EXPECT_TRUE(grid.processFrame({}, {}, {5.0, 0.0, 0.0}).empty());
}

TEST(TemporalObstacleGrid, PreservesEveryMeasuredHitAfterCellConfirmation)
{
  TemporalObstacleGridParameters parameters;
  parameters.preserve_current_hit_positions = true;
  TemporalObstacleGrid grid(parameters);
  const std::vector<ObstacleGridPoint> hits{
    {0.399, 0.011, 0.5}, {0.301, 0.088, 0.6},
    {std::numeric_limits<double>::quiet_NaN(), 0.01, 0.5}, {9.0, 0.01, 0.5}};
  // Multiple points in one frame still count as one confirmation hit.
  EXPECT_TRUE(grid.processFrame(hits, {}, kOrigin, true).empty());
  const auto confirmed = grid.processFrame(hits, {}, kOrigin, true);
  ASSERT_EQ(confirmed.size(), 2U);
  for (std::size_t i = 0; i < confirmed.size(); ++i) {
    EXPECT_DOUBLE_EQ(confirmed[i].x, hits[i].x);
    EXPECT_DOUBLE_EQ(confirmed[i].y, hits[i].y);
    EXPECT_DOUBLE_EQ(confirmed[i].z, hits[i].z);
  }
  EXPECT_TRUE(grid.processFrame({}, {}, kOrigin, true).empty());
  EXPECT_EQ(grid.diagnostics().confirmed_cells, 1U);
}

TEST(TemporalObstacleGrid, MeasuredPublicationPreservesCoarseClearEventContract)
{
  TemporalObstacleGridParameters parameters;
  parameters.preserve_current_hit_positions = true;
  parameters.clear_ray_frames = 1;
  TemporalObstacleGrid grid(parameters);
  const ObstacleGridPoint hit{0.399, 0.011, 0.5};
  EXPECT_TRUE(grid.processFrame({hit}, {}, kOrigin, true).empty());
  ASSERT_EQ(grid.processFrame({hit}, {}, kOrigin, true).size(), 1U);
  EXPECT_TRUE(grid.processFrame({}, {{1.0, 0.05, 0.5}}, kOrigin, true).empty());
  const auto cleared = grid.takeClearedPoints();
  ASSERT_EQ(cleared.size(), 1U);
  EXPECT_NEAR(cleared.front().x, 0.35, 1e-9);
  EXPECT_NEAR(cleared.front().y, 0.05, 1e-9);
  EXPECT_EQ(grid.takeRayClearedPoints().size(), 1U);
}
}  // namespace
