#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

#include "bringup/terrain_map_utils.hpp"
#include "bringup/ground_estimation.hpp"

TEST(GroundEstimation, SparseGroundSurvivesDenseCeilingAndLowIsolatedNoise)
{
  const std::vector<bringup::GroundHeightBin> bins{
    {-100, 1, -2.0F, -2.0F}, {-8, 8, -0.16F, -0.15F},
    {180, 9000, 3.60F, 3.61F}};
  const auto height = bringup::lowest_supported_ground(bins, 0.2, 3);
  EXPECT_GE(height, -0.16F);
  EXPECT_LE(height, -0.15F);
}

TEST(GroundEstimation, HeightEstimateDoesNotDependOnLayerOrder)
{
  std::vector<bringup::GroundHeightBin> bins{
    {-8, 40, -0.16F, -0.15F}, {-7, 20, -0.14F, -0.13F},
    {180, 9000, 3.60F, 3.61F}};
  const auto forward = bringup::lowest_supported_ground(bins, 0.2, 3);
  std::reverse(bins.begin(), bins.end());
  EXPECT_FLOAT_EQ(forward, bringup::lowest_supported_ground(bins, 0.2, 3));
  EXPECT_TRUE(std::isnan(bringup::lowest_supported_ground({}, 0.2, 3)));
}

TEST(GroundEstimation, CeilingAndDeskNeighborsDoNotRejectObservedFloor)
{
  std::vector<float> ground(25, -0.15F);
  for (std::size_t i = 0; i < 5; ++i) ground[i] = 3.6F;
  for (std::size_t i = 20; i < 25; ++i) ground[i] = .8F;
  const std::vector<bool> candidate(25, true);
  EXPECT_TRUE(bringup::supported_ground_plane(ground, candidate, 5, 5, 2, 2, .1, 35., 6));
  for (std::size_t i = 0; i < 25; ++i) ground[i] =
    static_cast<float>((static_cast<int>(i / 5) - 2) * .1 * std::tan(8.0 * 3.141592653589793 / 180.0));
  EXPECT_TRUE(bringup::supported_ground_plane(ground, candidate, 5, 5, 2, 2, .1, 35., 6));
}

TEST(GroundEstimation, RejectsSteepContinuousSurface)
{
  std::vector<float> ground(25);
  for (std::size_t i = 0; i < 25; ++i) ground[i] =
    static_cast<float>((static_cast<int>(i / 5) - 2) * .1);
  const std::vector<bool> candidate(25, true);
  EXPECT_FALSE(bringup::supported_ground_plane(ground, candidate, 5, 5, 2, 2, .1, 35., 6));
}

TEST(GroundEstimation, InterpolatesEnclosedMissingFloorOnSmallRamp)
{
  std::vector<float> ground(81);
  std::vector<bool> seeds(81, true);
  for (std::size_t i = 0; i < 81; ++i) {
    ground[i] = -.15F + static_cast<float>((static_cast<int>(i / 9) - 4) * .01);
    if (std::abs(static_cast<int>(i / 9) - 4) <= 1 &&
      std::abs(static_cast<int>(i % 9) - 4) <= 1) seeds[i] = false;
  }
  EXPECT_NEAR(bringup::interpolate_supported_ground(
    ground, seeds, 9, 9, 4, 4, .1, .6, 35., .5), -.15F, 1e-5F);
}

TEST(GroundEstimation, DoesNotExtrapolateFloorOutsideObservedCoverage)
{
  std::vector<float> ground(81, -.15F);
  std::vector<bool> seeds(81, false);
  for (std::size_t i = 0; i < 81; ++i) seeds[i] = i / 9 < 4;
  EXPECT_TRUE(std::isnan(bringup::interpolate_supported_ground(
    ground, seeds, 9, 9, 4, 4, .1, .6, 35., .5)));
  EXPECT_TRUE(std::isnan(bringup::interpolate_supported_ground(
    ground, seeds, 9, 9, 4, 4, .1, 0., 35., .5)));
}

TEST(TerrainMapUtils, OccupiedRadiusOverridesKnownFreeCells)
{
  std::vector<std::uint8_t> occupancy(3, 254);
  std::vector<bool> occupied(3, false);
  occupied[1] = true;
  bringup::expand_occupied_cells(occupancy, occupied, 1, 3, 1);
  EXPECT_EQ(occupancy, (std::vector<std::uint8_t>{0, 0, 0}));
}

TEST(TerrainMapUtils, SingleHeightReturnIsNotObstacleEvidence)
{
  const std::vector<bringup::HeightEvidenceBin> bins{{0, 1, 0.051F}};
  EXPECT_TRUE(std::isnan(bringup::supported_height_above(bins, 1, 0.0F, 0.05F, 8, 0.05)));
}

TEST(TerrainMapUtils, RetainsLowObstacleInThresholdBoundaryBin)
{
  const std::vector<bringup::HeightEvidenceBin> bins{{0, 80, 0.0F}, {1, 18, 0.18F}};
  EXPECT_NEAR(bringup::supported_height_above(bins, 98, 0.0F, 0.15F, 8, 0.05), 0.18F, 1e-6F);
}

TEST(TerrainMapUtils, RejectsReturnExactlyAtHeightGap)
{
  const std::vector<bringup::HeightEvidenceBin> bins{{1, 18, 0.15F}};
  EXPECT_TRUE(std::isnan(bringup::supported_height_above(bins, 18, 0.0F, 0.15F, 8, 0.05)));
}

TEST(TerrainMapUtils, HeightEvidenceIsInvariantToWorldHeightTranslation)
{
  const std::vector<bringup::HeightEvidenceBin> bins{{100, 80, 10.0F}, {101, 18, 10.18F}};
  EXPECT_NEAR(bringup::supported_height_above(bins, 98, 10.0F, 0.15F, 8, 0.05), 10.18F, 1e-6F);
}

TEST(TerrainMapUtils, SupportedLowObstacleIsRetained)
{
  const std::vector<bringup::HeightEvidenceBin> bins{{0, 80, 0.0F}, {1, 18, 0.12F}};
  EXPECT_NEAR(bringup::supported_height_above(bins, 98, 0.0F, 0.05F, 8, 0.05), 0.12F, 1e-6F);
}

TEST(TerrainMapUtils, RejectedSurfaceWithoutObstacleEvidenceRemainsUnknown)
{
  const auto terrain_class = bringup::classify_terrain_cell(false, 0.0F, 0.8F, 0.50F);
  EXPECT_EQ(terrain_class, bringup::TerrainCellClass::Unknown);
  EXPECT_EQ(bringup::terrain_cell_occupancy(terrain_class), 205);
}

TEST(TerrainMapUtils, RejectedHighPlatformRemainsUnknownInPgmOutput)
{
  const auto terrain_class = bringup::classify_terrain_cell(false, 0.0F, 3.7F, 0.50F);
  EXPECT_EQ(terrain_class, bringup::TerrainCellClass::Unknown);
  EXPECT_EQ(bringup::terrain_cell_occupancy(terrain_class), 205);
}

TEST(TerrainMapUtils, IsolatedSurfaceRemainsUnknownInPgmOutput)
{
  const auto terrain_class = bringup::classify_terrain_cell(false, 0.0F, NAN, 0.50F);
  EXPECT_EQ(terrain_class, bringup::TerrainCellClass::Unknown);
  EXPECT_EQ(bringup::terrain_cell_occupancy(terrain_class), 205);
}

TEST(TerrainMapUtils, RejectedSurfaceWithNeighbourEvidenceRemainsOccupied)
{
  const auto terrain_class = bringup::classify_terrain_cell(false, 0.0F, 0.18F, 0.50F);
  EXPECT_EQ(terrain_class, bringup::TerrainCellClass::Obstacle);
  EXPECT_EQ(bringup::terrain_cell_occupancy(terrain_class), 0);
}

TEST(TerrainMapUtils, ValidGroundWithoutObstacleRemainsFree)
{
  const auto terrain_class = bringup::classify_terrain_cell(true, 0.0F, NAN, 0.50F);
  EXPECT_EQ(terrain_class, bringup::TerrainCellClass::Ground);
  EXPECT_EQ(bringup::terrain_cell_occupancy(terrain_class), 254);
}

TEST(TerrainMapUtils, ClearanceThresholdControlsObstacleAndPreservesUnknown)
{
  using bringup::TerrainCellClass;
  EXPECT_EQ(bringup::classify_terrain_cell(true, 0.0F, 0.8F, 1.30F), TerrainCellClass::Obstacle);
  EXPECT_EQ(bringup::classify_terrain_cell(true, 0.0F, 0.8F, 0.50F), TerrainCellClass::Ground);
  EXPECT_EQ(bringup::classify_terrain_cell(true, 0.0F, 1.30F, 1.30F), TerrainCellClass::Ground);
  EXPECT_EQ(bringup::classify_terrain_cell(false, 0.0F, 0.8F, 1.30F), TerrainCellClass::Obstacle);
  EXPECT_EQ(bringup::classify_terrain_cell(false, 0.0F, NAN, 1.30F), TerrainCellClass::Unknown);
  EXPECT_EQ(bringup::terrain_cell_occupancy(TerrainCellClass::Obstacle), 0);
}

TEST(TerrainMapUtils, FloatClearanceBoundaryMatchesStaticTerrainLayer)
{
  constexpr float threshold = 1.30F;
  const float just_below = std::nextafter(threshold, 0.0F);
  EXPECT_EQ(
    bringup::classify_terrain_cell(true, 0.0F, threshold, threshold),
    bringup::TerrainCellClass::Ground);
  EXPECT_EQ(
    bringup::classify_terrain_cell(true, 0.0F, just_below, threshold),
    bringup::TerrainCellClass::Obstacle);
}

TEST(TerrainMapUtils, OccupancyPgmConversionPreservesNonSquareWorldAxes)
{
  // GridMap rows are X (width in the PGM), columns are Y (height in the PGM).
  // Encode every cell with a unique value so a transpose or vertical flip fails.
  constexpr std::size_t rows = 3;
  constexpr std::size_t cols = 2;
  std::vector<std::uint8_t> occupancy{10, 11, 20, 21, 30, 31};
  const auto pixels = bringup::occupancy_to_pgm(occupancy, rows, cols);
  ASSERT_EQ(pixels.size(), rows * cols);
  // Image rows are y=high to y=low; image columns are x=low to x=high.
  EXPECT_EQ(pixels, (std::vector<std::uint8_t>{30, 20, 10, 31, 21, 11}));
}

TEST(TerrainMapUtils, OccupancyPgmConversionRejectsInvalidGeometry)
{
  EXPECT_THROW(
    bringup::occupancy_to_pgm(std::vector<std::uint8_t>{0}, 2, 2), std::invalid_argument);
}

TEST(TerrainMapUtils, RejectsOversizedMapBeforeAllocation)
{
  EXPECT_THROW(bringup::checked_terrain_cell_count(100.0, 100.0, 1.0, 1000), std::runtime_error);
  EXPECT_EQ(bringup::checked_terrain_cell_count(10.0, 10.0, 1.0, 100), 100U);
}

TEST(TerrainMapUtils, RejectsDisconnectedHighSurface)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<float> elevation{
    0.0F, 0.0F, nan, 3.7F, 3.7F,
    0.0F, 0.1F, nan, 3.7F, 3.7F,
    0.1F, 0.1F, nan, nan, nan,
  };
  std::vector<bool> candidate(elevation.size(), true);
  for (std::size_t i = 0; i < elevation.size(); ++i) {
    candidate[i] = std::isfinite(elevation[i]);
  }
  const auto connected = bringup::retain_ground_largest_connected_component(
    elevation, candidate, 3, 5, 0.5);
  EXPECT_TRUE(connected[0]);
  EXPECT_TRUE(connected[11]);
  EXPECT_FALSE(connected[3]);
  EXPECT_FALSE(connected[9]);
}

TEST(TerrainMapUtils, KeepsContinuouslyRisingGround)
{
  const std::vector<float> elevation{0.0F, 0.4F, 0.8F, 1.2F, 1.6F};
  const std::vector<bool> candidate(elevation.size(), true);
  const auto connected = bringup::retain_ground_largest_connected_component(
    elevation, candidate, 1, 5, 0.5);
  EXPECT_EQ(connected, candidate);
}

TEST(TerrainMapUtils, SelectsLargestSurfaceInsteadOfLowestNoiseIsland)
{
  const float nan = std::numeric_limits<float>::quiet_NaN();
  const std::vector<float> elevation{
    0.0F, nan, 1.0F, 1.0F, 1.0F,
    nan, nan, 1.0F, 1.0F, 1.0F,
    nan, nan, nan, nan, nan,
  };
  std::vector<bool> candidate(elevation.size(), false);
  for (std::size_t i = 0; i < elevation.size(); ++i) candidate[i] = std::isfinite(elevation[i]);

  const auto connected = bringup::retain_ground_largest_connected_component(
    elevation, candidate, 3, 5, 0.5);
  EXPECT_FALSE(connected[0]);
  for (std::size_t i : {2U, 3U, 4U, 7U, 8U, 9U}) EXPECT_TRUE(connected[i]);
}

TEST(TerrainMapUtils, RetainsLowGroundFragmentsButRejectsHighSurfaces)
{
  const std::vector<float> elevation{
    0.0F, 0.0F, NAN, 3.7F, 3.7F,
    0.0F, 0.1F, NAN, 3.7F, 3.7F,
    NAN, NAN, NAN, NAN, NAN,
  };
  std::vector<bool> candidate(elevation.size(), false);
  for (std::size_t i = 0; i < elevation.size(); ++i) candidate[i] = std::isfinite(elevation[i]);
  const auto retained = bringup::retain_ground_components_by_area(
    elevation, candidate, 3, 5, 0.5, 2, 0.75);
  EXPECT_TRUE(retained[0]);
  EXPECT_TRUE(retained[6]);
  EXPECT_FALSE(retained[3]);
  EXPECT_FALSE(retained[9]);
}
