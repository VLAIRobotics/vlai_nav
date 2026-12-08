// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: MIT

#include <gtest/gtest.h>
#include "bringup/ground_reference.hpp"
#include "bringup/no_elevation_obstacle.hpp"

namespace
{
nanogrid::GridMap makeGround()
{
  nanogrid::GridMap map({"elevation", "n_points", "observation_age", "variance"});
  map.setGeometry(nanogrid::Length(2.0, 2.0), 0.1, nanogrid::Position(0.0, 0.0));
  map.get("elevation").setZero();
  map.get("n_points").setConstant(4.0f);
  map.get("observation_age").setZero();
  map.get("variance").setConstant(0.0001f);
  return map;
}
}  // namespace

TEST(GroundReference, SmoothsNoisySupportedSlopeWithoutDeletingHigherPoints)
{
  auto map = makeGround();
  for (const auto cell : map.cells()) {
    const auto p = *map.position(cell);
    map.get("elevation")(cell.index) = 0.08f * p.x() +
      0.007f * (static_cast<int>((cell.row + cell.col) % 3) - 1);
  }
  bringup::GroundReferenceCache reference(map, 10.0);
  const auto height = reference.heightAt(0.025, 0.025);
  ASSERT_TRUE(height);
  EXPECT_NEAR(*height, 0.08 * 0.025, 0.008);
  EXPECT_TRUE(bringup::isNoElevationBlocking(0.15 - 0.25, 0.25, 0.05, 1.70));
}

TEST(GroundReference, RejectsExpiredSparseAndHighVarianceReferences)
{
  for (const auto * field : {"observation_age", "n_points", "variance"}) {
    auto map = makeGround();
    map.get(field).setConstant(
      std::string(field) == "observation_age" ? 4.0f :
      (std::string(field) == "n_points" ? 2.0f : 0.01f));
    bringup::GroundReferenceCache reference(map, 10.0);
    EXPECT_FALSE(reference.heightAt(0.05, 0.05));
  }
}

TEST(GroundReference, RejectsIsolatedElevatedPatchAndSteepPlane)
{
  auto map = makeGround();
  map.at("elevation", *map.index(nanogrid::Position(0.05, 0.05))) = 0.15f;
  bringup::GroundReferenceCache isolated(map, 10.0);
  EXPECT_FALSE(isolated.heightAt(0.05, 0.05));
  for (const auto cell : map.cells()) {
    map.get("elevation")(cell.index) = 0.4f * map.position(cell)->x();
  }
  bringup::GroundReferenceCache steep(map, 10.0);
  EXPECT_FALSE(steep.heightAt(0.05, 0.05));
}
