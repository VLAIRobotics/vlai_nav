// Copyright 2026 nav2.0 contributors
// SPDX-License-Identifier: MIT

#ifndef BRINGUP__GROUND_REFERENCE_HPP_
#define BRINGUP__GROUND_REFERENCE_HPP_

#include <Eigen/Cholesky>
#include <Eigen/LU>

#include <algorithm>
#include <array>
#include <cmath>
#include <optional>
#include <vector>
#include <nanogrid/GridMap.hpp>

namespace bringup
{
// Fit only requested cells and reuse the result for points in the same cell.
// A rejected reference falls back to the existing sensor-height obstacle test.
class GroundReferenceCache
{
public:
  explicit GroundReferenceCache(const nanogrid::GridMap & map, double maximum_slope_degrees)
  : map_(map), maximum_gradient_(std::tan(maximum_slope_degrees * M_PI / 180.0)),
    status_(map.getSize().prod(), 0), planes_(map.getSize().prod(), Eigen::Vector3f::Zero()) {}

  std::optional<double> heightAt(double x, double y)
  {
    const auto index = map_.index(nanogrid::Position(x, y));
    if (!index) {return std::nullopt;}
    const auto slot = static_cast<std::size_t>((*index)(0) + (*index)(1) * map_.getSize()(0));
    const auto position = *map_.position(*index);
    if (status_[slot] == 0) {fit(*index, position, slot);}
    if (status_[slot] != 1) {return std::nullopt;}
    const auto & plane = planes_[slot];
    return plane.z() + plane.x() * (x - position.x()) + plane.y() * (y - position.y());
  }

private:
  bool supported(const nanogrid::Index & index) const
  {
    for (const char * name : {"elevation", "n_points", "observation_age"}) {
      if (!map_.exists(name) || !std::isfinite(map_.at(name, index))) {return false;}
    }
    if (map_.at("n_points", index) < 3 || map_.at("observation_age", index) < 0 ||
      map_.at("observation_age", index) > 3) {return false;}
    if (map_.exists("variance")) {
      const float variance = map_.at("variance", index);
      if (!std::isfinite(variance) || variance < 0 || variance > 0.03 * 0.03) {return false;}
    }
    return true;
  }

  void fit(const nanogrid::Index & center, const nanogrid::Position & position, std::size_t slot)
  {
    status_[slot] = 2;
    if (!supported(center)) {return;}
    Eigen::Matrix3f normal = Eigen::Matrix3f::Zero();
    Eigen::Vector3f rhs = Eigen::Vector3f::Zero();
    const float resolution = map_.getResolution();
    std::array<Eigen::Vector3f, 9> samples;
    std::size_t count = 0;
    for (int dx = -1; dx <= 1; ++dx) {
      for (int dy = -1; dy <= 1; ++dy) {
        const auto index = map_.index(
          nanogrid::Position(
            position.x() + dx * resolution, position.y() + dy * resolution));
        if (!index || !supported(*index)) {continue;}
        const Eigen::Vector3f row(dx * resolution, dy * resolution, 1.0f);
        const float height = map_.at("elevation", *index);
        normal.noalias() += row * row.transpose();
        rhs.noalias() += row * height;
        samples[count++] = Eigen::Vector3f(row.x(), row.y(), height);
      }
    }
    if (count < 5 || normal.determinant() < std::pow(resolution, 4) * 0.05f) {return;}
    const Eigen::Vector3f plane = normal.ldlt().solve(rhs);
    if (!plane.allFinite() || plane.head<2>().norm() > maximum_gradient_) {return;}
    float error = 0;
    for (std::size_t i = 0; i < count; ++i) {
      const auto & p = samples[i];
      const float residual = p.z() - plane.x() * p.x() - plane.y() * p.y() - plane.z();
      error += residual * residual;
    }
    // 3cm is a fit-reliability bound for the configured 2cm LiDAR range noise,
    // not a height band that clears obstacles or suppresses genuine steps.
    if (std::sqrt(error / count) > 0.03 ||
      std::abs(plane.z() - map_.at("elevation", center)) > 0.03) {return;}
    planes_[slot] = plane;
    status_[slot] = 1;
  }

  const nanogrid::GridMap & map_;
  double maximum_gradient_;
  std::vector<unsigned char> status_;
  std::vector<Eigen::Vector3f> planes_;
};
}  // namespace bringup
#endif  // BRINGUP__GROUND_REFERENCE_HPP_
