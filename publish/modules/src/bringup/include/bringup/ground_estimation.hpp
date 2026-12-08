#ifndef BRINGUP__GROUND_ESTIMATION_HPP_
#define BRINGUP__GROUND_ESTIMATION_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <Eigen/Eigenvalues>

namespace bringup
{
struct GroundHeightBin
{
  int index;
  std::uint32_t count;
  float min_z;
  float max_z;
};

// Ground support is independent of the number of ceiling or furniture returns.
// Fine height bins bound memory without an input-order-dependent reservoir.
inline float lowest_supported_ground(
  std::vector<GroundHeightBin> bins, double quantile, std::uint32_t minimum_points)
{
  std::sort(bins.begin(), bins.end(), [](const auto & a, const auto & b) {
    return a.index < b.index;
  });
  for (std::size_t begin = 0; begin < bins.size();) {
    std::size_t end = begin + 1;
    std::uint64_t count = bins[begin].count;
    while (end < bins.size() && bins[end].index <= bins[end - 1].index + 2) {
      count += bins[end++].count;
    }
    if (count >= minimum_points) {
      const double rank = std::clamp(quantile, 0.0, 1.0) * (count - 1);
      std::uint64_t before = 0;
      for (auto i = begin; i < end; ++i) {
        if (rank < before + bins[i].count) {
          const double fraction = bins[i].count > 1 ?
            std::clamp((rank - before) / (bins[i].count - 1), 0.0, 1.0) : 0.0;
          return bins[i].min_z + static_cast<float>(fraction) *
            (bins[i].max_z - bins[i].min_z);
        }
        before += bins[i].count;
      }
    }
    begin = end;
  }
  return std::numeric_limits<float>::quiet_NaN();
}

inline bool supported_ground_plane(
  const std::vector<float> & ground, const std::vector<bool> & candidate,
  std::size_t rows, std::size_t cols, std::size_t row, std::size_t col,
  double resolution, double max_angle_degrees, std::size_t min_points)
{
  constexpr double kPi = 3.14159265358979323846;
  const double max_gradient = std::tan(max_angle_degrees * kPi / 180.0);
  const float center = ground[row * cols + col];
  std::vector<Eigen::Vector3d> points;
  for (int di = -2; di <= 2; ++di) {
    for (int dj = -2; dj <= 2; ++dj) {
      const auto ni = static_cast<long long>(row) + di;
      const auto nj = static_cast<long long>(col) + dj;
      if (ni < 0 || nj < 0 || ni >= static_cast<long long>(rows) ||
        nj >= static_cast<long long>(cols)) continue;
      const auto flat = static_cast<std::size_t>(ni) * cols + static_cast<std::size_t>(nj);
      if (!candidate[flat] || !std::isfinite(ground[flat])) continue;
      const double distance = std::hypot(di, dj) * resolution;
      // Fit only the surface continuous with the center, not a nearby desktop.
      if (std::abs(ground[flat] - center) > 0.06 + max_gradient * distance) continue;
      points.emplace_back(di * resolution, dj * resolution, ground[flat]);
    }
  }
  if (points.size() < min_points) return true;
  Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
  for (const auto & point : points) centroid += point;
  centroid /= static_cast<double>(points.size());
  Eigen::Matrix2d xy = Eigen::Matrix2d::Zero();
  Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
  for (const auto & point : points) {
    const auto delta = point - centroid;
    xy.noalias() += delta.head<2>() * delta.head<2>().transpose();
    covariance.noalias() += delta * delta.transpose();
  }
  xy /= static_cast<double>(points.size());
  if (xy.determinant() < std::pow(resolution, 4) * 0.01) return true;
  covariance /= static_cast<double>(points.size());
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
  if (solver.info() != Eigen::Success) return false;
  return std::abs(solver.eigenvectors()(2, 0)) >=
    std::cos(max_angle_degrees * kPi / 180.0);
}

// Interpolate inside surrounding measured ground, never extrapolate beyond it.
// The caller still checks the original height histogram for solid obstacles.
inline float interpolate_supported_ground(
  const std::vector<float> & ground, const std::vector<bool> & seeds,
  std::size_t rows, std::size_t cols, std::size_t row, std::size_t col,
  double resolution, double radius, double max_angle_degrees, double max_height_span)
{
  const float unknown = std::numeric_limits<float>::quiet_NaN();
  if (radius <= 0.0) return unknown;
  constexpr double kPi = 3.14159265358979323846;
  const int window = static_cast<int>(std::ceil(radius / resolution));
  std::vector<Eigen::Vector3d> points;
  for (int di = -window; di <= window; ++di) {
    for (int dj = -window; dj <= window; ++dj) {
      if ((di == 0 && dj == 0) || std::hypot(di, dj) * resolution > radius) continue;
      const auto ni = static_cast<long long>(row) + di;
      const auto nj = static_cast<long long>(col) + dj;
      if (ni < 0 || nj < 0 || ni >= static_cast<long long>(rows) ||
        nj >= static_cast<long long>(cols)) continue;
      const auto flat = static_cast<std::size_t>(ni) * cols + static_cast<std::size_t>(nj);
      if (seeds[flat] && std::isfinite(ground[flat])) {
        points.emplace_back(di * resolution, dj * resolution, ground[flat]);
      }
    }
  }
  if (points.size() < 8) return unknown;
  std::vector<double> heights;
  for (const auto & point : points) heights.push_back(point.z());
  std::sort(heights.begin(), heights.end());
  const auto median = heights[heights.size() / 2];
  // Exclude a different nearby surface before fitting the local floor.
  points.erase(std::remove_if(points.begin(), points.end(), [&](const auto & point) {
    return std::abs(point.z() - median) > max_height_span / 2.0;
  }), points.end());
  Eigen::Vector3d centroid, normal;
  for (int pass = 0; pass < 2; ++pass) {
    if (points.size() < 8) return unknown;
    centroid.setZero();
    for (const auto & point : points) centroid += point;
    centroid /= static_cast<double>(points.size());
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto & point : points) {
      const auto delta = point - centroid;
      covariance.noalias() += delta * delta.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(covariance);
    if (solver.info() != Eigen::Success || solver.eigenvalues()(1) < resolution * resolution) {
      return unknown;
    }
    normal = solver.eigenvectors().col(0);
    if (std::abs(normal.z()) < std::cos(max_angle_degrees * kPi / 180.0)) return unknown;
    if (pass == 0) {
      points.erase(std::remove_if(points.begin(), points.end(), [&](const auto & point) {
        return std::abs(normal.dot(point - centroid)) > .04;
      }), points.end());
    }
  }
  std::vector<double> angles;
  double squared_error = 0.0;
  for (const auto & point : points) {
    angles.push_back(std::atan2(point.y(), point.x()));
    squared_error += std::pow(normal.dot(point - centroid), 2);
  }
  if (std::sqrt(squared_error / points.size()) > .025) return unknown;
  std::sort(angles.begin(), angles.end());
  double maximum_gap = angles.front() + 2 * kPi - angles.back();
  for (std::size_t i = 1; i < angles.size(); ++i) {
    maximum_gap = std::max(maximum_gap, angles[i] - angles[i - 1]);
  }
  if (maximum_gap >= kPi - .05) return unknown;
  return static_cast<float>(normal.dot(centroid) / normal.z());
}
}  // namespace bringup
#endif  // BRINGUP__GROUND_ESTIMATION_HPP_
