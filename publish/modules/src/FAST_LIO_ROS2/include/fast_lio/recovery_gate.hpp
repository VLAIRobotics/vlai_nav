#pragma once

#include <chrono>
#include <cmath>
#include <cstddef>
#include <algorithm>
#include <Eigen/Geometry>

namespace fast_lio
{

struct RecoveryPoseErrors { double translation; double rotation; };

// This predicts only the acceptance reference; it never publishes a guessed
// pose. Limit compensation to low-speed motion over half a second.
inline RecoveryPoseErrors recoveryPoseErrors(
  const Eigen::Vector3d & displacement, const Eigen::Matrix3d & relative_rotation,
  const Eigen::Vector3d & trusted_velocity, const Eigen::Vector3d & trusted_gyro,
  double elapsed_sec)
{
  const double dt = std::isfinite(elapsed_sec) && elapsed_sec >= 0.0 &&
    trusted_velocity.allFinite() && trusted_gyro.allFinite() &&
    trusted_velocity.norm() <= 0.5 && trusted_gyro.norm() <= 0.6 ?
    std::min(elapsed_sec, 0.5) : 0.0;
  Eigen::Matrix3d predicted_rotation = Eigen::Matrix3d::Identity();
  if (dt > 0 && trusted_gyro.norm() > 1e-9) {
    predicted_rotation = Eigen::AngleAxisd(
      trusted_gyro.norm() * dt, trusted_gyro.normalized()).toRotationMatrix();
  }
  return {(displacement - trusted_velocity * dt).norm(),
    Eigen::AngleAxisd(predicted_rotation.transpose() * relative_rotation).angle()};
}

class RecoveryGate
{
public:
  using Clock = std::chrono::steady_clock;
  enum class Result
  {
    WAITING,
    READY,
    RELOCALIZATION_REQUIRED
  };

  RecoveryGate(
    std::size_t required_frames = 5,
    std::chrono::duration<double> required_duration = std::chrono::duration<double>(0.5),
    double max_translation_error_m = 0.10,
    double max_rotation_error_rad = 0.05)
  : required_frames_(required_frames > 0 ? required_frames : 1),
    required_duration_(required_duration),
    max_translation_error_m_(max_translation_error_m),
    max_rotation_error_rad_(max_rotation_error_rad)
  {
  }

  void start()
  {
    active_ = true;
    terminal_ = false;
    consecutive_frames_ = 0;
    has_sequence_start_ = false;
  }

  void reset()
  {
    active_ = false;
    terminal_ = false;
    consecutive_frames_ = 0;
    has_sequence_start_ = false;
  }

  Result observe(
    bool candidate_valid, double translation_error_m, double rotation_error_rad,
    Clock::time_point now = Clock::now())
  {
    if (terminal_) {
      return Result::RELOCALIZATION_REQUIRED;
    }
    if (!active_) {
      return Result::READY;
    }
    if (!candidate_valid) {
      consecutive_frames_ = 0;
      has_sequence_start_ = false;
      return Result::WAITING;
    }
    if (!std::isfinite(translation_error_m) || !std::isfinite(rotation_error_rad) ||
      translation_error_m > max_translation_error_m_ ||
      rotation_error_rad > max_rotation_error_rad_)
    {
      terminal_ = true;
      return Result::RELOCALIZATION_REQUIRED;
    }
    if (!has_sequence_start_) {
      sequence_start_ = now;
      has_sequence_start_ = true;
    }
    ++consecutive_frames_;
    if (consecutive_frames_ >= required_frames_ &&
      std::chrono::duration<double>(now - sequence_start_) >= required_duration_)
    {
      active_ = false;
      return Result::READY;
    }
    return Result::WAITING;
  }

  std::size_t consecutive_frames() const { return consecutive_frames_; }
  bool active() const { return active_; }

private:
  std::size_t required_frames_;
  std::chrono::duration<double> required_duration_;
  double max_translation_error_m_;
  double max_rotation_error_rad_;
  bool active_{false};
  bool terminal_{false};
  bool has_sequence_start_{false};
  std::size_t consecutive_frames_{0};
  Clock::time_point sequence_start_{};
};

}  // namespace fast_lio
