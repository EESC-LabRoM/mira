#include "localization_bridge/lio_converter.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace localization_bridge
{
namespace
{
constexpr double kMinimumQuaternionNorm = 1e-12;

float nan()
{
  return std::numeric_limits<float>::quiet_NaN();
}

std::optional<std::uint64_t> stamp_to_microseconds(const builtin_interfaces::msg::Time & stamp)
{
  if (stamp.sec < 0 || (stamp.sec == 0 && stamp.nanosec == 0U)) {
    return std::nullopt;
  }

  return static_cast<std::uint64_t>(stamp.sec) * 1'000'000ULL + stamp.nanosec / 1000ULL;
}

float valid_variance_or_nan(double variance)
{
  return std::isfinite(variance) && variance >= 0.0 ? static_cast<float>(variance) : nan();
}

void set_unknown_velocity(px4_msgs::msg::VehicleOdometry & output)
{
  output.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
  output.velocity.fill(nan());
}
}  // namespace

LioConverter::LioConverter(bool zero_initial_position)
: zero_initial_position_(zero_initial_position)
{
}

std::optional<px4_msgs::msg::VehicleOdometry> LioConverter::convert(
  const nav_msgs::msg::Odometry & input,
  std::uint64_t publication_timestamp_us)
{
  const auto sample_timestamp_us = stamp_to_microseconds(input.header.stamp);
  const auto & p = input.pose.pose.position;
  const auto & q = input.pose.pose.orientation;
  const double quaternion_norm = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);

  if (!sample_timestamp_us ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(quaternion_norm) || quaternion_norm < kMinimumQuaternionNorm)
  {
    return std::nullopt;
  }

  if (!anchor_initialized_) {
    if (zero_initial_position_) {
      anchor_x_ = p.x;
      anchor_y_ = p.y;
      anchor_z_ = p.z;
    }
    anchor_initialized_ = true;
  }

  px4_msgs::msg::VehicleOdometry output{};
  output.timestamp = publication_timestamp_us;
  output.timestamp_sample = *sample_timestamp_us;

  // FAST-LIO's odom is a locally initialized, arbitrary-heading FLU frame.
  // It is not aligned with true north, so PX4's local FRD frame is the correct
  // semantic match (not NED). C = diag(1, -1, -1) maps FLU coordinates to FRD.
  output.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
  output.position[0] = static_cast<float>(p.x - anchor_x_);
  output.position[1] = static_cast<float>(-(p.y - anchor_y_));
  output.position[2] = static_cast<float>(-(p.z - anchor_z_));

  // The ROS quaternion maps body FLU to world FLU. PX4 requires body FRD to
  // world FRD, hence R_px4 = C * R_ros * C^-1. For C = RotX(pi), this is
  // q_px4 = (w, x, -y, -z).
  output.q[0] = static_cast<float>(q.w / quaternion_norm);
  output.q[1] = static_cast<float>(q.x / quaternion_norm);
  output.q[2] = static_cast<float>(-q.y / quaternion_norm);
  output.q[3] = static_cast<float>(-q.z / quaternion_norm);

  const auto & linear = input.twist.twist.linear;
  if (std::isfinite(linear.x) && std::isfinite(linear.y) && std::isfinite(linear.z)) {
    output.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_BODY_FRD;
    output.velocity[0] = static_cast<float>(linear.x);
    output.velocity[1] = static_cast<float>(-linear.y);
    output.velocity[2] = static_cast<float>(-linear.z);
  } else {
    set_unknown_velocity(output);
  }

  const auto & angular = input.twist.twist.angular;
  if (std::isfinite(angular.x) && std::isfinite(angular.y) && std::isfinite(angular.z)) {
    output.angular_velocity[0] = static_cast<float>(angular.x);
    output.angular_velocity[1] = static_cast<float>(-angular.y);
    output.angular_velocity[2] = static_cast<float>(-angular.z);
  } else {
    output.angular_velocity.fill(nan());
  }

  // VehicleOdometry carries only diagonal variances. The FLU->FRD transform
  // changes signs but does not permute axes, so the diagonal values are unchanged.
  constexpr std::array<std::size_t, 3> kPositionDiagonal{0, 7, 14};
  constexpr std::array<std::size_t, 3> kOrientationDiagonal{21, 28, 35};
  for (std::size_t i = 0; i < 3; ++i) {
    output.position_variance[i] =
      valid_variance_or_nan(input.pose.covariance[kPositionDiagonal[i]]);
    output.orientation_variance[i] =
      valid_variance_or_nan(input.pose.covariance[kOrientationDiagonal[i]]);
    output.velocity_variance[i] =
      valid_variance_or_nan(input.twist.covariance[kPositionDiagonal[i]]);
  }

  output.reset_counter = 0U;
  output.quality = 0;
  return output;
}

}  // namespace localization_bridge
