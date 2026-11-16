#include "localization_bridge/optitrack_converter.hpp"

#include <cmath>
#include <limits>

#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace localization_bridge
{
namespace
{
constexpr double kMinimumVelocityDtSeconds = 1e-4;
constexpr double kMaximumVelocityDtSeconds = 0.1;
constexpr double kMinimumHorizontalHeadingNorm = 1e-6;
constexpr float kOptitrackVariance = 1e-4F;

void set_unknown_velocity(px4_msgs::msg::VehicleOdometry & odometry)
{
  odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_UNKNOWN;
  odometry.velocity.fill(std::numeric_limits<float>::quiet_NaN());
}
}  // namespace

OptitrackConverter::OptitrackConverter(
  std::array<double, 3> body_offset_frd,
  bool publish_velocity)
: body_offset_frd_(body_offset_frd), publish_velocity_(publish_velocity)
{
  q_body_to_flu_.setRPY(0.0, 0.0, -M_PI / 2.0);
  q_body_to_flu_.normalize();
  q_flu_to_frd_.setRPY(M_PI, 0.0, 0.0);
  q_flu_to_frd_.normalize();
}

void OptitrackConverter::initialize_anchor(
  const tf2::Vector3 & position_world,
  const tf2::Quaternion & q_world_flu)
{
  anchor_world_ = position_world;
  const auto forward_world = tf2::quatRotate(q_world_flu, tf2::Vector3(1.0, 0.0, 0.0));
  tf2::Vector3 north_world(forward_world.x(), forward_world.y(), 0.0);
  if (north_world.length() < kMinimumHorizontalHeadingNorm) {
    north_world = tf2::Vector3(1.0, 0.0, 0.0);
  }
  north_world.normalize();

  const tf2::Vector3 down_world(0.0, 0.0, -1.0);
  const tf2::Vector3 east_world = down_world.cross(north_world);
  rotation_ned_from_world_.setValue(
    north_world.x(), north_world.y(), north_world.z(),
    east_world.x(), east_world.y(), east_world.z(),
    down_world.x(), down_world.y(), down_world.z());
  rotation_ned_from_world_.getRotation(q_ned_from_world_);
  q_ned_from_world_.normalize();
  initialized_ = true;
}

px4_msgs::msg::VehicleOdometry OptitrackConverter::convert(
  const geometry_msgs::msg::PoseStamped & pose,
  std::uint64_t publication_timestamp_us)
{
  const tf2::Vector3 position_world(
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
  tf2::Quaternion q_world_body;
  tf2::fromMsg(pose.pose.orientation, q_world_body);
  q_world_body.normalize();
  const auto q_world_flu = (q_world_body * q_body_to_flu_).normalized();

  if (!initialized_) {
    initialize_anchor(position_world, q_world_flu);
  }

  const tf2::Vector3 rigid_body_position_ned =
    rotation_ned_from_world_ * (position_world - anchor_world_);
  const auto q_ned_frd =
    (q_ned_from_world_ * q_world_flu * q_flu_to_frd_.inverse()).normalized();
  const tf2::Vector3 lever_frd(
    body_offset_frd_[0], body_offset_frd_[1], body_offset_frd_[2]);
  const tf2::Vector3 fc_position_ned =
    rigid_body_position_ned - tf2::quatRotate(q_ned_frd, lever_frd);

  const std::uint64_t sample_timestamp_us =
    static_cast<std::uint64_t>(pose.header.stamp.sec) * 1'000'000ULL +
    pose.header.stamp.nanosec / 1000ULL;

  px4_msgs::msg::VehicleOdometry odometry{};
  odometry.timestamp = publication_timestamp_us;
  odometry.timestamp_sample = sample_timestamp_us;
  odometry.pose_frame = px4_msgs::msg::VehicleOdometry::POSE_FRAME_FRD;
  odometry.position[0] = static_cast<float>(fc_position_ned.x());
  odometry.position[1] = static_cast<float>(fc_position_ned.y());
  odometry.position[2] = static_cast<float>(fc_position_ned.z());
  odometry.q[0] = static_cast<float>(q_ned_frd.w());
  odometry.q[1] = static_cast<float>(q_ned_frd.x());
  odometry.q[2] = static_cast<float>(q_ned_frd.y());
  odometry.q[3] = static_cast<float>(q_ned_frd.z());

  set_unknown_velocity(odometry);
  if (publish_velocity_ && previous_sample_timestamp_us_ > 0 &&
    sample_timestamp_us > previous_sample_timestamp_us_)
  {
    const double dt = static_cast<double>(sample_timestamp_us - previous_sample_timestamp_us_) * 1e-6;
    if (dt > kMinimumVelocityDtSeconds && dt < kMaximumVelocityDtSeconds) {
      const tf2::Vector3 velocity_ned =
        (fc_position_ned - previous_fc_position_ned_) * (1.0 / dt);
      odometry.velocity_frame = px4_msgs::msg::VehicleOdometry::VELOCITY_FRAME_FRD;
      odometry.velocity[0] = static_cast<float>(velocity_ned.x());
      odometry.velocity[1] = static_cast<float>(velocity_ned.y());
      odometry.velocity[2] = static_cast<float>(velocity_ned.z());
    }
  }

  odometry.angular_velocity.fill(std::numeric_limits<float>::quiet_NaN());
  odometry.position_variance.fill(kOptitrackVariance);
  odometry.orientation_variance.fill(kOptitrackVariance);
  odometry.velocity_variance.fill(std::numeric_limits<float>::quiet_NaN());

  previous_sample_timestamp_us_ = sample_timestamp_us;
  previous_fc_position_ned_ = fc_position_ned;
  return odometry;
}

}  // namespace localization_bridge
