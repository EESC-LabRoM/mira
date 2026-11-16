#pragma once

#include <array>
#include <cstdint>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "tf2/LinearMath/Matrix3x3.h"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Vector3.h"

namespace localization_bridge
{

class OptitrackConverter
{
public:
  explicit OptitrackConverter(
    std::array<double, 3> body_offset_frd,
    bool publish_velocity);

  px4_msgs::msg::VehicleOdometry convert(
    const geometry_msgs::msg::PoseStamped & pose,
    std::uint64_t publication_timestamp_us);

private:
  void initialize_anchor(const tf2::Vector3 & position_world, const tf2::Quaternion & q_world_flu);

  std::array<double, 3> body_offset_frd_{};
  bool publish_velocity_{true};
  bool initialized_{false};
  tf2::Quaternion q_body_to_flu_{0.0, 0.0, 0.0, 1.0};
  tf2::Quaternion q_flu_to_frd_{0.0, 0.0, 0.0, 1.0};
  tf2::Matrix3x3 rotation_ned_from_world_{tf2::Matrix3x3::getIdentity()};
  tf2::Quaternion q_ned_from_world_{0.0, 0.0, 0.0, 1.0};
  tf2::Vector3 anchor_world_{0.0, 0.0, 0.0};
  std::uint64_t previous_sample_timestamp_us_{0};
  tf2::Vector3 previous_fc_position_ned_{0.0, 0.0, 0.0};
};

}  // namespace localization_bridge
