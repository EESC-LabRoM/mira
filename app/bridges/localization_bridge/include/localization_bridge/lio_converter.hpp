#pragma once

#include <cstdint>
#include <optional>

#include "nav_msgs/msg/odometry.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"

namespace localization_bridge
{

class LioConverter
{
public:
  explicit LioConverter(bool zero_initial_position = true);

  std::optional<px4_msgs::msg::VehicleOdometry> convert(
    const nav_msgs::msg::Odometry & odometry,
    std::uint64_t publication_timestamp_us);

private:
  bool zero_initial_position_{true};
  bool anchor_initialized_{false};
  double anchor_x_{0.0};
  double anchor_y_{0.0};
  double anchor_z_{0.0};
};

}  // namespace localization_bridge
