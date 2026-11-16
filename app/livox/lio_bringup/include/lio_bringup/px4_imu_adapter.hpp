#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include <px4_msgs/msg/sensor_combined.hpp>
#include <px4_msgs/msg/sensor_selection.hpp>
#include <px4_msgs/msg/sensors_status_imu.hpp>
#include <px4_msgs/msg/timesync_status.hpp>
#include <px4_msgs/msg/vehicle_imu_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace lio_bringup
{

sensor_msgs::msg::Imu sensor_combined_to_flu(
  const px4_msgs::msg::SensorCombined & input,
  const std::string & frame_id);
std::optional<std::uint64_t> accelerometer_timestamp_us(
  const px4_msgs::msg::SensorCombined & input);


class Px4ImuAdapter : public rclcpp::Node
{
public:
  explicit Px4ImuAdapter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void on_sensor_combined(px4_msgs::msg::SensorCombined::ConstSharedPtr input);
  void on_sensor_selection(px4_msgs::msg::SensorSelection::ConstSharedPtr input);
  void on_sensors_status(px4_msgs::msg::SensorsStatusImu::ConstSharedPtr input);
  void on_vehicle_imu_status(px4_msgs::msg::VehicleImuStatus::ConstSharedPtr input);
  void on_timesync_status(px4_msgs::msg::TimesyncStatus::ConstSharedPtr input);

  std::string frame_id_;
  std::optional<std::uint32_t> selected_accel_id_;
  std::optional<std::uint32_t> selected_gyro_id_;
  std::optional<std::int64_t> estimated_timesync_offset_us_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr subscription_;
  rclcpp::Subscription<px4_msgs::msg::SensorSelection>::SharedPtr selection_subscription_;
  rclcpp::Subscription<px4_msgs::msg::SensorsStatusImu>::SharedPtr sensors_status_subscription_;
  rclcpp::Subscription<px4_msgs::msg::VehicleImuStatus>::SharedPtr
    vehicle_imu_status_subscription_;
  rclcpp::Subscription<px4_msgs::msg::TimesyncStatus>::SharedPtr timesync_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
};

}  // namespace lio_bringup
