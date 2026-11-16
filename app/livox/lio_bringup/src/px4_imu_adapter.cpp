#include "lio_bringup/px4_imu_adapter.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <utility>

namespace lio_bringup
{
namespace
{

constexpr std::int32_t kMaximumExpectedAccelOffsetUs = 10000;
constexpr std::int64_t kMaximumTimesyncStepUs = 1000;
constexpr std::uint32_t kMaximumTimesyncRttUs = 20000;

}  // namespace


std::optional<std::uint64_t> accelerometer_timestamp_us(
  const px4_msgs::msg::SensorCombined & input)
{
  if (input.accelerometer_timestamp_relative ==
    px4_msgs::msg::SensorCombined::RELATIVE_TIMESTAMP_INVALID)
  {
    return std::nullopt;
  }
  const auto relative = static_cast<std::int64_t>(input.accelerometer_timestamp_relative);
  const auto gyro_timestamp = static_cast<std::int64_t>(input.timestamp);
  if (relative < -gyro_timestamp) {
    return std::nullopt;
  }
  return static_cast<std::uint64_t>(gyro_timestamp + relative);
}

sensor_msgs::msg::Imu sensor_combined_to_flu(
  const px4_msgs::msg::SensorCombined & input,
  const std::string & frame_id)
{
  sensor_msgs::msg::Imu output;
  constexpr std::uint64_t kNanosecondsPerMicrosecond = 1000U;
  constexpr std::uint64_t kNanosecondsPerSecond = 1000000000U;
  const std::uint64_t timestamp_ns = input.timestamp * kNanosecondsPerMicrosecond;

  output.header.stamp.sec = static_cast<std::int32_t>(timestamp_ns / kNanosecondsPerSecond);
  output.header.stamp.nanosec = static_cast<std::uint32_t>(timestamp_ns % kNanosecondsPerSecond);
  output.header.frame_id = frame_id;

  // SensorCombined is already corrected for PX4 board rotation and expressed
  // in vehicle FRD. ROS base_link is FLU: preserve X, negate Y and Z.
  output.angular_velocity.x = input.gyro_rad[0];
  output.angular_velocity.y = -input.gyro_rad[1];
  output.angular_velocity.z = -input.gyro_rad[2];
  output.linear_acceleration.x = input.accelerometer_m_s2[0];
  output.linear_acceleration.y = -input.accelerometer_m_s2[1];
  output.linear_acceleration.z = -input.accelerometer_m_s2[2];

  // SensorCombined carries neither attitude nor measurement covariance.
  output.orientation_covariance[0] = -1.0;
  output.angular_velocity_covariance[0] = -1.0;
  output.linear_acceleration_covariance[0] = -1.0;
  return output;
}

Px4ImuAdapter::Px4ImuAdapter(const rclcpp::NodeOptions & options)
: Node("px4_imu_adapter", options),
  frame_id_(declare_parameter<std::string>("frame_id", "base_link"))
{
  // FAST-LIO2 subscribes with the default RELIABLE profile, matching
  // livox_ros_driver2's /livox/imu publisher. A SENSOR_DATA (BEST_EFFORT)
  // publisher is QoS-incompatible and silently delivers nothing. The depth
  // covers a full LiDAR sweep of 200 Hz IMU samples.
  publisher_ = create_publisher<sensor_msgs::msg::Imu>(
    "~/imu_out", rclcpp::QoS(rclcpp::KeepLast(200)));
  subscription_ = create_subscription<px4_msgs::msg::SensorCombined>(
    "~/sensor_combined_in", rclcpp::SensorDataQoS(),
    std::bind(&Px4ImuAdapter::on_sensor_combined, this, std::placeholders::_1));
  selection_subscription_ = create_subscription<px4_msgs::msg::SensorSelection>(
    "~/sensor_selection_in", rclcpp::SensorDataQoS(),
    std::bind(&Px4ImuAdapter::on_sensor_selection, this, std::placeholders::_1));
  sensors_status_subscription_ = create_subscription<px4_msgs::msg::SensorsStatusImu>(
    "~/sensors_status_imu_in", rclcpp::SensorDataQoS(),
    std::bind(&Px4ImuAdapter::on_sensors_status, this, std::placeholders::_1));
  vehicle_imu_status_subscription_ = create_subscription<px4_msgs::msg::VehicleImuStatus>(
    "~/vehicle_imu_status_in", rclcpp::SensorDataQoS(),
    std::bind(&Px4ImuAdapter::on_vehicle_imu_status, this, std::placeholders::_1));
  timesync_subscription_ = create_subscription<px4_msgs::msg::TimesyncStatus>(
    "~/timesync_status_in", rclcpp::SensorDataQoS(),
    std::bind(&Px4ImuAdapter::on_timesync_status, this, std::placeholders::_1));
}

void Px4ImuAdapter::on_sensor_combined(
  px4_msgs::msg::SensorCombined::ConstSharedPtr input)
{
  const auto accel_timestamp = accelerometer_timestamp_us(*input);
  if (!accel_timestamp) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "SensorCombined accelerometer timestamp is invalid");
  } else if (
    std::abs(input->accelerometer_timestamp_relative) >
    kMaximumExpectedAccelOffsetUs)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "Accelerometer/gyro sample offset is %d us",
      input->accelerometer_timestamp_relative);
  }
  // sensor_msgs/Imu has one stamp. It represents the gyro sample time; the
  // accelerometer's distinct time is monitored above and is never replaced by
  // callback arrival time.
  publisher_->publish(sensor_combined_to_flu(*input, frame_id_));
}

void Px4ImuAdapter::on_sensor_selection(
  px4_msgs::msg::SensorSelection::ConstSharedPtr input)
{
  const bool first = !selected_accel_id_ || !selected_gyro_id_;
  const bool changed =
    selected_accel_id_ != input->accel_device_id ||
    selected_gyro_id_ != input->gyro_device_id;
  if (first) {
    RCLCPP_INFO(
      get_logger(), "PX4 selected accel device %u and gyro device %u",
      input->accel_device_id, input->gyro_device_id);
  } else if (changed) {
    RCLCPP_WARN(
      get_logger(),
      "PX4 IMU selection changed: accel %u -> %u, gyro %u -> %u",
      *selected_accel_id_, input->accel_device_id,
      *selected_gyro_id_, input->gyro_device_id);
  }
  selected_accel_id_ = input->accel_device_id;
  selected_gyro_id_ = input->gyro_device_id;
}

void Px4ImuAdapter::on_sensors_status(
  px4_msgs::msg::SensorsStatusImu::ConstSharedPtr input)
{
  if (
    selected_accel_id_ &&
    input->accel_device_id_primary != *selected_accel_id_)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "SensorSelection accel %u disagrees with SensorsStatusImu primary %u",
      *selected_accel_id_, input->accel_device_id_primary);
  }
  if (
    selected_gyro_id_ &&
    input->gyro_device_id_primary != *selected_gyro_id_)
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "SensorSelection gyro %u disagrees with SensorsStatusImu primary %u",
      *selected_gyro_id_, input->gyro_device_id_primary);
  }

  for (std::size_t i = 0; i < input->accel_device_ids.size(); ++i) {
    if (
      input->accel_device_ids[i] != 0U &&
      !input->accel_healthy[i])
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "PX4 accelerometer %u unhealthy; inconsistency %.4f m/s^2",
        input->accel_device_ids[i], input->accel_inconsistency_m_s_s[i]);
    }
  }
  for (std::size_t i = 0; i < input->gyro_device_ids.size(); ++i) {
    if (
      input->gyro_device_ids[i] != 0U &&
      !input->gyro_healthy[i])
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "PX4 gyro %u unhealthy; inconsistency %.4f rad/s",
        input->gyro_device_ids[i], input->gyro_inconsistency_rad_s[i]);
    }
  }
}

void Px4ImuAdapter::on_vehicle_imu_status(
  px4_msgs::msg::VehicleImuStatus::ConstSharedPtr input)
{
  if (
    selected_accel_id_ && selected_gyro_id_ &&
    input->accel_device_id == *selected_accel_id_ &&
    input->gyro_device_id == *selected_gyro_id_)
  {
    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 10000,
      "Selected PX4 IMU accel=%u gyro=%u rates=%.1f/%.1f Hz vibration=%.4f m/s^2, %.4f rad/s",
      input->accel_device_id, input->gyro_device_id,
      input->accel_rate_hz, input->gyro_rate_hz,
      input->accel_vibration_metric, input->gyro_vibration_metric);
  }
}

void Px4ImuAdapter::on_timesync_status(
  px4_msgs::msg::TimesyncStatus::ConstSharedPtr input)
{
  if (input->source_protocol != px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "PX4 timesync source is %u, expected DDS (%u)",
      input->source_protocol,
      px4_msgs::msg::TimesyncStatus::SOURCE_PROTOCOL_DDS);
  }
  if (
    estimated_timesync_offset_us_ &&
    std::abs(input->estimated_offset - *estimated_timesync_offset_us_) >
    kMaximumTimesyncStepUs)
  {
    RCLCPP_WARN(
      get_logger(), "PX4 estimated timesync offset jumped by %ld us",
      static_cast<long>(input->estimated_offset - *estimated_timesync_offset_us_));
  }
  if (input->round_trip_time > kMaximumTimesyncRttUs) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000,
      "PX4 timesync round-trip time is %u us", input->round_trip_time);
  }
  estimated_timesync_offset_us_ = input->estimated_offset;
}

}  // namespace lio_bringup

#ifndef LIO_BRINGUP_PX4_IMU_ADAPTER_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lio_bringup::Px4ImuAdapter>());
  rclcpp::shutdown();
  return 0;
}
#endif
