#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "localization_bridge/lio_converter.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "rclcpp/rclcpp.hpp"

namespace localization_bridge
{

class LioBridgeNode : public rclcpp::Node
{
public:
  LioBridgeNode()
  : Node("lio_px4_bridge_node")
  {
    const auto input_topic = declare_parameter<std::string>("input_topic", "/lio/odometry");
    const auto output_topic = declare_parameter<std::string>(
      "output_topic", "/fmu/in/vehicle_visual_odometry");
    expected_parent_frame_ = declare_parameter<std::string>("expected_parent_frame", "odom");
    expected_child_frame_ = declare_parameter<std::string>("expected_child_frame", "base_link");
    const bool zero_initial_position = declare_parameter<bool>("zero_initial_position", true);

    converter_ = std::make_unique<LioConverter>(zero_initial_position);

    subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      input_topic, rclcpp::SensorDataQoS(),
      std::bind(&LioBridgeNode::on_odometry, this, std::placeholders::_1));

    rclcpp::QoS px4_qos(rclcpp::KeepLast(10));
    px4_qos.best_effort().durability_volatile();
    publisher_ = create_publisher<px4_msgs::msg::VehicleOdometry>(output_topic, px4_qos);

    RCLCPP_INFO(
      get_logger(),
      "LIO->PX4 bridge | %s (%s -> %s, FLU) -> %s (local FRD)",
      input_topic.c_str(), expected_parent_frame_.c_str(), expected_child_frame_.c_str(),
      output_topic.c_str());
  }

private:
  void on_odometry(const nav_msgs::msg::Odometry::ConstSharedPtr input)
  {
    if (input->header.frame_id != expected_parent_frame_ ||
      input->child_frame_id != expected_child_frame_)
    {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Dropping odometry with frames '%s' -> '%s'; expected '%s' -> '%s'",
        input->header.frame_id.c_str(), input->child_frame_id.c_str(),
        expected_parent_frame_.c_str(), expected_child_frame_.c_str());
      return;
    }

    const auto now_ns = get_clock()->now().nanoseconds();
    if (now_ns <= 0) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000, "Cannot publish with an invalid ROS clock");
      return;
    }

    const auto output = converter_->convert(*input, static_cast<std::uint64_t>(now_ns / 1000));
    if (!output) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Dropping odometry with an invalid stamp, position, or quaternion");
      return;
    }
    publisher_->publish(*output);
  }

  std::string expected_parent_frame_;
  std::string expected_child_frame_;
  std::unique_ptr<LioConverter> converter_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr publisher_;
};

}  // namespace localization_bridge

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<localization_bridge::LioBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
