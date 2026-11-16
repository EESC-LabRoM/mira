#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "localization_bridge/optitrack_converter.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/transform_broadcaster.h"

using std::placeholders::_1;

namespace localization_bridge
{

class OptitrackBridgeNode : public rclcpp::Node
{
public:
  OptitrackBridgeNode()
  : Node("optitrack_bridge_node")
  {
    const auto pose_topic = declare_parameter<std::string>("pose_topic", "/drone/pose");
    const std::array<double, 3> body_offset_frd{
      declare_parameter<double>("body_offset_x", 0.0),
      declare_parameter<double>("body_offset_y", 0.0),
      declare_parameter<double>("body_offset_z", 0.0),
    };
    const bool publish_velocity = declare_parameter<bool>("publish_velocity", true);
    publish_tf_ = declare_parameter<bool>("publish_tf", true);
    converter_ = std::make_unique<OptitrackConverter>(body_offset_frd, publish_velocity);

    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      pose_topic, rclcpp::SensorDataQoS(),
      std::bind(&OptitrackBridgeNode::on_pose, this, _1));

    rclcpp::QoS px4_qos(rclcpp::KeepLast(10));
    px4_qos.best_effort().durability_volatile();
    odometry_pub_ = create_publisher<px4_msgs::msg::VehicleOdometry>(
      "/fmu/in/vehicle_visual_odometry", px4_qos);
    if (publish_tf_) {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    }

    RCLCPP_INFO(
      get_logger(),
      "OptiTrack->PX4 bridge | pose_topic=%s | lever(FRD)=[%.3f %.3f %.3f] | "
      "waiting for first pose...",
      pose_topic.c_str(), body_offset_frd[0], body_offset_frd[1], body_offset_frd[2]);
  }

private:
  void on_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    const std::uint64_t timestamp_us =
      static_cast<std::uint64_t>(get_clock()->now().nanoseconds() / 1000);
    const auto odometry = converter_->convert(*msg, timestamp_us);
    odometry_pub_->publish(odometry);

    if (publish_tf_) {
      geometry_msgs::msg::TransformStamped transform;
      transform.header.stamp = msg->header.stamp;
      transform.header.frame_id = "odom_ned";
      transform.child_frame_id = "base_link_frd";
      transform.transform.translation.x = odometry.position[0];
      transform.transform.translation.y = odometry.position[1];
      transform.transform.translation.z = odometry.position[2];
      transform.transform.rotation.w = odometry.q[0];
      transform.transform.rotation.x = odometry.q[1];
      transform.transform.rotation.y = odometry.q[2];
      transform.transform.rotation.z = odometry.q[3];
      tf_broadcaster_->sendTransform(transform);
    }
  }

  std::unique_ptr<OptitrackConverter> converter_;
  bool publish_tf_{true};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Publisher<px4_msgs::msg::VehicleOdometry>::SharedPtr odometry_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

}  // namespace localization_bridge

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<localization_bridge::OptitrackBridgeNode>());
  rclcpp::shutdown();
  return 0;
}
