#include "lio_bringup/odometry_visualizer.hpp"

#include <memory>
#include <stdexcept>

#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace lio_bringup
{

namespace
{

int64_t stamp_nanoseconds(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}

}  // namespace

VisualizationUpdate update_visualization(
  const nav_msgs::msg::Odometry & odometry,
  visualization_msgs::msg::Marker & path,
  std::size_t max_path_points)
{
  if (odometry.header.frame_id != "odom") {
    throw std::invalid_argument("odometry header.frame_id must be 'odom'");
  }
  if (odometry.child_frame_id != "base_link") {
    throw std::invalid_argument("odometry child_frame_id must be 'base_link'");
  }
  if (max_path_points == 0) {
    throw std::invalid_argument("max_path_points must be positive");
  }

  VisualizationUpdate update;

  // A zero stamp is unusable, and a stamp that is not newer than the last
  // accepted one is dropped by the tf2 buffer. Neither is broadcast, and
  // neither is appended to the strip.
  const int64_t stamp = stamp_nanoseconds(odometry.header.stamp);
  if (stamp <= 0) {
    return update;
  }
  if (!path.points.empty() && stamp <= stamp_nanoseconds(path.header.stamp)) {
    return update;
  }

  update.transform.header = odometry.header;
  update.transform.child_frame_id = odometry.child_frame_id;
  update.transform.transform.translation.x = odometry.pose.pose.position.x;
  update.transform.transform.translation.y = odometry.pose.pose.position.y;
  update.transform.transform.translation.z = odometry.pose.pose.position.z;
  update.transform.transform.rotation = odometry.pose.pose.orientation;

  path.header = odometry.header;
  path.ns = "odom_path";
  path.type = visualization_msgs::msg::Marker::LINE_STRIP;
  path.action = visualization_msgs::msg::Marker::ADD;
  path.pose.orientation.w = 1.0;
  path.scale.x = 0.02;
  path.color.g = 1.0F;
  path.color.a = 1.0F;

  geometry_msgs::msg::Point point;
  point.x = odometry.pose.pose.position.x;
  point.y = odometry.pose.pose.position.y;
  point.z = odometry.pose.pose.position.z;
  path.points.push_back(point);
  if (path.points.size() > max_path_points) {
    path.points.erase(path.points.begin(), path.points.begin() +
      static_cast<std::ptrdiff_t>(path.points.size() - max_path_points));
  }
  update.publish_transform = true;
  update.publish_path = path.points.size() >= 2;
  return update;
}

#ifndef LIO_BRINGUP_ODOMETRY_VISUALIZER_NO_MAIN
class OdometryVisualizer : public rclcpp::Node
{
public:
  OdometryVisualizer()
  : Node("lio_odometry_visualizer"),
    max_path_points_(300),
    tf_broadcaster_(std::make_unique<tf2_ros::TransformBroadcaster>(*this))
  {
    path_publisher_ = create_publisher<visualization_msgs::msg::Marker>(
      "/lio/path", rclcpp::QoS(1).reliable().transient_local());
    odometry_subscription_ = create_subscription<nav_msgs::msg::Odometry>(
      "/lio/odometry", rclcpp::SensorDataQoS(),
      [this](const nav_msgs::msg::Odometry::SharedPtr message) {
        try {
          const auto update = update_visualization(
            *message, path_, max_path_points_);
          if (!update.publish_transform) {
            RCLCPP_WARN_THROTTLE(
              get_logger(), *get_clock(), 5000,
              "dropping /lio/odometry sample with an unusable header stamp");
            return;
          }
          tf_broadcaster_->sendTransform(update.transform);
          if (update.publish_path) {
            path_publisher_->publish(path_);
          }
        } catch (const std::invalid_argument & error) {
          RCLCPP_ERROR_THROTTLE(
            get_logger(), *get_clock(), 5000, "%s", error.what());
        }
      });
  }

private:
  std::size_t max_path_points_;
  visualization_msgs::msg::Marker path_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr path_publisher_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_subscription_;
};
#endif

}  // namespace lio_bringup

#ifndef LIO_BRINGUP_ODOMETRY_VISUALIZER_NO_MAIN
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<lio_bringup::OdometryVisualizer>());
  rclcpp::shutdown();
  return 0;
}
#endif
