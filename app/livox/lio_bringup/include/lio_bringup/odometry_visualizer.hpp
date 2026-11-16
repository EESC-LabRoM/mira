#ifndef LIO_BRINGUP__ODOMETRY_VISUALIZER_HPP_
#define LIO_BRINGUP__ODOMETRY_VISUALIZER_HPP_

#include <cstddef>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace lio_bringup
{

struct VisualizationUpdate
{
  geometry_msgs::msg::TransformStamped transform;
  // False when the sample carried an unusable stamp (unset, or not newer than
  // the last accepted one): broadcasting it would freeze base_link.
  bool publish_transform{false};
  // False until the strip holds two points. RViz warns on a one-point
  // LINE_STRIP and draws nothing.
  bool publish_path{false};
};

VisualizationUpdate update_visualization(
  const nav_msgs::msg::Odometry & odometry,
  visualization_msgs::msg::Marker & path,
  std::size_t max_path_points);

}  // namespace lio_bringup

#endif  // LIO_BRINGUP__ODOMETRY_VISUALIZER_HPP_
