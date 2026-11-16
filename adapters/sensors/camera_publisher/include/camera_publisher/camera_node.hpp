#ifndef CAMERA_PUBLISHER__CAMERA_NODE_HPP_
#define CAMERA_PUBLISHER__CAMERA_NODE_HPP_

#include <cstdint>
#include <memory>

#include <camera_info_manager/camera_info_manager.hpp>
#include <diagnostic_updater/diagnostic_updater.hpp>
#include <image_transport/image_transport.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/camera_info.hpp>

#include "camera_publisher/calibration.hpp"
#include "camera_publisher/capture.hpp"

namespace camera_publisher
{

enum class NodeState
{
  kStreaming,
  kRecovering,
};

class CameraNode : public rclcpp::Node
{
public:
  explicit CameraNode(
    std::unique_ptr<Capture> capture = nullptr,
    const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  ~CameraNode() override;

  CameraNode(const CameraNode &) = delete;
  CameraNode & operator=(const CameraNode &) = delete;

private:
  void declare_and_validate_parameters();
  void load_calibration();
  void open_and_validate_capture();
  void create_publishers();

  void validate_effective_mode(const CaptureMode & effective) const;

  void on_capture_timer();
  void on_reopen_timer();

  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat);

  std::string device_;
  std::string camera_name_;
  std::string frame_id_;
  std::string camera_info_url_;
  std::string backend_;
  CaptureMode requested_mode_{};
  bool invert_image_ = false;

  std::unique_ptr<Capture> capture_;
  std::unique_ptr<camera_info_manager::CameraInfoManager> info_manager_;
  sensor_msgs::msg::CameraInfo camera_info_;
  sensor_msgs::msg::CameraInfo rectified_camera_info_;

  std::unique_ptr<Rectifier> rectifier_;

  image_transport::CameraPublisher raw_pub_;
  image_transport::CameraPublisher rect_pub_;

  rclcpp::TimerBase::SharedPtr capture_timer_;
  rclcpp::TimerBase::SharedPtr reopen_timer_;

  diagnostic_updater::Updater diagnostic_updater_;

  NodeState state_ = NodeState::kStreaming;
  int consecutive_failures_ = 0;
  uint64_t successful_frames_ = 0;
  uint64_t failed_reads_ = 0;
  uint64_t reopen_attempts_ = 0;
  CaptureMode effective_mode_{};
};

}  // namespace camera_publisher

#endif  // CAMERA_PUBLISHER__CAMERA_NODE_HPP_
