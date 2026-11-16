#include "camera_publisher/camera_node.hpp"

#include <memory>

#include <chrono>
#include <cmath>
#include <regex>
#include <stdexcept>
#include <string>
#include <utility>

#include <camera_calibration_parsers/parse.hpp>
#include <cv_bridge/cv_bridge.h>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <opencv2/imgproc.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/header.hpp>

#include "camera_publisher/gst_capture.hpp"

namespace camera_publisher
{

namespace
{

constexpr int kConsecutiveFailureThreshold = 3;

constexpr double kFpsToleranceHz = 0.05;

constexpr double kReopenPeriodSeconds = 1.0;
constexpr double kDiagnosticPeriodSeconds = 1.0;

}  // namespace

CameraNode::CameraNode(std::unique_ptr<Capture> capture, const rclcpp::NodeOptions & options)
: rclcpp::Node("camera_node", options),
  capture_(std::move(capture)),
  diagnostic_updater_(this, kDiagnosticPeriodSeconds)
{
  declare_and_validate_parameters();
  load_calibration();
  open_and_validate_capture();
  create_publishers();

  diagnostic_updater_.setHardwareID(device_);
  diagnostic_updater_.add("camera", this, &CameraNode::produce_diagnostics);

  const double capture_period_seconds = 1.0 / effective_mode_.fps;
  capture_timer_ = create_wall_timer(
    std::chrono::duration<double>(capture_period_seconds),
    [this] {on_capture_timer();});
  reopen_timer_ = create_wall_timer(
    std::chrono::duration<double>(kReopenPeriodSeconds),
    [this] {on_reopen_timer();});
}

CameraNode::~CameraNode()
{
  if (capture_timer_) {
    capture_timer_->cancel();
  }
  if (reopen_timer_) {
    reopen_timer_->cancel();
  }
  if (capture_ && capture_->is_open()) {
    capture_->close();
  }
}

void CameraNode::declare_and_validate_parameters()
{
  device_ = declare_parameter<std::string>("device", "");
  camera_name_ = declare_parameter<std::string>("camera_name", "");
  frame_id_ = declare_parameter<std::string>("frame_id", "");
  camera_info_url_ = declare_parameter<std::string>("camera_info_url", "");
  requested_mode_.width = declare_parameter<int>("width", 0);
  requested_mode_.height = declare_parameter<int>("height", 0);
  requested_mode_.fps = declare_parameter<double>("fps", 0.0);
  requested_mode_.pixel_format = declare_parameter<std::string>("pixel_format", "");
  invert_image_ = declare_parameter<bool>("invert_image", false);
  backend_ = declare_parameter<std::string>("backend", "v4l2");

  if (backend_ != "v4l2" && backend_ != "gstreamer") {
    throw std::invalid_argument(
            "CameraNode: 'backend' must be 'v4l2' or 'gstreamer', got '" + backend_ + "'");
  }
  if (device_.empty()) {
    throw std::invalid_argument("CameraNode: 'device' parameter must not be empty");
  }
  static const std::regex kNumericDevicePattern(R"(^/dev/video[0-9]+$)");
  if (std::regex_match(device_, kNumericDevicePattern)) {
    throw std::invalid_argument(
            "CameraNode: 'device' must be a stable /dev/v4l/by-id/... path, not '" + device_ +
            "'");
  }
  if (camera_name_.empty()) {
    throw std::invalid_argument("CameraNode: 'camera_name' parameter must not be empty");
  }
  if (frame_id_.empty()) {
    throw std::invalid_argument("CameraNode: 'frame_id' parameter must not be empty");
  }
  if (camera_info_url_.empty()) {
    throw std::invalid_argument("CameraNode: 'camera_info_url' parameter must not be empty");
  }
  if (requested_mode_.width <= 0 || requested_mode_.height <= 0) {
    throw std::invalid_argument("CameraNode: 'width' and 'height' parameters must be positive");
  }
  if (!(requested_mode_.fps > 0.0)) {
    throw std::invalid_argument("CameraNode: 'fps' parameter must be positive");
  }
  if (requested_mode_.pixel_format.size() != 4) {
    throw std::invalid_argument(
            "CameraNode: 'pixel_format' must be exactly four characters, got '" +
            requested_mode_.pixel_format + "'");
  }
}

void CameraNode::load_calibration()
{
  info_manager_ = std::make_unique<camera_info_manager::CameraInfoManager>(
    this, camera_name_, camera_info_url_);
  if (!info_manager_->isCalibrated()) {
    throw std::runtime_error("CameraNode: camera calibration is missing or invalid");
  }
  camera_info_ = info_manager_->getCameraInfo();
  rectified_camera_info_ = camera_info_;
  rectified_camera_info_.d.assign(camera_info_.d.size(), 0.0);
  rectified_camera_info_.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  rectified_camera_info_.k = {
    camera_info_.p[0], camera_info_.p[1], camera_info_.p[2],
    camera_info_.p[4], camera_info_.p[5], camera_info_.p[6],
    camera_info_.p[8], camera_info_.p[9], camera_info_.p[10]};

  std::string resolved_path = info_manager_->resolveURL(camera_info_url_, camera_name_);
  constexpr char kFileScheme[] = "file://";
  if (resolved_path.rfind(kFileScheme, 0) == 0) {
    resolved_path.erase(0, std::string(kFileScheme).size());
  }
  std::string parsed_camera_name;
  sensor_msgs::msg::CameraInfo parsed_info;
  if (camera_calibration_parsers::readCalibration(resolved_path, parsed_camera_name, parsed_info) &&
    !parsed_camera_name.empty() && parsed_camera_name != camera_name_)
  {
    throw std::invalid_argument(
            "CameraNode: calibration file camera_name '" + parsed_camera_name +
            "' does not match configured camera_name '" + camera_name_ + "'");
  }
}

void CameraNode::validate_effective_mode(const CaptureMode & effective) const
{
  if (effective.width != requested_mode_.width || effective.height != requested_mode_.height) {
    throw std::invalid_argument(
            "CameraNode: effective capture resolution " + std::to_string(effective.width) + "x" +
            std::to_string(effective.height) + " does not match configured " +
            std::to_string(requested_mode_.width) + "x" +
            std::to_string(requested_mode_.height));
  }
  if (effective.pixel_format != requested_mode_.pixel_format) {
    throw std::invalid_argument(
            "CameraNode: effective pixel format '" + effective.pixel_format +
            "' does not match configured '" + requested_mode_.pixel_format + "'");
  }
  if (std::abs(effective.fps - requested_mode_.fps) > kFpsToleranceHz) {
    throw std::invalid_argument(
            "CameraNode: effective FPS " + std::to_string(effective.fps) +
            " differs from configured " + std::to_string(requested_mode_.fps) +
            " by more than the " + std::to_string(kFpsToleranceHz) + " Hz tolerance");
  }
}

void CameraNode::open_and_validate_capture()
{
  if (!capture_) {
    capture_ = backend_ == "gstreamer" ?
      std::unique_ptr<Capture>(std::make_unique<GstCapture>()) :
      std::unique_ptr<Capture>(std::make_unique<OpenCvCapture>());
  }

  if (!capture_->open(device_, requested_mode_)) {
    throw std::runtime_error("CameraNode: failed to open capture device '" + device_ + "'");
  }

  try {
    const CaptureMode effective = capture_->effective_mode();
    RCLCPP_INFO(
      get_logger(),
      "camera '%s': requested %dx%d @ %.3f fps '%s'; effective %dx%d @ %.3f fps '%s'",
      device_.c_str(),
      requested_mode_.width, requested_mode_.height, requested_mode_.fps,
      requested_mode_.pixel_format.c_str(),
      effective.width, effective.height, effective.fps, effective.pixel_format.c_str());

    validate_effective_mode(effective);
    validate_calibration(camera_info_, effective.width, effective.height);
    effective_mode_ = effective;

    rectifier_ = std::make_unique<Rectifier>(camera_info_);
    RCLCPP_INFO(
      get_logger(), "camera '%s': undistortion running on %s",
      device_.c_str(), rectifier_->accelerated() ? "GPU (VPI/CUDA)" : "CPU (cv::remap)");
  } catch (...) {
    capture_->close();
    throw;
  }
}

void CameraNode::create_publishers()
{
  const rmw_qos_profile_t qos = rclcpp::SensorDataQoS().keep_last(2).get_rmw_qos_profile();
  raw_pub_ = image_transport::create_camera_publisher(this, "image_raw", qos);
  rect_pub_ = image_transport::create_camera_publisher(this, "rect/image_rect", qos);
}

void CameraNode::on_capture_timer()
{
  if (state_ != NodeState::kStreaming) {
    return;
  }

  cv::Mat frame;
  const ReadResult result = capture_->read(frame);
  if (result != ReadResult::kFrame) {
    ++failed_reads_;
    ++consecutive_failures_;
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "camera '%s': capture read %s", device_.c_str(),
      result == ReadResult::kEmpty ? "returned an empty frame" : "failed");

    if (consecutive_failures_ >= kConsecutiveFailureThreshold) {
      capture_->close();
      state_ = NodeState::kRecovering;
      consecutive_failures_ = 0;
      RCLCPP_ERROR(
        get_logger(),
        "camera '%s': closed after %d consecutive failed reads; entering recovery",
        device_.c_str(), kConsecutiveFailureThreshold);
    }
    return;
  }

  consecutive_failures_ = 0;
  ++successful_frames_;

  // Lazy publishing: rectifying and serialising a 1640x1232 BGR frame costs
  // several cores, so do neither unless something is actually listening. The
  // frame is still read every tick to keep the pipeline flowing and to let
  // failures surface.
  const bool want_raw = raw_pub_.getNumSubscribers() > 0;
  const bool want_rect = rect_pub_.getNumSubscribers() > 0;
  if (!want_raw && !want_rect) {
    return;
  }

  if (invert_image_) {
    cv::rotate(frame, frame, cv::ROTATE_180);
  }

  std_msgs::msg::Header header;
  header.stamp = now();
  header.frame_id = frame_id_;

  if (want_raw) {
    auto info = std::make_shared<sensor_msgs::msg::CameraInfo>(camera_info_);
    info->header = header;
    // The ConstSharedPtr overload hands the message straight to the publisher
    // instead of copying six megabytes through the const-reference one.
    raw_pub_.publish(
      cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, frame).toImageMsg(), info);
  }

  if (want_rect) {
    cv::Mat rectified;
    rectifier_->rectify(frame, rectified);
    auto rect_info = std::make_shared<sensor_msgs::msg::CameraInfo>(rectified_camera_info_);
    rect_info->header = header;
    rect_pub_.publish(
      cv_bridge::CvImage(header, sensor_msgs::image_encodings::BGR8, rectified).toImageMsg(),
      rect_info);
  }
}

void CameraNode::on_reopen_timer()
{
  if (state_ != NodeState::kRecovering) {
    return;
  }

  ++reopen_attempts_;
  if (!capture_->open(device_, requested_mode_)) {
    return;
  }

  const CaptureMode effective = capture_->effective_mode();
  RCLCPP_INFO(
    get_logger(),
    "camera '%s': reopened, requested %dx%d @ %.3f fps '%s'; effective %dx%d @ %.3f fps '%s'",
    device_.c_str(),
    requested_mode_.width, requested_mode_.height, requested_mode_.fps,
    requested_mode_.pixel_format.c_str(),
    effective.width, effective.height, effective.fps, effective.pixel_format.c_str());

  try {
    validate_effective_mode(effective);
    validate_calibration(camera_info_, effective.width, effective.height);
  } catch (const std::exception & e) {
    capture_->close();
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "camera '%s': reopened but mode revalidation failed, staying in recovery: %s",
      device_.c_str(), e.what());
    return;
  }

  effective_mode_ = effective;
  state_ = NodeState::kStreaming;
}

void CameraNode::produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  stat.add("state", state_ == NodeState::kStreaming ? "streaming" : "recovering");
  stat.add("successful_frames", successful_frames_);
  stat.add("failed_reads", failed_reads_);
  stat.add("reopen_attempts", reopen_attempts_);
  stat.add("effective_width", effective_mode_.width);
  stat.add("effective_height", effective_mode_.height);
  stat.add("effective_fps", effective_mode_.fps);
  stat.add("pixel_format", effective_mode_.pixel_format);

  if (state_ == NodeState::kRecovering) {
    stat.summary(
      diagnostic_msgs::msg::DiagnosticStatus::ERROR, "recovering: attempting periodic reopen");
  } else if (consecutive_failures_ > 0) {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::WARN, "isolated read failure");
  } else {
    stat.summary(diagnostic_msgs::msg::DiagnosticStatus::OK, "streaming");
  }
}

}  // namespace camera_publisher
