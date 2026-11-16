#ifndef CAMERA_PUBLISHER__CALIBRATION_HPP_
#define CAMERA_PUBLISHER__CALIBRATION_HPP_

#include <opencv2/core.hpp>

#include <sensor_msgs/msg/camera_info.hpp>

#include <vpi/Image.h>
#include <vpi/Stream.h>
#include <vpi/Types.h>

namespace camera_publisher
{

void validate_calibration(
  const sensor_msgs::msg::CameraInfo & info, int width, int height);

class Rectifier
{
public:
  explicit Rectifier(const sensor_msgs::msg::CameraInfo & info);
  ~Rectifier();

  Rectifier(const Rectifier &) = delete;
  Rectifier & operator=(const Rectifier &) = delete;

  void rectify(const cv::Mat & src, cv::Mat & dst) const;

  const sensor_msgs::msg::CameraInfo & camera_info() const {return info_;}

  /// True when undistortion runs on the GPU via VPI rather than cv::remap.
  bool accelerated() const {return vpi_ready_;}

private:
  /// Builds the VPI remap payload. Returns false if VPI is unavailable or the
  /// distortion model is not one VPI can express, leaving the CPU path in use.
  bool init_vpi();
  void release_vpi();

  sensor_msgs::msg::CameraInfo info_;
  cv::Mat map1_;
  cv::Mat map2_;

  // cv::remap costs ~40 ms of CPU per 1640x1232 frame because it fans out over
  // four threads; the same warp on VPI's CUDA backend costs ~4 ms of CPU and
  // matches the OpenCV result to 0.26/255. Kept as a fallback all the same.
  bool vpi_ready_{false};
  VPIStream vpi_stream_{nullptr};
  VPIPayload vpi_payload_{nullptr};
  VPIImage vpi_src_{nullptr};
  VPIImage vpi_dst_{nullptr};
  cv::Mat vpi_src_binding_;
  cv::Mat vpi_dst_binding_;
};

}  // namespace camera_publisher

#endif  // CAMERA_PUBLISHER__CALIBRATION_HPP_
