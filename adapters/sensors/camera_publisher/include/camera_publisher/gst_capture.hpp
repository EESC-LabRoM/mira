#ifndef CAMERA_PUBLISHER__GST_CAPTURE_HPP_
#define CAMERA_PUBLISHER__GST_CAPTURE_HPP_

#include <gst/app/gstappsink.h>
#include <gst/gst.h>

#include <string>

#include "camera_publisher/capture.hpp"

namespace camera_publisher
{

// Captures CSI cameras through the Argus ISP (nvarguscamerasrc). The Tegra
// VI's raw V4L2 node only exposes unprocessed 10-bit Bayer with no
// debayer/AE/AWB, which OpenCvCapture's plain V4L2 path can't turn into a
// usable BGR frame, so CSI devices go through this GStreamer pipeline
// instead. `device` must be "csi://<sensor-id>"; `requested.pixel_format`
// is carried through unvalidated, since the pipeline always converts to
// BGR internally.
class GstCapture final : public Capture
{
public:
  GstCapture();
  ~GstCapture() override;

  GstCapture(const GstCapture &) = delete;
  GstCapture & operator=(const GstCapture &) = delete;

  bool open(const std::string & device, const CaptureMode & requested) override;
  ReadResult read(cv::Mat & frame) override;
  void close() override;
  bool is_open() const override;
  CaptureMode effective_mode() const override;

private:
  GstElement * pipeline_ = nullptr;
  GstAppSink * appsink_ = nullptr;
  CaptureMode effective_mode_{};
  bool is_open_ = false;
};

}  // namespace camera_publisher

#endif  // CAMERA_PUBLISHER__GST_CAPTURE_HPP_
