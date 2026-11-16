#include "camera_publisher/gst_capture.hpp"

#include <cmath>
#include <mutex>
#include <stdexcept>
#include <string>

namespace camera_publisher
{

namespace
{

constexpr char kDeviceScheme[] = "csi://";
constexpr guint64 kPullTimeoutNs = 1'000'000'000ULL;  // 1 s

void ensure_gst_initialized()
{
  static std::once_flag once;
  std::call_once(once, [] {gst_init(nullptr, nullptr);});
}

int parse_sensor_id(const std::string & device)
{
  const std::string scheme(kDeviceScheme);
  if (device.rfind(scheme, 0) != 0) {
    throw std::invalid_argument(
            "GstCapture: 'device' must be \"csi://<sensor-id>\", got '" + device + "'");
  }
  const std::string id_str = device.substr(scheme.size());
  try {
    std::size_t consumed = 0;
    const int sensor_id = std::stoi(id_str, &consumed);
    if (consumed != id_str.size() || sensor_id < 0) {
      throw std::invalid_argument("not a non-negative integer");
    }
    return sensor_id;
  } catch (const std::exception &) {
    throw std::invalid_argument(
            "GstCapture: 'device' sensor id must be a non-negative integer, got '" + device + "'");
  }
}

}  // namespace

GstCapture::GstCapture()
{
  ensure_gst_initialized();
}

GstCapture::~GstCapture()
{
  close();
}

bool GstCapture::open(const std::string & device, const CaptureMode & requested)
{
  const int sensor_id = parse_sensor_id(device);

  close();

  const std::string description =
    "nvarguscamerasrc sensor-id=" + std::to_string(sensor_id) + " ! "
    "video/x-raw(memory:NVMM),width=" + std::to_string(requested.width) +
    ",height=" + std::to_string(requested.height) +
    ",framerate=" + std::to_string(static_cast<int>(std::lround(requested.fps))) +
    "/1,format=NV12 ! "
    "nvvidconv ! video/x-raw,format=BGRx ! "
    "videoconvert ! video/x-raw,format=BGR ! "
    "appsink name=sink emit-signals=false sync=false max-buffers=1 drop=true";

  GError * error = nullptr;
  pipeline_ = gst_parse_launch(description.c_str(), &error);
  if (error != nullptr) {
    const std::string message = error->message;
    g_error_free(error);
    if (pipeline_ != nullptr) {
      gst_object_unref(pipeline_);
      pipeline_ = nullptr;
    }
    throw std::runtime_error("GstCapture: failed to build pipeline: " + message);
  }
  if (pipeline_ == nullptr) {
    return false;
  }

  appsink_ = GST_APP_SINK(gst_bin_get_by_name(GST_BIN(pipeline_), "sink"));
  if (appsink_ == nullptr) {
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
    return false;
  }

  if (gst_element_set_state(pipeline_, GST_STATE_PLAYING) == GST_STATE_CHANGE_FAILURE) {
    close();
    return false;
  }

  GstSample * sample = gst_app_sink_try_pull_sample(appsink_, 5 * GST_SECOND);
  if (sample == nullptr) {
    close();
    return false;
  }

  GstStructure * caps = gst_caps_get_structure(gst_sample_get_caps(sample), 0);
  int fps_numerator = 0;
  int fps_denominator = 1;
  gst_structure_get_int(caps, "width", &effective_mode_.width);
  gst_structure_get_int(caps, "height", &effective_mode_.height);
  gst_structure_get_fraction(caps, "framerate", &fps_numerator, &fps_denominator);
  effective_mode_.fps = static_cast<double>(fps_numerator) / fps_denominator;
  effective_mode_.pixel_format = "BGR3";
  gst_sample_unref(sample);
  is_open_ = true;
  return true;
}

ReadResult GstCapture::read(cv::Mat & frame)
{
  if (appsink_ == nullptr) {
    return ReadResult::kFailure;
  }

  GstSample * sample = gst_app_sink_try_pull_sample(appsink_, kPullTimeoutNs);
  if (sample == nullptr) {
    return ReadResult::kFailure;
  }

  GstBuffer * buffer = gst_sample_get_buffer(sample);
  GstCaps * caps = gst_sample_get_caps(sample);
  GstStructure * structure = gst_caps_get_structure(caps, 0);
  int width = 0;
  int height = 0;
  gst_structure_get_int(structure, "width", &width);
  gst_structure_get_int(structure, "height", &height);

  GstMapInfo map{};
  if (buffer == nullptr || !gst_buffer_map(buffer, &map, GST_MAP_READ)) {
    gst_sample_unref(sample);
    return ReadResult::kFailure;
  }

  const cv::Mat view(height, width, CV_8UC3, map.data);
  frame = view.clone();
  gst_buffer_unmap(buffer, &map);
  gst_sample_unref(sample);

  return frame.empty() ? ReadResult::kEmpty : ReadResult::kFrame;
}

void GstCapture::close()
{
  if (pipeline_ != nullptr) {
    gst_element_set_state(pipeline_, GST_STATE_NULL);
  }
  if (appsink_ != nullptr) {
    gst_object_unref(appsink_);
    appsink_ = nullptr;
  }
  if (pipeline_ != nullptr) {
    gst_object_unref(pipeline_);
    pipeline_ = nullptr;
  }
  is_open_ = false;
  effective_mode_ = CaptureMode{};
}

bool GstCapture::is_open() const
{
  return is_open_ && pipeline_ != nullptr;
}

CaptureMode GstCapture::effective_mode() const
{
  return effective_mode_;
}

}  // namespace camera_publisher
