#ifndef CAMERA_PUBLISHER__CAPTURE_HPP_
#define CAMERA_PUBLISHER__CAPTURE_HPP_

#include <functional>
#include <memory>
#include <string>

#include <opencv2/core.hpp>

namespace camera_publisher
{

struct CaptureMode
{
  int width;
  int height;
  double fps;
  std::string pixel_format;

  bool operator==(const CaptureMode & other) const
  {
    return width == other.width && height == other.height &&
           fps == other.fps && pixel_format == other.pixel_format;
  }
};

enum class ReadResult { kFrame, kEmpty, kFailure };

class Capture
{
public:
  virtual ~Capture() = default;
  virtual bool open(const std::string & device, const CaptureMode & requested) = 0;
  virtual ReadResult read(cv::Mat & frame) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  virtual CaptureMode effective_mode() const = 0;
};

class VideoCaptureBackend
{
public:
  virtual ~VideoCaptureBackend() = default;
  virtual bool open(const std::string & device, int api_preference) = 0;
  virtual bool set(int prop_id, double value) = 0;
  virtual double get(int prop_id) const = 0;
  virtual bool read(cv::Mat & frame) = 0;
  virtual bool isOpened() const = 0;
  virtual void release() = 0;
};

using VideoCaptureBackendFactory = std::function<std::unique_ptr<VideoCaptureBackend>()>;

double pack_fourcc(const std::string & fourcc);

std::string unpack_fourcc(double packed_fourcc);

class OpenCvCapture final : public Capture
{
public:
  explicit OpenCvCapture(VideoCaptureBackendFactory backend_factory = default_backend_factory());

  bool open(const std::string & device, const CaptureMode & requested) override;
  ReadResult read(cv::Mat & frame) override;
  void close() override;
  bool is_open() const override;
  CaptureMode effective_mode() const override;

private:
  static VideoCaptureBackendFactory default_backend_factory();

  VideoCaptureBackendFactory backend_factory_;
  std::unique_ptr<VideoCaptureBackend> backend_;
  CaptureMode effective_mode_{};
  bool is_open_ = false;
};

}  // namespace camera_publisher

#endif  // CAMERA_PUBLISHER__CAPTURE_HPP_
