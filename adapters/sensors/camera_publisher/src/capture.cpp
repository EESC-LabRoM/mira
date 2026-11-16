#include "camera_publisher/capture.hpp"

#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/videoio.hpp>

namespace camera_publisher
{

namespace
{

// Thin adapter delegating VideoCaptureBackend straight to a real
// cv::VideoCapture. This is the only place production code touches OpenCV's
// VideoCapture type; everything else in this file works through the
// backend interface so it is exercised by fakes in tests.
class CvVideoCaptureBackend final : public VideoCaptureBackend
{
public:
  bool open(const std::string & device, int api_preference) override
  {
    return capture_.open(device, api_preference);
  }

  bool set(int prop_id, double value) override {return capture_.set(prop_id, value);}

  double get(int prop_id) const override {return capture_.get(prop_id);}

  bool read(cv::Mat & frame) override {return capture_.read(frame);}

  bool isOpened() const override {return capture_.isOpened();}

  void release() override {capture_.release();}

private:
  cv::VideoCapture capture_;
};

}  // namespace

double pack_fourcc(const std::string & fourcc)
{
  if (fourcc.size() != 4) {
    throw std::invalid_argument(
            "pixel_format must be exactly four characters, got \"" + fourcc + "\"");
  }
  int32_t packed = 0;
  for (int i = 0; i < 4; ++i) {
    packed |= static_cast<int32_t>(
      static_cast<unsigned char>(fourcc[static_cast<size_t>(i)])) << (8 * i);
  }
  return static_cast<double>(packed);
}

std::string unpack_fourcc(double packed_fourcc)
{
  const auto packed = static_cast<int32_t>(packed_fourcc);
  std::string fourcc(4, '\0');
  for (int i = 0; i < 4; ++i) {
    fourcc[static_cast<size_t>(i)] = static_cast<char>((packed >> (8 * i)) & 0xFF);
  }
  return fourcc;
}

VideoCaptureBackendFactory OpenCvCapture::default_backend_factory()
{
  return [] {return std::make_unique<CvVideoCaptureBackend>();};
}

OpenCvCapture::OpenCvCapture(VideoCaptureBackendFactory backend_factory)
: backend_factory_(std::move(backend_factory))
{
}

bool OpenCvCapture::open(const std::string & device, const CaptureMode & requested)
{
  // Validate before touching the backend: a malformed pixel_format is a
  // configuration mistake, not a hardware negotiation outcome, so it throws
  // rather than surfacing as an ordinary open() failure.
  const double requested_fourcc = pack_fourcc(requested.pixel_format);

  backend_ = backend_factory_();
  if (!backend_->open(device, cv::CAP_V4L2)) {
    backend_.reset();
    is_open_ = false;
    effective_mode_ = CaptureMode{};
    return false;
  }

  // Fourcc must be negotiated before dimensions/FPS: many V4L2 drivers only
  // expose a resolution/frame-rate's full mode list once the pixel format is
  // set, so setting size/FPS first can silently negotiate against the
  // driver's default format instead of the requested one.
  backend_->set(cv::CAP_PROP_FOURCC, requested_fourcc);
  backend_->set(cv::CAP_PROP_FRAME_WIDTH, requested.width);
  backend_->set(cv::CAP_PROP_FRAME_HEIGHT, requested.height);
  backend_->set(cv::CAP_PROP_FPS, requested.fps);

  // Read every property back rather than trusting the request: the driver is
  // free to substitute the nearest supported mode.
  effective_mode_ = CaptureMode{
    static_cast<int>(backend_->get(cv::CAP_PROP_FRAME_WIDTH)),
    static_cast<int>(backend_->get(cv::CAP_PROP_FRAME_HEIGHT)),
    backend_->get(cv::CAP_PROP_FPS),
    unpack_fourcc(backend_->get(cv::CAP_PROP_FOURCC))};
  is_open_ = true;
  return true;
}

ReadResult OpenCvCapture::read(cv::Mat & frame)
{
  if (!backend_ || !backend_->read(frame)) {
    return ReadResult::kFailure;
  }
  return frame.empty() ? ReadResult::kEmpty : ReadResult::kFrame;
}

void OpenCvCapture::close()
{
  if (backend_) {
    backend_->release();
    backend_.reset();
  }
  is_open_ = false;
  effective_mode_ = CaptureMode{};
}

bool OpenCvCapture::is_open() const
{
  return is_open_ && backend_ && backend_->isOpened();
}

CaptureMode OpenCvCapture::effective_mode() const
{
  return effective_mode_;
}

}  // namespace camera_publisher
