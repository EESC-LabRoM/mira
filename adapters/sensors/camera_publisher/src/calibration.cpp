#include "camera_publisher/calibration.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <vpi/LensDistortionModels.h>
#include <vpi/OpenCVInterop.hpp>
#include <vpi/WarpMap.h>
#include <vpi/algo/Remap.h>

namespace camera_publisher
{
namespace
{

constexpr std::array<std::pair<const char *, std::size_t>, 3> kKnownDistortionModels{{
    {"plumb_bob", 5},
    {"rational_polynomial", 8},
    {"equidistant", 4},
  }};

bool all_finite(const double * data, std::size_t count)
{
  for (std::size_t i = 0; i < count; ++i) {
    if (!std::isfinite(data[i])) {
      return false;
    }
  }
  return true;
}

}  // namespace

void validate_calibration(
  const sensor_msgs::msg::CameraInfo & info, int width, int height)
{
  if (width <= 0 || height <= 0) {
    throw std::invalid_argument(
            "validate_calibration: effective capture dimensions must be positive");
  }
  if (info.width == 0 || info.height == 0) {
    throw std::invalid_argument("validate_calibration: CameraInfo width/height is zero");
  }
  if (static_cast<int>(info.width) != width || static_cast<int>(info.height) != height) {
    throw std::invalid_argument(
            "validate_calibration: CameraInfo resolution does not match effective capture "
            "resolution");
  }

  std::size_t expected_d_size = 0;
  bool known_model = false;
  for (const auto & [name, size] : kKnownDistortionModels) {
    if (info.distortion_model == name) {
      expected_d_size = size;
      known_model = true;
      break;
    }
  }
  if (!known_model) {
    throw std::invalid_argument(
            "validate_calibration: empty or unrecognized distortion_model '" +
            info.distortion_model + "'");
  }
  if (info.d.size() != expected_d_size) {
    throw std::invalid_argument(
            "validate_calibration: D has " + std::to_string(info.d.size()) +
            " elements, distortion_model '" + info.distortion_model + "' requires " +
            std::to_string(expected_d_size));
  }

  if (!all_finite(info.k.data(), info.k.size()) ||
    !all_finite(info.d.data(), info.d.size()) ||
    !all_finite(info.r.data(), info.r.size()) ||
    !all_finite(info.p.data(), info.p.size()))
  {
    throw std::invalid_argument("validate_calibration: K, D, R, or P contains a non-finite value");
  }

  constexpr double kScaleEpsilon = 1e-9;
  if (std::abs(info.k[8] - 1.0) > kScaleEpsilon) {
    throw std::invalid_argument("validate_calibration: K[8] must be 1.0");
  }

  const double fx = info.k[0];
  const double fy = info.k[4];
  if (!(fx > 0.0) || !(fy > 0.0)) {
    throw std::invalid_argument(
            "validate_calibration: focal length K[0] (fx) and K[4] (fy) must be positive");
  }

  const double p_fx = info.p[0];
  const double p_fy = info.p[5];
  if (!(p_fx > 0.0) || !(p_fy > 0.0)) {
    throw std::invalid_argument(
            "validate_calibration: projection focal length P[0] (fx') and P[5] (fy') must be "
            "positive");
  }
}

Rectifier::Rectifier(const sensor_msgs::msg::CameraInfo & info)
: info_(info)
{
  validate_calibration(info_, static_cast<int>(info_.width), static_cast<int>(info_.height));

  const cv::Mat k(3, 3, CV_64F, const_cast<double *>(info_.k.data()));
  const cv::Mat d(
    1, static_cast<int>(info_.d.size()), CV_64F, const_cast<double *>(info_.d.data()));
  const cv::Mat r(3, 3, CV_64F, const_cast<double *>(info_.r.data()));
  const cv::Mat p(3, 4, CV_64F, const_cast<double *>(info_.p.data()));
  const cv::Mat new_k = p(cv::Rect(0, 0, 3, 3));
  const cv::Size size(static_cast<int>(info_.width), static_cast<int>(info_.height));

  if (info_.distortion_model == "equidistant") {
    cv::fisheye::initUndistortRectifyMap(k, d, r, new_k, size, CV_16SC2, map1_, map2_);
  } else {
    cv::initUndistortRectifyMap(k, d, r, new_k, size, CV_16SC2, map1_, map2_);
  }

  vpi_ready_ = init_vpi();
}

Rectifier::~Rectifier()
{
  release_vpi();
}

void Rectifier::release_vpi()
{
  // VPI destroy functions tolerate null handles.
  vpiImageDestroy(vpi_src_);
  vpiImageDestroy(vpi_dst_);
  vpiPayloadDestroy(vpi_payload_);
  vpiStreamDestroy(vpi_stream_);
  vpi_src_ = nullptr;
  vpi_dst_ = nullptr;
  vpi_payload_ = nullptr;
  vpi_stream_ = nullptr;
  vpi_ready_ = false;
}

bool Rectifier::init_vpi()
{
  // VPI's polynomial model is OpenCV's rational_polynomial; plumb_bob is the
  // same thing with k4..k6 zero. The fisheye model has its own generator, but
  // it is not wired up here -- equidistant keeps the CPU path.
  if (info_.distortion_model != "plumb_bob" &&
    info_.distortion_model != "rational_polynomial")
  {
    return false;
  }

  const int width = static_cast<int>(info_.width);
  const int height = static_cast<int>(info_.height);

  VPICameraIntrinsic k_in = {};
  k_in[0][0] = static_cast<float>(info_.k[0]);
  k_in[0][2] = static_cast<float>(info_.k[2]);
  k_in[1][1] = static_cast<float>(info_.k[4]);
  k_in[1][2] = static_cast<float>(info_.k[5]);

  VPICameraIntrinsic k_out = {};
  k_out[0][0] = static_cast<float>(info_.p[0]);
  k_out[0][2] = static_cast<float>(info_.p[2]);
  k_out[1][1] = static_cast<float>(info_.p[5]);
  k_out[1][2] = static_cast<float>(info_.p[6]);

  // Rectification rotation, with no translation.
  VPICameraExtrinsic x = {};
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {
      x[row][col] = static_cast<float>(info_.r[(row * 3) + col]);
    }
  }

  VPIPolynomialLensDistortionModel model = {};
  model.k1 = static_cast<float>(info_.d[0]);
  model.k2 = static_cast<float>(info_.d[1]);
  model.p1 = static_cast<float>(info_.d[2]);
  model.p2 = static_cast<float>(info_.d[3]);
  model.k3 = info_.d.size() > 4 ? static_cast<float>(info_.d[4]) : 0.0F;
  if (info_.d.size() >= 8) {
    model.k4 = static_cast<float>(info_.d[5]);
    model.k5 = static_cast<float>(info_.d[6]);
    model.k6 = static_cast<float>(info_.d[7]);
  }

  VPIWarpMap warp = {};
  warp.grid.numHorizRegions = 1;
  warp.grid.numVertRegions = 1;
  warp.grid.regionWidth[0] = width;
  warp.grid.regionHeight[0] = height;
  warp.grid.horizInterval[0] = 1;
  warp.grid.vertInterval[0] = 1;

  bool ok = vpiWarpMapAllocData(&warp) == VPI_SUCCESS;
  if (ok) {
    ok = vpiWarpMapGenerateFromPolynomialLensDistortionModel(
      k_in, x, k_out, &model, &warp) == VPI_SUCCESS;
  }
  if (ok) {
    ok = vpiCreateRemap(VPI_BACKEND_CUDA, &warp, &vpi_payload_) == VPI_SUCCESS;
  }
  vpiWarpMapFreeData(&warp);

  if (ok) {
    ok = vpiStreamCreate(0, &vpi_stream_) == VPI_SUCCESS;
  }
  if (ok) {
    // The wrappers are created once and rebound to each frame's buffer, which
    // is far cheaper than creating a wrapper per frame.
    vpi_src_binding_ = cv::Mat::zeros(height, width, CV_8UC3);
    vpi_dst_binding_ = cv::Mat::zeros(height, width, CV_8UC3);
    ok = vpiImageCreateWrapperOpenCVMat(vpi_src_binding_, 0, &vpi_src_) == VPI_SUCCESS &&
      vpiImageCreateWrapperOpenCVMat(vpi_dst_binding_, 0, &vpi_dst_) == VPI_SUCCESS;
  }

  if (!ok) {
    release_vpi();
    return false;
  }
  return true;
}

void Rectifier::rectify(const cv::Mat & src, cv::Mat & dst) const
{
  if (vpi_ready_ && src.isContinuous() && src.type() == CV_8UC3 &&
    src.cols == static_cast<int>(info_.width) && src.rows == static_cast<int>(info_.height))
  {
    dst.create(src.size(), src.type());
    if (dst.isContinuous() &&
      vpiImageSetWrappedOpenCVMat(vpi_src_, src) == VPI_SUCCESS &&
      vpiImageSetWrappedOpenCVMat(vpi_dst_, dst) == VPI_SUCCESS &&
      vpiSubmitRemap(
        vpi_stream_, VPI_BACKEND_CUDA, vpi_payload_, vpi_src_, vpi_dst_,
        VPI_INTERP_LINEAR, VPI_BORDER_ZERO, 0) == VPI_SUCCESS &&
      vpiStreamSync(vpi_stream_) == VPI_SUCCESS)
    {
      return;
    }
    // Anything unexpected falls through to the CPU path rather than dropping
    // the frame.
  }
  cv::remap(src, dst, map1_, map2_, cv::INTER_LINEAR);
}

}  // namespace camera_publisher
