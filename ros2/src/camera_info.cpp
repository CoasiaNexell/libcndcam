// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/camera_info.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

namespace cndcam_ros {

sensor_msgs::msg::CameraInfo rectifiedCameraInfo(int width, int height, const cndcam::Intrinsics& intrinsics) {
  const double fx = intrinsics.fx, fy = intrinsics.fy, cx = intrinsics.cx, cy = intrinsics.cy;
  sensor_msgs::msg::CameraInfo info;
  info.width = static_cast<uint32_t>(width);
  info.height = static_cast<uint32_t>(height);
  // No distortion left to describe: D stays empty, which image_geometry and
  // image_proc read as "no distortion".
  info.distortion_model = "plumb_bob";
  info.k = {fx, 0.0, cx,
            0.0, fy, cy,
            0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0,
            0.0, 1.0, 0.0,
            0.0, 0.0, 1.0};
  info.p = {fx, 0.0, cx, 0.0,
            0.0, fy, cy, 0.0,
            0.0, 0.0, 1.0, 0.0};
  return info;
}

sensor_msgs::msg::CameraInfo stereoEyeCameraInfo(const cndcam::CameraIntrinsics& raw,
                                                 cndcam::DistortionModel model, const double R[9],
                                                 const double P[12]) {
  sensor_msgs::msg::CameraInfo info;
  info.width = static_cast<uint32_t>(raw.width);
  info.height = static_cast<uint32_t>(raw.height);

  // The coefficients are named the way cndcam_rectify reads them: an
  // equidistant (fisheye) calibration has four, anything else is the pinhole
  // model with num_dist coefficients (5 when unset). ROS names 5 (plumb_bob)
  // and 8 (rational_polynomial); a shorter set is zero-padded, which leaves
  // the model unchanged.
  const int count = raw.num_dist > 0 ? std::min(raw.num_dist, 8) : 5;
  if (model == cndcam::DistortionModel::Equidistant) {
    info.distortion_model = "equidistant";
    info.d.assign(raw.dist, raw.dist + 4);
  } else if (count > 5) {
    info.distortion_model = "rational_polynomial";
    info.d.assign(raw.dist, raw.dist + 8);
  } else {
    info.distortion_model = "plumb_bob";
    info.d.assign(raw.dist, raw.dist + 5);
  }

  info.k = {raw.fx, 0.0, raw.cx,
            0.0, raw.fy, raw.cy,
            0.0, 0.0, 1.0};
  std::copy(R, R + 9, info.r.begin());
  std::copy(P, P + 12, info.p.begin());
  return info;
}

namespace {

constexpr double kMinBaselineM = 0.001;
constexpr double kMaxBaselineM = 1.0;

template <typename Array>
bool allFinite(const Array& a) {
  return std::all_of(a.begin(), a.end(), [](double v) { return std::isfinite(v); });
}

std::string numberText(double v) {
  std::ostringstream os;
  os << v;
  return os.str();
}

}  // namespace

std::string checkBaseline(double baseline_m) {
  if (!std::isfinite(baseline_m) || baseline_m < kMinBaselineM || baseline_m > kMaxBaselineM) {
    return "baseline " + numberText(baseline_m) + " m is outside " + numberText(kMinBaselineM) + ".." +
           numberText(kMaxBaselineM) + " m";
  }
  return "";
}

std::string checkEyeCameraInfo(const sensor_msgs::msg::CameraInfo& info, std::vector<std::string>& warnings) {
  if (info.width == 0 || info.height == 0) return "no image size";
  if (!allFinite(info.k) || !allFinite(info.d) || !allFinite(info.r) || !allFinite(info.p)) {
    return "K, D, R or P holds a non-finite value";
  }
  const double w = info.width, h = info.height;
  const auto& k = info.k;
  if (!(k[0] > 0.0) || !(k[4] > 0.0)) return "K focal length is not positive";
  if (!(k[2] > 0.0 && k[2] < w) || !(k[5] > 0.0 && k[5] < h)) {
    warnings.push_back("K principal point (" + numberText(k[2]) + ", " + numberText(k[5]) +
                       ") is outside the image");
  }
  if (k[8] != 1.0) warnings.push_back("K[8] is " + numberText(k[8]) + ", not 1");

  size_t count = 0;
  if (info.distortion_model == "equidistant") {
    count = 4;
  } else if (info.distortion_model == "plumb_bob") {
    count = 5;
  } else if (info.distortion_model == "rational_polynomial") {
    count = 8;
  } else {
    return "unsupported distortion_model \"" + info.distortion_model + "\"";
  }
  if (info.d.size() != count) {
    return std::to_string(info.d.size()) + " coefficients for " + info.distortion_model + " (needs " +
           std::to_string(count) + ")";
  }

  const auto& r = info.r;
  const double det = r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) +
                     r[2] * (r[3] * r[7] - r[4] * r[6]);
  if (std::fabs(det - 1.0) > 1e-3) warnings.push_back("R is not a rotation (det " + numberText(det) + ")");

  const auto& p = info.p;
  if (!(p[0] > 0.0) || !(p[5] > 0.0)) return "P focal length is not positive";
  if (p[10] != 1.0) warnings.push_back("P[10] is " + numberText(p[10]) + ", not 1");
  return "";
}

CameraInfoCheck checkStereoCameraInfo(const sensor_msgs::msg::CameraInfo& left,
                                      const sensor_msgs::msg::CameraInfo& right) {
  CameraInfoCheck result;
  for (const auto* eye : {&left, &right}) {
    const std::string name = eye == &left ? "left/camera_info: " : "right/camera_info: ";
    std::vector<std::string> warnings;
    const std::string why = checkEyeCameraInfo(*eye, warnings);
    for (const auto& w : warnings) result.warnings.push_back(name + w);
    if (!why.empty()) {
      result.error = name + why;
      return result;
    }
  }
  if (left.width != right.width || left.height != right.height) {
    result.error = "left and right sizes differ";
    return result;
  }
  if (left.distortion_model != right.distortion_model) {
    result.error = "left and right distortion models differ";
    return result;
  }
  // Depth is fx' * B / d: no baseline, no depth.
  if (!(right.p[3] < 0.0)) {
    result.error = "right P Tx " + numberText(right.p[3]) + " is not negative (-fx' * B): no baseline";
    return result;
  }
  if (std::fabs(left.p[0] - right.p[0]) > 1e-6 * left.p[0]) {
    result.warnings.push_back("left and right P focal lengths differ (" + numberText(left.p[0]) + ", " +
                              numberText(right.p[0]) + ")");
  }
  if (left.p[3] != 0.0) result.warnings.push_back("left P Tx is " + numberText(left.p[3]) + ", not 0");
  const std::string baseline = checkBaseline(baselineFromCameraInfo(right));
  if (!baseline.empty()) result.warnings.push_back("right P: " + baseline);
  return result;
}

double baselineFromCameraInfo(const sensor_msgs::msg::CameraInfo& right) { return -right.p[3] / right.p[0]; }

std::string checkDeviceFlashIntrinsics(const cndcam::Intrinsics& intr, int width, int height) {
  if (intr.calibration_source != cndcam::CalibrationSource::DeviceFlash) {
    return std::string("camera model source is \"") + cndcam::toString(intr.calibration_source) +
           "\", not the device flash";
  }
  if (!std::isfinite(intr.fx) || !std::isfinite(intr.fy) || !std::isfinite(intr.cx) || !std::isfinite(intr.cy)) {
    return "camera model holds a non-finite value";
  }
  if (!(intr.fx > 0.0) || !(intr.fy > 0.0)) return "focal length is not positive";
  if (width <= 0 || height <= 0) return "no image size";
  if (!(intr.cx > 0.0 && intr.cx < width) || !(intr.cy > 0.0 && intr.cy < height)) {
    return "principal point is outside the " + std::to_string(width) + "x" + std::to_string(height) + " image";
  }
  return "";
}

}  // namespace cndcam_ros
