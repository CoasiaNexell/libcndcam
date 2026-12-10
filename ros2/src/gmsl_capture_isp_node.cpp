// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/gmsl_capture_isp_node.hpp"

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>

#include "cndcam/calib_store.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam_ros/camera_info.hpp"
#include "cndcam_ros/msg_utils.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace cndcam_ros {

namespace {

bool isVideoIndex(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c) != 0; });
}

// The SDK takes a Tegra eye as its /dev/video index ("101") and builds the
// path itself; a full path would not be recognised as a device. Strip the
// prefix when what follows is an index; anything else is passed on
// unchanged, for the constructor to reject (no image-pair source).
std::string normalizeVideoSource(const std::string& value) {
  static const std::string kPrefix = "/dev/video";
  if (value.compare(0, kPrefix.size(), kPrefix) == 0 && isVideoIndex(value.substr(kPrefix.size()))) {
    return value.substr(kPrefix.size());
  }
  return value;
}

std::string describeSource(const std::string& source) {
  return isVideoIndex(source) ? "/dev/video" + source : source;
}

}  // namespace

GmslCaptureIspNode::GmslCaptureIspNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("gmsl_capture_isp_node", options) {
  // Public product names only, same policy as UsbCameraNode::camera_model.
  const std::string camera_model_str = declare_parameter<std::string>("camera_model", "cns100");
  cndcam::DeviceModel model;
  if (camera_model_str == "cns100") {
    model = cndcam::DeviceModel::CNS100;
  } else if (camera_model_str == "cns101") {
    model = cndcam::DeviceModel::CNS101;
  } else {
    throw std::invalid_argument(
        "camera_model must be \"cns100\" or \"cns101\" (got \"" + camera_model_str +
        "\"); internal backend names such as \"cns_gmsl\" are not accepted here");
  }

  const std::string left_serial_param = declare_parameter<std::string>("left_serial", "");
  const std::string right_serial_param = declare_parameter<std::string>("right_serial", "");
  const std::string left_serial = normalizeVideoSource(left_serial_param);
  const std::string right_serial = normalizeVideoSource(right_serial_param);
  // Two GMSL eyes only. The SDK would also take an image pair, which carries
  // no module EEPROM, so this node does not (DESIGN.md §5).
  if (left_serial.empty() != right_serial.empty()) {
    throw std::invalid_argument(
        "left_serial and right_serial must both be set or both be empty (got \"" + left_serial_param +
        "\", \"" + right_serial_param + "\")");
  }
  if (!left_serial.empty()) {
    if (!isVideoIndex(left_serial) || !isVideoIndex(right_serial)) {
      throw std::invalid_argument(
          "left_serial/right_serial must be /dev/video indexes such as \"100\" or \"/dev/video100\" (got \"" +
          left_serial_param + "\", \"" + right_serial_param + "\"); image-pair sources are not supported");
    }
    if (left_serial == right_serial) {
      throw std::invalid_argument("left_serial and right_serial name the same device (/dev/video" + left_serial +
                                  ")");
    }
  }
  const std::string module_profile = declare_parameter<std::string>("module_profile", "");
  const int width = declare_parameter<int>("width", 0);
  const int height = declare_parameter<int>("height", 0);
  const int fps = declare_parameter<int>("fps", 0);
  const std::string camera_name = declare_parameter<std::string>("camera_name", "camera");
  left_optical_frame_id_ = camera_name + "_left_optical_frame";
  right_optical_frame_id_ = camera_name + "_right_optical_frame";

  // Namespace-relative names, as in UsbCameraNode: StereoDepthNode runs in the
  // same namespace and subscribes to left/image_raw, right/image_raw as they
  // are, with no remapping. left/right camera_info are published here, the
  // node that reads the calibration, and are shared by image_raw and
  // StereoDepthNode's image_rect (stereo_image_proc convention, DESIGN.md §4).
  left_pub_ = create_publisher<sensor_msgs::msg::Image>("left/image_raw", rclcpp::SensorDataQoS());
  right_pub_ = create_publisher<sensor_msgs::msg::Image>("right/image_raw", rclcpp::SensorDataQoS());
  left_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("left/camera_info", rclcpp::SensorDataQoS());
  right_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("right/camera_info", rclcpp::SensorDataQoS());

  // Everything above this line touches no hardware.
  source_ = cndcam::createStereoRawSource(camera_model_str);
  if (!source_) {
    throw std::runtime_error("createStereoRawSource(\"" + camera_model_str +
                              "\") returned null -- backend not built into this SDK");
  }

  cndcam::StereoOpenParams params = source_->defaultOpenParamsFor(module_profile);
  params.model = model;
  params.left_serial = left_serial;
  params.right_serial = right_serial;
  params.width = width;
  params.height = height;
  params.fps = fps;

  const cndcam::Status status = source_->openDevice(params);
  if (!status.ok()) {
    throw std::runtime_error("openDevice failed: " + status.toString());
  }
  RCLCPP_INFO(get_logger(), "camera opened (camera_model=%s)", camera_model_str.c_str());

  // The sensor mode is the SDK's choice from width/height/fps (model defaults
  // where 0); read back the one it opened, with its size, so the calibration
  // below is looked up for exactly that mode.
  const cndcam::StereoOpenParams resolved = cndcam::resolveStereoOpenParams(params);
  int open_mode = -1;
  int open_width = resolved.width;
  int open_height = resolved.height;
  if (const auto* modes = source_->as<cndcam::IStereoSensorModes>()) {
    open_mode = modes->currentSensorMode();
    for (const cndcam::StereoSensorMode& m : modes->sensorModes()) {
      if (m.index == open_mode) {
        open_width = m.width;
        open_height = m.height;
      }
    }
  }

  // Which eyes were opened. The SDK does not report it; with both serials set
  // or both empty (checked above), CnsGmslAdapter opens either the two given
  // or the model's two default nodes.
  {
    const cndcam::ProductProfile& profile = cndcam::getProductProfile(model);
    const bool defaults = resolved.left_serial.empty();
    const std::string left = defaults ? profile.default_left_node : resolved.left_serial;
    const std::string right = defaults ? profile.default_right_node : resolved.right_serial;
    RCLCPP_INFO(get_logger(), "eyes: left %s (%s), right %s (%s); sensor mode %d, %dx%d",
                describeSource(left).c_str(), defaults ? "model default" : "left_serial",
                describeSource(right).c_str(), defaults ? "model default" : "right_serial", open_mode, open_width,
                open_height);
  }

  // The module EEPROM, read once here: the only calibration read for GMSL
  // (StereoDepthNode takes it from the camera_info built here). Not
  // source_->intrinsics(), which the source fills with estimates
  // (calibration=estimated). No usable calibration, no start (DESIGN.md §5).
  auto refuse = [this](const std::string& why) {
    RCLCPP_ERROR(get_logger(), "no usable EEPROM calibration: %s -- refusing to start", why.c_str());
    source_->close();
    throw std::runtime_error("gmsl_capture_isp_node: no usable EEPROM calibration: " + why);
  };
  std::string calib_error;
  const cndcam::CalibStoreTarget calib_target;  // side defaults to CameraSide::Left.
  const std::unique_ptr<cndcam::ICalibStore> calib_store = cndcam::openCalibStore(model, calib_target, calib_error);
  if (!calib_store) {
    refuse("could not open ICalibStore: " + calib_error);
  }
  cndcam::CalibModeRequest mode_request;
  mode_request.width = open_width;
  mode_request.height = open_height;
  mode_request.sensor_mode = open_mode;
  cndcam::StereoRectifyParams rectify_params;
  std::string rectify_error;
  if (!calib_store->rectifyParamsFor(mode_request, rectify_params, rectify_error)) {
    refuse("no calibration for " + std::to_string(open_width) + "x" + std::to_string(open_height) + " (sensor mode " +
           std::to_string(open_mode) + ")" +
           ": " + rectify_error);
  }
  if (rectify_params.identity.source != cndcam::CalibrationSource::DeviceEeprom) {
    refuse(std::string("calibration source is \"") + cndcam::toString(rectify_params.identity.source) +
           "\", not the module EEPROM");
  }
  left_info_ = stereoEyeCameraInfo(rectify_params.left, rectify_params.distortion_model, rectify_params.R1,
                                   rectify_params.P1);
  right_info_ = stereoEyeCameraInfo(rectify_params.right, rectify_params.distortion_model, rectify_params.R2,
                                    rectify_params.P2);
  // The same check StereoDepthNode applies to these messages, so a value it
  // would refuse stops the camera here instead. What only looks wrong is
  // logged, once, and the node runs on it (camera_info.hpp).
  const CameraInfoCheck info_check = checkStereoCameraInfo(left_info_, right_info_);
  if (!info_check.ok()) {
    refuse(info_check.error);
  }
  std::vector<std::string> calib_warnings = info_check.warnings;
  const double baseline_m = rectify_params.baseline_m;
  if (!std::isfinite(baseline_m) || !(baseline_m > 0.0)) {
    refuse("baseline_m " + std::to_string(baseline_m) + " m: no baseline");
  }
  const std::string baseline_error = checkBaseline(baseline_m);
  if (!baseline_error.empty()) {
    calib_warnings.push_back("baseline_m: " + baseline_error);
  }
  const double tx_baseline_m = baselineFromCameraInfo(right_info_);
  if (std::fabs(tx_baseline_m - baseline_m) > 0.01 * baseline_m) {
    calib_warnings.push_back("baseline_m " + std::to_string(baseline_m) + " m and right P Tx (" +
                             std::to_string(tx_baseline_m) + " m) disagree");
  }
  for (const auto& w : calib_warnings) {
    RCLCPP_WARN(get_logger(), "EEPROM calibration: %s -- continuing", w.c_str());
  }
  RCLCPP_INFO(get_logger(), "baseline for %dx%d: %.5f m (ICalibStore)", open_width, open_height,
              baseline_m);
  RCLCPP_INFO(get_logger(), "camera_info: %ux%u, %s (%zu coeffs), rectified fx=%.3f, right P Tx=%.5f "
              "(rectified %dx%d)", left_info_.width, left_info_.height, left_info_.distortion_model.c_str(),
              left_info_.d.size(), left_info_.p[0], right_info_.p[3], rectify_params.outputWidth(),
              rectify_params.outputHeight());
  if (rectify_params.outputWidth() != rectify_params.left.width ||
      rectify_params.outputHeight() != rectify_params.left.height) {
    RCLCPP_WARN(get_logger(), "this mode rectifies %dx%d into %dx%d: camera_info width/height describe "
                "image_raw, P describes the smaller image_rect", rectify_params.left.width,
                rectify_params.left.height, rectify_params.outputWidth(), rectify_params.outputHeight());
  }
  left_info_.header.frame_id = left_optical_frame_id_;
  right_info_.header.frame_id = right_optical_frame_id_;

  timer_ = create_wall_timer(std::chrono::milliseconds(10), std::bind(&GmslCaptureIspNode::grabAndPublish, this));
}

GmslCaptureIspNode::~GmslCaptureIspNode() {
  if (source_ && source_->isOpen()) {
    source_->close();
    RCLCPP_INFO(get_logger(), "camera closed");
  }
}

void GmslCaptureIspNode::grabAndPublish() {
  const bool want_left = left_pub_->get_subscription_count() > 0;
  const bool want_right = right_pub_->get_subscription_count() > 0;
  const bool want_left_info = left_info_pub_->get_subscription_count() > 0;
  const bool want_right_info = right_info_pub_->get_subscription_count() > 0;
  if (!want_left && !want_right && !want_left_info && !want_right_info) {
    return;
  }

  cndcam::StereoFrame frame;
  const cndcam::Status status = source_->grabFrame(frame);
  if (!status.ok()) {
    // Throttled: a module that stays unreachable fails on every 10 ms tick.
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "grabFrame failed: %s",
                         status.toString().c_str());
    return;
  }

  // StereoFrame.timestamp_ns is on the Tegra VI clock, not steady_clock, so
  // it cannot feed the age-based conversion UsbCameraNode uses (DESIGN.md
  // §7.1). capture.{left,right}_dequeued_ns are steady_clock, taken when each
  // eye's buffer left V4L2; averaged like the SDK's own pair stamp. A path
  // that fills neither leaves the stamp at the grab time.
  const auto steady_now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
  const uint64_t left_dq = frame.capture.left_dequeued_ns;
  const uint64_t right_dq = frame.capture.right_dequeued_ns;
  const uint64_t capture_steady_ns =
      (left_dq != 0 && right_dq != 0) ? left_dq / 2 + right_dq / 2 : (left_dq != 0 ? left_dq : right_dq);
  int64_t age_ns = 0;
  if (capture_steady_ns != 0) {
    age_ns = std::max<int64_t>(0, steady_now_ns - static_cast<int64_t>(capture_steady_ns));
  } else {
    RCLCPP_WARN_ONCE(get_logger(),
                     "no steady-clock capture stamp on this capture path -- header.stamp is the grab time");
  }
  const rclcpp::Time stamp = now() - rclcpp::Duration::from_nanoseconds(age_ns);

  std_msgs::msg::Header header;
  header.stamp = stamp;

  if (!frame.left.empty() &&
      (frame.left.width != static_cast<int>(left_info_.width) ||
       frame.left.height != static_cast<int>(left_info_.height))) {
    RCLCPP_WARN_ONCE(get_logger(), "frame is %dx%d but the calibration read at open is for %ux%u -- "
                     "camera_info does not match image_raw", frame.left.width, frame.left.height,
                     left_info_.width, left_info_.height);
  }

  // One stamp for all four messages: image_raw and camera_info of an eye
  // pair up by it (image_transport/image_proc), and StereoDepthNode's
  // image_rect carries it on.
  if (want_left && !frame.left.empty()) {
    header.frame_id = left_optical_frame_id_;
    left_pub_->publish(toImageMsg(header, frame.left, encodingFor(frame.left.format)));
  }
  if (want_right && !frame.right.empty()) {
    header.frame_id = right_optical_frame_id_;
    right_pub_->publish(toImageMsg(header, frame.right, encodingFor(frame.right.format)));
  }
  if (want_left_info) {
    left_info_.header.stamp = stamp;
    left_info_pub_->publish(std::make_unique<sensor_msgs::msg::CameraInfo>(left_info_));
  }
  if (want_right_info) {
    right_info_.header.stamp = stamp;
    right_info_pub_->publish(std::make_unique<sensor_msgs::msg::CameraInfo>(right_info_));
  }
}

}  // namespace cndcam_ros

RCLCPP_COMPONENTS_REGISTER_NODE(cndcam_ros::GmslCaptureIspNode)
