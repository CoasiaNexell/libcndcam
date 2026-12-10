// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/usb_camera_node.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <stdexcept>

#include "cndcam/calib_store.hpp"
#include "cndcam/factory.hpp"
#include "cndcam_ros/camera_info.hpp"
#include "cndcam_ros/msg_utils.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace cndcam_ros {

namespace {

// The eSP876's ZD (disparity-to-distance) table saturates at 0x3FFF for a
// pixel beyond its far end -- "no measurement", not a 16.383 m reading.
// REP-118 reserves 0 for "no data" in a 16UC1 depth image, so this code is
// remapped to 0 on the way out.
constexpr uint16_t kEsp876NoMeasurementCode = 16383;

}  // namespace

UsbCameraNode::UsbCameraNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("usb_camera_node", options) {
  // Public product names only. "cnd_usb" and other internal backend/transport
  // names are rejected here rather than forwarded to the SDK.
  const std::string camera_model_str = declare_parameter<std::string>("camera_model", "cnd110");
  cndcam::DeviceModel model;
  if (camera_model_str == "cnd100") {
    model = cndcam::DeviceModel::CND100;
  } else if (camera_model_str == "cnd110") {
    model = cndcam::DeviceModel::CND110;
  } else {
    throw std::invalid_argument(
        "camera_model must be \"cnd100\" or \"cnd110\" (got \"" + camera_model_str +
        "\"); internal backend/transport names such as \"cnd_usb\" are not accepted here");
  }

  const std::string serial = declare_parameter<std::string>("serial", "");
  const int width = declare_parameter<int>("width", 0);
  const int height = declare_parameter<int>("height", 0);
  const int fps = declare_parameter<int>("fps", 0);
  const std::string camera_name = declare_parameter<std::string>("camera_name", "camera");
  const bool publish_depth_color = declare_parameter<bool>("publish_depth_color", true);

  // Namespace-relative names (no "~/"): camera.launch.py puts every node of
  // one camera in the namespace camera_name, so a USB and a GMSL camera both
  // answer on /camera/left/image_rect, /camera/depth/image_rect_raw, ...
  // The chip delivers colour already rectified, so there is no image_raw
  // here -- a rectified image under a raw name would mislead image_proc.
  left_image_pub_ = create_publisher<sensor_msgs::msg::Image>("left/image_rect", rclcpp::SensorDataQoS());
  left_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("left/camera_info", rclcpp::SensorDataQoS());
  depth_image_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_rect_raw", rclcpp::SensorDataQoS());
  depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("depth/camera_info", rclcpp::SensorDataQoS());

  if (publish_depth_color) {
    depth_color_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_color", rclcpp::SensorDataQoS());
  }

  // Everything above this line touches no hardware, which is what lets
  // --help and a rejected camera_model be checked without opening a camera.
  camera_ = cndcam::createDepthCamera(camera_model_str);
  if (!camera_) {
    throw std::runtime_error("createDepthCamera(\"" + camera_model_str +
                              "\") returned null -- backend not built into this SDK");
  }

  cndcam::OpenParams params;
  params.model = model;
  params.serial = serial;
  params.width = width;
  params.height = height;
  params.fps = fps;

  const cndcam::Status status = camera_->openDevice(params);
  if (!status.ok()) {
    throw std::runtime_error("openDevice failed: " + status.toString());
  }
  RCLCPP_INFO(get_logger(), "camera opened (camera_model=%s)", camera_model_str.c_str());

  optical_frame_id_ = camera_name + "_left_optical_frame";

  // The node runs only on the module's own calibration in its device flash
  // (DESIGN.md §5): the camera model the SDK read at open, which every
  // left/depth camera_info carries (Frame.intrinsics), and a calibration slot
  // for the opened resolution, checked here through the public ICalibStore
  // interface. If either is missing or unusable, the camera is closed and the
  // constructor throws, so the node (or component) fails to start. A camera
  // model from anywhere else -- a host calibration file -- is refused too.
  auto refuse = [this](const std::string& why) {
    RCLCPP_ERROR(get_logger(), "no usable device-flash calibration: %s -- refusing to start", why.c_str());
    camera_->close();
    throw std::runtime_error("usb_camera_node: no usable device-flash calibration: " + why);
  };
  const cndcam::OpenParams resolved = cndcam::resolveOpenParams(params);
  const cndcam::Intrinsics intrinsics = camera_->intrinsics();
  const int model_width = intrinsics.width > 0 ? intrinsics.width : resolved.width;
  const int model_height = intrinsics.height > 0 ? intrinsics.height : resolved.height;
  const std::string intrinsics_error = checkDeviceFlashIntrinsics(intrinsics, model_width, model_height);
  if (!intrinsics_error.empty()) {
    refuse("camera model: " + intrinsics_error);
  }

  std::string calib_error;
  cndcam::CalibStoreTarget calib_target;
  calib_target.serial = serial;
  const std::unique_ptr<cndcam::ICalibStore> calib_store =
      cndcam::openCalibStore(model, calib_target, calib_error);
  if (!calib_store) {
    refuse("could not open ICalibStore: " + calib_error);
  }
  cndcam::CalibModeRequest mode_request;
  mode_request.width = resolved.width;
  mode_request.height = resolved.height;
  cndcam::StereoRectifyParams rectify_params;
  std::string rectify_error;
  if (!calib_store->rectifyParamsFor(mode_request, rectify_params, rectify_error)) {
    refuse("no calibration for " + std::to_string(resolved.width) + "x" + std::to_string(resolved.height) +
           ": " + rectify_error);
  }
  const double baseline_m = rectify_params.baseline_m;
  const std::string baseline_error = checkBaseline(baseline_m);
  if (!baseline_error.empty()) {
    refuse(baseline_error);
  }
  RCLCPP_INFO(get_logger(), "calibration from device flash: %dx%d fx=%.3f fy=%.3f cx=%.3f cy=%.3f, "
              "baseline %.5f m (ICalibStore)", model_width, model_height, intrinsics.fx, intrinsics.fy,
              intrinsics.cx, intrinsics.cy, baseline_m);
  color_range_ = depthColorRangeFor(baseline_m);
  if (depth_color_pub_) {
    RCLCPP_INFO(get_logger(), "depth/image_color range: %.2f..%.2f m", color_range_.min_m, color_range_.max_m);
  }

  timer_ = create_wall_timer(std::chrono::milliseconds(10), std::bind(&UsbCameraNode::grabAndPublish, this));
}

UsbCameraNode::~UsbCameraNode() {
  if (camera_ && camera_->isOpen()) {
    camera_->close();
    RCLCPP_INFO(get_logger(), "camera closed");
  }
}

void UsbCameraNode::grabAndPublish() {
  // Lazy publishing: a grabFrame() call always returns colour and depth
  // together (one USB transfer), so it cannot be skipped selectively between
  // the two -- but when nobody subscribes to any of the topics, the whole
  // grab is skipped, and when only some topics have subscribers, only the
  // messages those topics need are built.
  const bool want_left_image = left_image_pub_->get_subscription_count() > 0;
  const bool want_left_info = left_info_pub_->get_subscription_count() > 0;
  const bool want_depth_image = depth_image_pub_->get_subscription_count() > 0;
  const bool want_depth_info = depth_info_pub_->get_subscription_count() > 0;
  const bool want_depth_color = depth_color_pub_ && depth_color_pub_->get_subscription_count() > 0;
  if (!want_left_image && !want_left_info && !want_depth_image && !want_depth_info && !want_depth_color) {
    return;
  }

  cndcam::Frame frame;
  const cndcam::Status status = camera_->grabFrame(frame);
  if (!status.ok()) {
    // Throttled: a camera that stays disconnected fails on every 10 ms tick.
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "grabFrame failed: %s",
                         status.toString().c_str());
    return;
  }

  // Frame.timestamp_ns is std::chrono::steady_clock, not wall-clock epoch
  // time, so it cannot be used as header.stamp directly. Converting it to
  // this node's clock only needs the (small) age of the frame -- the gap
  // between "now, on the same steady clock" and the frame's own steady
  // timestamp -- subtracted from now(). This stays correct for a long-running
  // node without tracking a steady/wall offset that could drift.
  const auto steady_now_ns = std::chrono::steady_clock::now().time_since_epoch().count();
  const int64_t age_ns =
      std::max<int64_t>(0, steady_now_ns - static_cast<int64_t>(frame.timestamp_ns));
  const rclcpp::Time stamp = now() - rclcpp::Duration::from_nanoseconds(age_ns);

  std_msgs::msg::Header header;
  header.stamp = stamp;
  header.frame_id = optical_frame_id_;

  // The chip rectifies and undistorts on board, so Frame.intrinsics describe
  // both planes as delivered (DESIGN.md §4).
  auto publishInfo = [&](const rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr& pub, int width,
                         int height) {
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(rectifiedCameraInfo(width, height, frame.intrinsics));
    info->header = header;
    pub->publish(std::move(info));
  };

  if (!frame.color.empty()) {
    if (want_left_image) left_image_pub_->publish(toImageMsg(header, frame.color, encodingFor(frame.color.format)));
    if (want_left_info) publishInfo(left_info_pub_, frame.color.width, frame.color.height);
  } else {
    RCLCPP_WARN_ONCE(get_logger(), "grabbed frame has no colour plane");
  }

  if (!frame.depth.empty()) {
    if (frame.depth.format != cndcam::PixelFormat::Z16) {
      RCLCPP_WARN_ONCE(get_logger(), "depth plane is not Z16 (format=%d); publishing raw bytes as 16UC1 anyway",
                        static_cast<int>(frame.depth.format));
    }
    if (frame.intrinsics.depth_scale != 0.001) {
      RCLCPP_WARN_ONCE(get_logger(),
          "depth_scale is %.6f, not the common 1 raw unit = 1 mm -- 16UC1 values are raw units, not millimetres",
          frame.intrinsics.depth_scale);
    }
    if (want_depth_image || want_depth_color) {
      publishDepthImages(
          toDepthImageMsg(header, frame.depth, [](uint16_t v) { return v == kEsp876NoMeasurementCode; }),
          frame.intrinsics.depth_scale, color_range_, want_depth_image ? depth_image_pub_ : nullptr,
          want_depth_color ? depth_color_pub_ : nullptr);
    }
    if (want_depth_info) publishInfo(depth_info_pub_, frame.depth.width, frame.depth.height);
  } else {
    RCLCPP_WARN_ONCE(get_logger(), "grabbed frame has no depth plane");
  }
}

}  // namespace cndcam_ros

RCLCPP_COMPONENTS_REGISTER_NODE(cndcam_ros::UsbCameraNode)
