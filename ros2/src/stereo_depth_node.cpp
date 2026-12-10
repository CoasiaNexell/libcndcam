// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/stereo_depth_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <sensor_msgs/image_encodings.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/core.hpp>
#include <opencv2/core/cuda.hpp>

#include "cndcam/calc_depth_factory.hpp"
#include "cndcam_ros/camera_info.hpp"
#include "cndcam_ros/msg_utils.hpp"
#include "rclcpp_components/register_node_macro.hpp"

namespace cndcam_ros {

namespace {

cndcam::PixelFormat formatFor(const std::string& encoding) {
  if (encoding == sensor_msgs::image_encodings::BGR8) return cndcam::PixelFormat::BGR8;
  if (encoding == sensor_msgs::image_encodings::RGB8) return cndcam::PixelFormat::RGB8;
  if (encoding == sensor_msgs::image_encodings::MONO8) return cndcam::PixelFormat::GRAY8;
  return cndcam::PixelFormat::Unknown;
}

// Non-owning view into a received Image message's buffer -- no copy. Valid
// only as long as the owning Image::ConstSharedPtr is alive.
cndcam::ImageBuffer wrapImage(const sensor_msgs::msg::Image& msg) {
  cndcam::ImageBuffer buf;
  buf.data = msg.data.data();
  buf.width = static_cast<int>(msg.width);
  buf.height = static_cast<int>(msg.height);
  buf.stride = static_cast<int>(msg.step);
  buf.format = formatFor(msg.encoding);
  return buf;
}

// Rectifier's CameraIntrinsics -> the Intrinsics StereoParams takes. The
// rectified image is undistorted, so no distortion model carries over.
cndcam::Intrinsics toIntrinsics(const cndcam::CameraIntrinsics& src) {
  cndcam::Intrinsics dst;
  dst.width = src.width;
  dst.height = src.height;
  dst.fx = src.fx;
  dst.fy = src.fy;
  dst.cx = src.cx;
  dst.cy = src.cy;
  return dst;
}

// The NSDNet engine table (config/nsdnet_engines.yaml), in the structure of
// cndcam-viewer's depth_engines.nsdnet.engines. Read with OpenCV's
// FileStorage, as the viewer reads its own, so no YAML library is added.
struct EngineTable {
  struct Size {
    int width = 0, height = 0;  // rectified output size
    std::string file;
  };
  struct Group {
    double baseline_mm = 0.0;
    std::vector<Size> sizes;
  };
  double baseline_match_mm = 0.0;
  std::vector<Group> groups;
};

// False, with `why`, when the file cannot be read or is not a table.
bool loadEngineTable(const std::string& path, EngineTable& table, std::string& why) {
  cv::FileStorage fs;
  try {
    fs.open(path, cv::FileStorage::READ);
  } catch (const cv::Exception& e) {
    why = path + ": " + e.what();
    return false;
  }
  if (!fs.isOpened()) {
    why = path + ": cannot be read";
    return false;
  }
  const cv::FileNode root = fs["cndcam_ros_engines"];
  if (root.empty() || static_cast<int>(root["version"]) != 1) {
    why = path + ": no cndcam_ros_engines section with version 1";
    return false;
  }
  const cv::FileNode nsdnet = root["depth_engines"]["nsdnet"];
  table = EngineTable{};
  table.baseline_match_mm = static_cast<double>(nsdnet["baseline_match_mm"]);
  const cv::FileNode groups = nsdnet["engines"];
  if (!(table.baseline_match_mm > 0.0) || !groups.isSeq() || groups.size() == 0) {
    why = path + ": depth_engines.nsdnet needs baseline_match_mm > 0 and a non-empty engines list";
    return false;
  }
  for (const cv::FileNode& g : groups) {
    EngineTable::Group group;
    group.baseline_mm = static_cast<double>(g["baseline_mm"]);
    const cv::FileNode sizes = g["sizes"];
    if (!(group.baseline_mm > 0.0) || !sizes.isSeq()) {
      why = path + ": each engines entry needs baseline_mm > 0 and a sizes list";
      return false;
    }
    for (const cv::FileNode& e : sizes) {
      EngineTable::Size size;
      size.width = static_cast<int>(e["width"]);
      size.height = static_cast<int>(e["height"]);
      size.file = static_cast<std::string>(e["file"]);
      if (size.width <= 0 || size.height <= 0 || size.file.empty()) {
        why = path + ": each sizes entry needs width, height and file";
        return false;
      }
      group.sizes.push_back(std::move(size));
    }
    table.groups.push_back(std::move(group));
  }
  return true;
}

// The engine file for this baseline and rectified size, as cndcam-viewer's CNS
// session picks it: the nearest baseline group within baseline_match_mm (the
// later group on a tie), then the exact size. "" with `why` when none applies.
std::string pickEngine(const EngineTable& table, double baseline_m, int width, int height, std::string& why) {
  const double mm = baseline_m * 1000.0;
  const EngineTable::Group* group = nullptr;
  double best = table.baseline_match_mm;
  for (const EngineTable::Group& g : table.groups) {
    const double d = std::fabs(g.baseline_mm - mm);
    if (d <= best) {
      group = &g;
      best = d;
    }
  }
  if (!group) {
    char text[96];
    std::snprintf(text, sizeof(text), "no engine group within %g mm of a %.1f mm baseline", table.baseline_match_mm, mm);
    why = text;
    return "";
  }
  for (const EngineTable::Size& s : group->sizes) {
    if (s.width == width && s.height == height) return s.file;
  }
  why = "no engine for a " + std::to_string(width) + "x" + std::to_string(height) + " rectified output";
  return "";
}

// One eye of the calibration as Rectifier takes it -- the unrectified
// window's size, K and D -- from a CameraInfo without a checkEyeCameraInfo()
// error (so the model is one of the three and D has its
// count). Rectifier goes by the coefficient count (rectify.cpp): four for
// equidistant, otherwise the pinhole model with num_dist of them.
cndcam::DistortionModel eyeFromCameraInfo(const sensor_msgs::msg::CameraInfo& info, cndcam::CameraIntrinsics& eye) {
  eye = cndcam::CameraIntrinsics{};
  eye.width = static_cast<int>(info.width);
  eye.height = static_cast<int>(info.height);
  eye.fx = info.k[0];
  eye.fy = info.k[4];
  eye.cx = info.k[2];
  eye.cy = info.k[5];
  std::copy(info.d.begin(), info.d.end(), eye.dist);
  eye.num_dist = static_cast<int>(info.d.size());
  if (info.distortion_model == "equidistant") return cndcam::DistortionModel::Equidistant;
  if (info.distortion_model == "rational_polynomial") return cndcam::DistortionModel::RationalPolynomial;
  return cndcam::DistortionModel::PlumbBob;
}

int cvTypeFor(cndcam::PixelFormat fmt) {
  switch (fmt) {
    case cndcam::PixelFormat::BGR8:
    case cndcam::PixelFormat::RGB8: return CV_8UC3;
    case cndcam::PixelFormat::GRAY8: return CV_8UC1;
    case cndcam::PixelFormat::Z16: return CV_16UC1;
    default: return -1;
  }
}

// Device -> host copy of a rectifier/engine output into `dst` (packed rows).
// The producer has finished writing it when its call returns (Rectifier and
// NSDNet both synchronise their streams), so a plain download is ordered.
// False when the format is unknown or OpenCV has no CUDA.
bool downloadCuda(const cndcam::CudaImageBuffer& src, cv::Mat& dst) {
  const int type = cvTypeFor(src.format);
  if (src.empty() || type < 0) return false;
  try {
    const cv::cuda::GpuMat gpu(src.height, src.width, type, const_cast<void*>(src.data),
                               static_cast<size_t>(src.stride));
    gpu.download(dst);
  } catch (const cv::Exception&) {
    return false;
  }
  return true;
}

cndcam::ImageBuffer hostView(const cv::Mat& m, cndcam::PixelFormat fmt) {
  cndcam::ImageBuffer b;
  b.data = m.data;
  b.width = m.cols;
  b.height = m.rows;
  b.stride = static_cast<int>(m.step);
  b.format = fmt;
  return b;
}

}  // namespace

StereoDepthNode::StereoDepthNode(const rclcpp::NodeOptions& options)
    : rclcpp::Node("stereo_depth_node", options) {
  depth_backend_ = declare_parameter<std::string>("depth_backend", "sgbm");
  min_disparity_ = declare_parameter<int>("min_disparity", 0);
  num_disparities_ = declare_parameter<int>("num_disparities", 128);
  model_path_ = declare_parameter<std::string>("model_path", "");
  model_dir_ = declare_parameter<std::string>("model_dir", "");
  // Default: the table installed with this package. Read only when the engine
  // is picked automatically (no model_path).
  std::string default_engine_table;
  try {
    default_engine_table = ament_index_cpp::get_package_share_directory("cndcam_ros") + "/config/nsdnet_engines.yaml";
  } catch (const std::exception&) {
    // Not installed as a package: no default; the pick then fails with the reason.
  }
  engine_table_ = declare_parameter<std::string>("engine_table", default_engine_table);
  if (depth_backend_ == "nsdnet" && model_path_.empty() && model_dir_.empty()) {
    throw std::invalid_argument(
        "depth_backend \"nsdnet\" needs an engine: set model_dir (the folder holding "
        "nsdnet_*.engine, e.g. a libcndcam checkout's resource/models) or model_path");
  }
  left_optical_frame_id_ = declare_parameter<std::string>("camera_name", "camera") + "_left_optical_frame";
  const bool publish_depth_color = declare_parameter<bool>("publish_depth_color", true);
  // Rectify on the GPU and hand the rectified pair to the depth engine in
  // device memory (DESIGN.md §6); the CPU path when the SDK or backend cannot.
  gpu_rectify_ = declare_parameter<bool>("gpu_rectify", true);

  // Namespace-relative names in the camera's namespace, next to
  // GmslCaptureIspNode's. No left/camera_info here: GmslCaptureIspNode
  // publishes it (raw K/D plus R1/P1), and the one message describes both
  // left/image_raw and this node's left/image_rect (DESIGN.md §4).
  left_rect_pub_ = create_publisher<sensor_msgs::msg::Image>("left/image_rect", rclcpp::SensorDataQoS());
  depth_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_rect_raw", rclcpp::SensorDataQoS());
  depth_info_pub_ = create_publisher<sensor_msgs::msg::CameraInfo>("depth/camera_info", rclcpp::SensorDataQoS());
  if (publish_depth_color) {
    depth_color_pub_ = create_publisher<sensor_msgs::msg::Image>("depth/image_color", rclcpp::SensorDataQoS());
  }

  // This node touches no hardware at all: it opens no camera and reads no
  // module memory (EEPROM). The calibration comes from the left/right
  // camera_info GmslCaptureIspNode (Node 1) publishes -- Node 1 reads the
  // EEPROM once, at open -- and the frames from Node 1's image_raw topics
  // (DESIGN.md §5).
  calc_depth_ = cndcam::createCalcDepth(depth_backend_);
  if (!calc_depth_) {
    throw std::runtime_error("createCalcDepth(\"" + depth_backend_ + "\") returned null");
  }
  RCLCPP_INFO(get_logger(), "depth backend: %s", depth_backend_.c_str());

  // Subscribed under the same namespace-relative names GmslCaptureIspNode
  // publishes, so in one namespace the two connect with no remapping.
  left_sub_.subscribe(this, "left/image_raw", rclcpp::SensorDataQoS().get_rmw_qos_profile());
  right_sub_.subscribe(this, "right/image_raw", rclcpp::SensorDataQoS().get_rmw_qos_profile());
  sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(SyncPolicy(10), left_sub_, right_sub_);
  // ExactTime: both topics come from one GmslCaptureIspNode::grabFrame() call
  // and share the identical header.stamp, so no slop/approximation is needed.
  sync_->registerCallback(std::bind(&StereoDepthNode::onPair, this, std::placeholders::_1, std::placeholders::_2));

  // The calibration, once: the latest left and right camera_info are kept
  // until the Rectifier is built from them, then the subscriptions are
  // dropped (Node 1 publishes the same values on every frame, built once
  // from the EEPROM read at its open). A pair that fails the check is not
  // used: depth stays off, with a throttled ERROR, until a valid one arrives.
  left_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "left/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { onCameraInfo(msg, true); });
  right_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      "right/camera_info", rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { onCameraInfo(msg, false); });
}

void StereoDepthNode::onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg, bool left) {
  (left ? left_info_ : right_info_) = msg;
}

bool StereoDepthNode::rectifyParamsFromCameraInfo(cndcam::StereoRectifyParams& params, std::string& why,
                                                  std::vector<std::string>& warnings) const {
  const sensor_msgs::msg::CameraInfo& l = *left_info_;
  const sensor_msgs::msg::CameraInfo& r = *right_info_;
  // The check Node 1 applied before publishing them (camera_info.cpp).
  const CameraInfoCheck check = checkStereoCameraInfo(l, r);
  warnings = check.warnings;
  if (!check.ok()) {
    why = check.error;
    return false;
  }
  params = cndcam::StereoRectifyParams{};
  params.distortion_model = eyeFromCameraInfo(l, params.left);
  eyeFromCameraInfo(r, params.right);
  std::copy(l.r.begin(), l.r.end(), params.R1);
  std::copy(r.r.begin(), r.r.end(), params.R2);
  std::copy(l.p.begin(), l.p.end(), params.P1);
  std::copy(r.p.begin(), r.p.end(), params.P2);
  // stereo_image_proc convention: the right P carries Tx = -fx' * B.
  params.baseline_m = baselineFromCameraInfo(r);
  // CameraInfo has no field for a rectified size different from the raw
  // window, so the rectified output is taken to be the input size
  // (rect_width/rect_height 0). Node 1 warns at open for a mode where they
  // differ (DESIGN.md §5).
  params.rect_width = 0;
  params.rect_height = 0;
  return true;
}

bool StereoDepthNode::initRectifier(int width, int height) {
  // A camera_info problem is not final: nothing is built, and the next pair
  // tries again with the latest camera_info (throttled ERROR meanwhile).
  cndcam::StereoRectifyParams rectify_params;
  std::string why;
  std::vector<std::string> calib_warnings;
  if (!rectifyParamsFromCameraInfo(rectify_params, why, calib_warnings)) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                          "calibration from camera_info unusable: %s -- not initializing; depth/rectify off "
                          "until a valid left/right camera_info arrives", why.c_str());
    return false;
  }
  if (rectify_params.left.width != width || rectify_params.left.height != height) {
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                          "image_raw is %dx%d but camera_info is for %dx%d -- not initializing; depth/rectify "
                          "off until they match", width, height, rectify_params.left.width,
                          rectify_params.left.height);
    return false;
  }
  // From here on a failure is not about camera_info, and is final. This runs
  // once, so each warning is logged once.
  rectifier_init_attempted_ = true;
  for (const auto& w : calib_warnings) {
    RCLCPP_WARN(get_logger(), "calibration from camera_info: %s -- continuing", w.c_str());
  }
  left_info_sub_.reset();
  right_info_sub_.reset();
  RCLCPP_INFO(get_logger(), "calibration received from left/right camera_info (%ux%u, %s)", left_info_->width,
              left_info_->height, left_info_->distortion_model.c_str());
  RCLCPP_INFO(get_logger(), "rectifier initialized from camera_info: %dx%d, %zu+%zu coeffs, baseline %.5f m "
              "(right P Tx)", width, height, left_info_->d.size(), right_info_->d.size(), rectify_params.baseline_m);

  rectifier_ = std::make_unique<cndcam::Rectifier>(rectify_params);
  if (!rectifier_->ready()) {
    RCLCPP_ERROR(get_logger(), "Rectifier not ready for %dx%d -- depth/rectify output disabled", width, height);
    rectifier_.reset();
    return false;
  }

  // The depth engine computes Z = fx * B / d, so it needs the camera model of
  // the image it is matching -- the rectified one. Left unset, SGBM falls back
  // to an fx estimated from the frame width and the distances come out wrong.
  // leftRectifiedIntrinsics() is built from P1 (rectify.cpp), the same source
  // cndcam-viewer's CNS session prefers.
  cndcam::StereoParams depth_params;
  depth_params.width = rectify_params.outputWidth();
  depth_params.height = rectify_params.outputHeight();
  depth_params.left_intrinsics = toIntrinsics(rectifier_->leftRectifiedIntrinsics());
  depth_params.right_intrinsics = toIntrinsics(rectifier_->rightRectifiedIntrinsics());
  depth_params.baseline_m = rectifier_->baseline();
  depth_params.min_disparity = min_disparity_;
  depth_params.num_disparities = num_disparities_;
  depth_params.model_path = model_path_;

  if (depth_backend_ == "nsdnet") {
    if (depth_params.model_path.empty()) {
      std::string why;
      EngineTable table;
      const std::string file =
          loadEngineTable(engine_table_, table, why)
              ? pickEngine(table, depth_params.baseline_m, depth_params.width, depth_params.height, why)
              : "";
      if (file.empty()) {
        RCLCPP_ERROR(get_logger(), "NSDNet: %s -- depth/rectify output disabled", why.c_str());
        rectifier_.reset();
        return false;
      }
      const std::filesystem::path engine(file);
      depth_params.model_path = (engine.is_absolute() ? engine : std::filesystem::path(model_dir_) / engine).string();
      std::error_code ec;
      if (!std::filesystem::is_regular_file(depth_params.model_path, ec)) {
        RCLCPP_ERROR(get_logger(), "NSDNet: engine not found: %s -- depth/rectify output disabled",
                     depth_params.model_path.c_str());
        rectifier_.reset();
        return false;
      }
      RCLCPP_INFO(get_logger(), "NSDNet engine (auto, %.1f mm baseline, %dx%d): %s",
                  depth_params.baseline_m * 1000.0, depth_params.width, depth_params.height,
                  depth_params.model_path.c_str());
    } else {
      RCLCPP_INFO(get_logger(), "NSDNet engine (model_path): %s", depth_params.model_path.c_str());
    }
    // As cndcam-viewer's CNS session and tutorial_stereo: RGB input,
    // normalized as (pixel/255 - mean) / std with ImageNet mean/std, the
    // rectified image letterboxed into the engine input (the default). No
    // float disparity read back: only metric depth is published, as in
    // tutorial_stereo's headless runs; no filtered-depth copy either.
    depth_params.model_input_rgb = true;
    depth_params.model_mean_std_en = true;
    const double mean[] = {0.485, 0.456, 0.406};
    const double stddev[] = {0.229, 0.224, 0.225};
    for (int c = 0; c < 3; ++c) {
      depth_params.model_mean[c] = mean[c];
      depth_params.model_std[c] = stddev[c];
    }
    depth_params.model_letterbox = true;
    depth_params.model_disparity_output = false;
  }

  if (!calc_depth_->open(depth_params)) {
    RCLCPP_ERROR(get_logger(), "ICalcDepth::open() failed for backend \"%s\" -- depth/rectify output disabled",
                depth_backend_.c_str());
    rectifier_.reset();
    return false;
  }

  // GPU path only when every link has one: the Rectifier's device backend
  // (an SDK built with CUDA) and a backend that takes device input (NSDNet;
  // SGBM does not).
  use_gpu_path_ = false;
  if (gpu_rectify_) {
    if (!rectifier_->hasCudaOutput()) {
      RCLCPP_INFO(get_logger(), "gpu_rectify: the Rectifier has no CUDA device path -- rectifying on the CPU");
    } else if (!calc_depth_->supportsCudaInput()) {
      RCLCPP_INFO(get_logger(), "gpu_rectify: backend \"%s\" takes no device input -- rectifying on the CPU",
                  depth_backend_.c_str());
    } else {
      use_gpu_path_ = true;
      leased_engine_ = dynamic_cast<cndcam::ICudaInputLease*>(calc_depth_.get());
    }
  }
  RCLCPP_INFO(get_logger(), "rectify: %s%s", use_gpu_path_ ? "GPU (device buffers into the depth engine)" : "CPU",
              use_gpu_path_ ? (leased_engine_ ? ", leased input" : ", owned input") : "");

  color_range_ = depthColorRangeFor(depth_params.baseline_m);
  if (depth_color_pub_) {
    RCLCPP_INFO(get_logger(), "depth/image_color range: %.2f..%.2f m", color_range_.min_m, color_range_.max_m);
  }

  RCLCPP_INFO(get_logger(),
              "rectifier + depth backend ready: input %dx%d -> rectified %dx%d, "
              "fx=%.3f fy=%.3f cx=%.3f cy=%.3f, baseline %.5f m",
              width, height, depth_params.width, depth_params.height,
              depth_params.left_intrinsics.fx, depth_params.left_intrinsics.fy,
              depth_params.left_intrinsics.cx, depth_params.left_intrinsics.cy, depth_params.baseline_m);
  return true;
}

void StereoDepthNode::onPair(const sensor_msgs::msg::Image::ConstSharedPtr& left_msg,
                              const sensor_msgs::msg::Image::ConstSharedPtr& right_msg) {
  const bool want_rect = left_rect_pub_->get_subscription_count() > 0;
  const bool want_depth_image = depth_pub_->get_subscription_count() > 0;
  const bool want_depth_info = depth_info_pub_->get_subscription_count() > 0;
  const bool want_depth_color = depth_color_pub_ && depth_color_pub_->get_subscription_count() > 0;
  const bool want_depth = want_depth_image || want_depth_info || want_depth_color;
  if (!want_rect && !want_depth) {
    return;
  }

  if (!rectifier_ && !rectifier_init_attempted_) {
    if (!left_info_ || !right_info_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                           "waiting for left/right camera_info from gmsl_capture_isp_node");
      return;
    }
    initRectifier(static_cast<int>(left_msg->width), static_cast<int>(left_msg->height));
  }
  if (!rectifier_) {
    return;  // Stayed uninitialized; initRectifier() already logged why.
  }

  const cndcam::ImageBuffer left_buf = wrapImage(*left_msg);
  const cndcam::ImageBuffer right_buf = wrapImage(*right_msg);
  std_msgs::msg::Header header = left_msg->header;
  header.frame_id = left_optical_frame_id_;

  if (use_gpu_path_ && onPairGpu(header, left_buf, right_buf, want_rect, want_depth_image, want_depth_info,
                                 want_depth_color)) {
    return;
  }

  if (!rectifier_->rectify(left_buf, right_buf)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "Rectifier::rectify() failed");
    return;
  }

  if (want_rect) {
    left_rect_pub_->publish(toImageMsg(header, rectifier_->leftRect(), sensor_msgs::image_encodings::BGR8));
  }

  if (want_depth) {
    cndcam::Frame out;
    if (!calc_depth_->calc(rectifier_->leftRect(), rectifier_->rightRect(), out)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "ICalcDepth::calc() failed");
      return;
    }
    publishDepth(header, out.depth, out.intrinsics, want_depth_image, want_depth_info, want_depth_color);
  }
}

bool StereoDepthNode::onPairGpu(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& left,
                                const cndcam::ImageBuffer& right, bool want_rect, bool want_depth_image,
                                bool want_depth_info, bool want_depth_color) {
  // Upload + remap on the device; the rectified pair stays there.
  if (!rectifier_->rectifyCuda(left, right)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs,
                         "Rectifier::rectifyCuda() failed -- this pair goes through the CPU path");
    return false;
  }
  const cndcam::CudaImageBuffer left_rect = rectifier_->leftRectCuda();
  const cndcam::CudaImageBuffer right_rect = rectifier_->rightRectCuda();
  // Keeps the two output slots from being recycled while the engine reads them.
  const std::shared_ptr<void> lease = rectifier_->cudaOutputLease();

  if (want_rect) {
    // The only download of the rectified image, and only for a subscriber.
    auto msg = std::make_unique<sensor_msgs::msg::Image>();
    msg->header = header;
    msg->height = static_cast<uint32_t>(left_rect.height);
    msg->width = static_cast<uint32_t>(left_rect.width);
    msg->encoding = sensor_msgs::image_encodings::BGR8;
    msg->is_bigendian = 0;
    msg->step = static_cast<uint32_t>(left_rect.width * 3);
    msg->data.resize(static_cast<size_t>(msg->step) * msg->height);
    cv::Mat host(left_rect.height, left_rect.width, CV_8UC3, msg->data.data(), msg->step);
    if (!downloadCuda(left_rect, host) || host.data != msg->data.data()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "left/image_rect download from the GPU failed");
    } else {
      left_rect_pub_->publish(std::move(msg));
    }
  }

  if (want_depth_image || want_depth_info || want_depth_color) {
    cndcam::Frame out;
    bool ok;
    if (leased_engine_ && lease) {
      ok = leased_engine_->calcCudaWithLease(left_rect, right_rect, lease, out);
    } else {
      ok = calc_depth_->calcCuda(left_rect, right_rect, out);
    }
    if (!ok) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "ICalcDepth::calcCuda() failed: %s",
                           calc_depth_->lastStatus().toString().c_str());
      return true;  // Rectified on the device already; not worth redoing on the CPU.
    }
    // The device path returns depth in device memory only.
    cndcam::ImageBuffer depth = out.depth;
    if (depth.empty() && !out.cuda_depth.empty()) {
      const cndcam::CudaImageBuffer& d = out.cuda_depth;
      depth_host_.resize(static_cast<size_t>(d.width) * d.height * sizeof(uint16_t));
      cv::Mat host(d.height, d.width, CV_16UC1, depth_host_.data());
      if (!downloadCuda(d, host) || host.data != depth_host_.data()) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), kLogThrottleMs, "depth download from the GPU failed");
        return true;
      }
      depth = hostView(host, cndcam::PixelFormat::Z16);
    }
    publishDepth(header, depth, out.intrinsics, want_depth_image, want_depth_info, want_depth_color);
  }
  return true;
}

void StereoDepthNode::publishDepth(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& depth,
                                   const cndcam::Intrinsics& intrinsics, bool want_depth_image,
                                   bool want_depth_info, bool want_depth_color) {
  if (depth.empty()) return;
  if (want_depth_image || want_depth_color) {
    // Published as the backend computed it; 0 is its "no data".
    publishDepthImages(toDepthImageMsg(header, depth), intrinsics.depth_scale, color_range_,
                       want_depth_image ? depth_pub_ : nullptr, want_depth_color ? depth_color_pub_ : nullptr);
  }
  if (want_depth_info) {
    // Depth is computed on the rectified pair: K = P (rectified), D empty, R = I.
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(
        rectifiedCameraInfo(intrinsics.width, intrinsics.height, intrinsics));
    info->header = header;
    depth_info_pub_->publish(std::move(info));
  }
}

}  // namespace cndcam_ros

RCLCPP_COMPONENTS_REGISTER_NODE(cndcam_ros::StereoDepthNode)
