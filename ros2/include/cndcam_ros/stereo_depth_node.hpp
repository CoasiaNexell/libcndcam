// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include "cndcam/stereo_calibration.hpp"
#include "cndcam/types.hpp"
#include "cndcam/icalc_depth.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam_ros/common_utils.hpp"

namespace cndcam_ros {

// GMSL 2-Node, node 2 of 2: subscribes to the left/right pair GmslCaptureIspNode
// publishes (no camera access of its own), rectifies it (cndcam_rectify) and
// computes depth from it (cndcam_calcdepth). See ../DESIGN.md §2.2/§5.
class StereoDepthNode : public rclcpp::Node {
public:
  explicit StereoDepthNode(const rclcpp::NodeOptions& options);

private:
  using SyncPolicy = message_filters::sync_policies::ExactTime<sensor_msgs::msg::Image, sensor_msgs::msg::Image>;

  void onPair(const sensor_msgs::msg::Image::ConstSharedPtr& left_msg,
              const sensor_msgs::msg::Image::ConstSharedPtr& right_msg);
  // Keeps the latest left/right camera_info (Node 1's calibration) until the
  // Rectifier is built from it.
  void onCameraInfo(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg, bool left);
  // StereoRectifyParams from the kept camera_info pair (checked with
  // checkStereoCameraInfo()); baseline from the right P's Tx. False, with
  // `why`, when the pair fails the check; `warnings` gets what only looks
  // wrong, which initRectifier() logs once.
  bool rectifyParamsFromCameraInfo(cndcam::StereoRectifyParams& params, std::string& why,
                                   std::vector<std::string>& warnings) const;
  // Builds the Rectifier and depth backend on a pair, once the actual
  // width/height are known. A camera_info problem leaves it to the next pair;
  // any other failure is final (rectifier_init_attempted_). See DESIGN.md §5.
  bool initRectifier(int width, int height);
  // GPU rectify: rectified pair stays in device memory for the depth engine;
  // left/image_rect is downloaded only for a subscriber. False when rectifyCuda
  // failed and the caller should take the CPU path for this pair.
  bool onPairGpu(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& left,
                 const cndcam::ImageBuffer& right, bool want_rect, bool want_depth_image, bool want_depth_info,
                 bool want_depth_color);
  void publishDepth(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& depth,
                    const cndcam::Intrinsics& intrinsics, bool want_depth_image, bool want_depth_info,
                    bool want_depth_color);

  std::string depth_backend_;
  int min_disparity_;
  int num_disparities_;
  std::string model_path_;  // explicit engine; wins over model_dir_
  std::string model_dir_;   // folder the engine table's relative file names are in
  std::string engine_table_;  // NSDNet engine table YAML (config/nsdnet_engines.yaml)
  std::string left_optical_frame_id_;  // <camera_name>_left_optical_frame

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_rect_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_color_pub_;  // null when publish_depth_color is false
  DepthColorRange color_range_{0.0, 0.0};  // set from the calibrated baseline in initRectifier()

  message_filters::Subscriber<sensor_msgs::msg::Image> left_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image> right_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_sub_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr left_info_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr right_info_;

  std::unique_ptr<cndcam::Rectifier> rectifier_;
  std::unique_ptr<cndcam::ICalcDepth> calc_depth_;
  bool rectifier_init_attempted_ = false;
  bool gpu_rectify_ = true;         // parameter gpu_rectify
  bool use_gpu_path_ = false;       // gpu_rectify and every link supports it (decided in initRectifier)
  cndcam::ICudaInputLease* leased_engine_ = nullptr;  // calc_depth_ when it takes a lease
  std::vector<uint8_t> depth_host_; // host copy of the device depth, reused
};

}  // namespace cndcam_ros
