// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "cndcam/istereo_raw_source.hpp"

namespace cndcam_ros {

// GMSL 2-Node, node 1 of 2: captures a synchronized left/right pair through
// cndcam::IStereoRawSource (ISP done, not yet rectified -- "that responsibility
// belongs to cndcam_rectify + cndcam_calcdepth", per the SDK header) and
// publishes it. See ../DESIGN.md §2.2/§5.
class GmslCaptureIspNode : public rclcpp::Node {
public:
  explicit GmslCaptureIspNode(const rclcpp::NodeOptions& options);
  ~GmslCaptureIspNode() override;

private:
  void grabAndPublish();

  std::string left_optical_frame_id_;   // header.frame_id of left/image_raw
  std::string right_optical_frame_id_;  // header.frame_id of right/image_raw
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr right_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr right_info_pub_;
  // Built once from the calibration read at open; only the stamp changes per frame.
  sensor_msgs::msg::CameraInfo left_info_;
  sensor_msgs::msg::CameraInfo right_info_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<cndcam::IStereoRawSource> source_;
};

}  // namespace cndcam_ros
