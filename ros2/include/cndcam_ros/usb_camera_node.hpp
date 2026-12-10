// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "cndcam/idepth_camera.hpp"
#include "cndcam_ros/common_utils.hpp"

namespace cndcam_ros {

// ROS 2 driver for one CND (USB) hardware-depth camera: a single
// cndcam::IDepthCamera::grabFrame() call already returns colour, depth and
// intrinsics together, so this is the "USB 1-Node" side of the design (see
// ../DESIGN.md).
class UsbCameraNode : public rclcpp::Node {
public:
  explicit UsbCameraNode(const rclcpp::NodeOptions& options);
  ~UsbCameraNode() override;

private:
  void grabAndPublish();

  std::string optical_frame_id_;  // <camera_name>_left_optical_frame: header.frame_id of every message
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr left_image_pub_;  // left/image_rect
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr left_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_image_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr depth_info_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr depth_color_pub_;  // null when publish_depth_color is false
  DepthColorRange color_range_{0.0, 0.0};
  rclcpp::TimerBase::SharedPtr timer_;
  std::shared_ptr<cndcam::IDepthCamera> camera_;
};

}  // namespace cndcam_ros
