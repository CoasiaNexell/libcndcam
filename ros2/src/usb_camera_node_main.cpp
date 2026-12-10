// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Standalone entry point for the USB 1-Node. Kept separate from the component
// library (usb_camera_node.cpp) so --help can be answered before
// rclcpp::init() touches any hardware; a component container loads the class
// directly through the plugin registration instead of this main().
#include <cstring>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cndcam_ros/usb_camera_node.hpp"

namespace {

void printUsage() {
  std::cout <<
      "usb_camera_node -- ROS 2 driver for a CND USB hardware-depth camera (cndcam SDK)\n"
      "\n"
      "Does not open the camera when run with --help/-h. Needs the module's calibration in its\n"
      "device flash: the node refuses to start when it cannot be read.\n"
      "\n"
      "Published topics (relative to the node's namespace; camera.launch.py uses /<camera_name>):\n"
      "  left/image_rect     sensor_msgs/Image       (bgr8, rectified on the chip, cndcam Frame.color)\n"
      "  left/camera_info    sensor_msgs/CameraInfo  (rectified: K = P, D empty, R = I)\n"
      "  depth/image_rect_raw sensor_msgs/Image      (16UC1 mm, aligned to left/image_rect, 0 = no data)\n"
      "  depth/camera_info   sensor_msgs/CameraInfo  (same as left/camera_info, depth is colour-aligned)\n"
      "  depth/image_color   sensor_msgs/Image       (bgr8, depth coloured as cndcam-viewer does)\n"
      "\n"
      "Parameters:\n"
      "  camera_name     (string, default \"camera\")  frame_id prefix: every message uses\n"
      "                  \"<camera_name>_left_optical_frame\" (no TF published)\n"
      "  camera_model    (string, default \"cnd110\")  \"cnd100\" or \"cnd110\" only --\n"
      "                  internal backend/transport names (e.g. \"cnd_usb\") are rejected\n"
      "  serial          (string, default \"\")        select a camera by serial\n"
      "  width, height   (int, default 0 = device/profile default)\n"
      "  fps             (int, default 0 = device/profile default)\n"
      "  publish_depth_color (bool, default true)  advertise depth/image_color at all\n"
      "\n"
      "depth/image_color's range is fixed by the calibrated baseline: 0.07-0.94 m below\n"
      "40 mm, else 0.19-2.83 m.\n";
}

}  // namespace

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i) {
    if (std::strcmp(argv[i], "--help") == 0 || std::strcmp(argv[i], "-h") == 0) {
      printUsage();
      return 0;
    }
  }

  rclcpp::init(argc, argv);

  try {
    rclcpp::NodeOptions options;
    auto node = std::make_shared<cndcam_ros::UsbCameraNode>(options);
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("usb_camera_node"), "fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
