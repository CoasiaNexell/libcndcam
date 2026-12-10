// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Standalone entry point for GMSL Node 1 (capture+ISP). Same rationale as
// usb_camera_node_main.cpp: answers --help before rclcpp::init() touches any
// hardware; a component container loads the class directly instead.
#include <cstring>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cndcam_ros/gmsl_capture_isp_node.hpp"

namespace {

void printUsage() {
  std::cout <<
      "gmsl_capture_isp_node -- GMSL 2-Node, node 1 of 2: captures a CNS stereo pair (cndcam SDK)\n"
      "\n"
      "Does not open the camera when run with --help/-h.\n"
      "\n"
      "Published topics (relative to the node's namespace; camera.launch.py uses /<camera_name>):\n"
      "  left/image_raw     sensor_msgs/Image       (bgr8, ISP done, not yet rectified)\n"
      "  right/image_raw    sensor_msgs/Image       (bgr8, ISP done, not yet rectified)\n"
      "  left/camera_info   sensor_msgs/CameraInfo  (module calibration: raw K, D; R1, P1)\n"
      "  right/camera_info  sensor_msgs/CameraInfo  (raw K, D; R2, P2 with Tx = -fx'*baseline)\n"
      "\n"
      "Intended use: the node that owns the camera, consumed by stereo_depth_node (GMSL Node 2)\n"
      "in the same namespace -- see ../DESIGN.md §2.2/§5.\n"
      "\n"
      "Parameters:\n"
      "  camera_name     (string, default \"camera\")  frame_id prefix: left/right messages use\n"
      "                  \"<camera_name>_left_optical_frame\" / \"_right_optical_frame\" (no TF published)\n"
      "  camera_model    (string, default \"cns100\")  \"cns100\" or \"cns101\" only --\n"
      "                  internal backend names (e.g. \"cns_gmsl\") are rejected\n"
      "  left_serial, right_serial (string, default \"\")  /dev/video index (\"101\") or path\n"
      "                  (\"/dev/video101\" is normalised to \"101\"). Both empty = module default\n"
      "                  (left 101, right 100); otherwise both, two different devices. No\n"
      "                  image-pair source. The node refuses to start without\n"
      "                  the module's EEPROM calibration\n"
      "  module_profile  (string, default \"\" = the SW ISP's installed default)\n"
      "  width, height   (int, default 0 = device/profile default)\n"
      "  fps             (int, default 0 = device/profile default)\n"
      "\n"
      "The SDK picks the sensor mode from width/height/fps; the one opened is logged\n"
      "(\"eyes: ...; sensor mode N, WxH\").\n";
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
    auto node = std::make_shared<cndcam_ros::GmslCaptureIspNode>(options);
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("gmsl_capture_isp_node"), "fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
