// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Standalone entry point for GMSL Node 2 (rectify+depth). Same rationale as
// the other two nodes' main(): answers --help before rclcpp::init(). This
// node touches no hardware at all, so there is nothing to avoid here --
// the check is still useful for consistency and for catching a bad parameter
// (depth_backend) before anything subscribes.
#include <cstring>
#include <iostream>
#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "cndcam_ros/stereo_depth_node.hpp"

namespace {

void printUsage() {
  std::cout <<
      "stereo_depth_node -- GMSL 2-Node, node 2 of 2: rectifies + computes depth from a\n"
      "stereo pair received over ROS topics (cndcam SDK). Touches no hardware: opens no\n"
      "camera and reads no module memory -- the calibration comes from camera_info, and\n"
      "an invalid one is not used (depth stays off, throttled ERROR).\n"
      "\n"
      "Topics are relative to the node's namespace; camera.launch.py puts this node and\n"
      "gmsl_capture_isp_node in /<camera_name>, so they connect with no remapping.\n"
      "\n"
      "Subscribed topics:\n"
      "  left/image_raw, right/image_raw     sensor_msgs/Image (bgr8, from gmsl_capture_isp_node)\n"
      "  left/camera_info, right/camera_info sensor_msgs/CameraInfo (first valid pair: builds\n"
      "                                      the Rectifier; baseline from the right P Tx)\n"
      "\n"
      "Published topics:\n"
      "  left/image_rect      sensor_msgs/Image       (bgr8, rectified; its camera_info is\n"
      "                       left/camera_info from gmsl_capture_isp_node)\n"
      "  depth/image_rect_raw sensor_msgs/Image       (16UC1 mm, aligned to left/image_rect)\n"
      "  depth/camera_info    sensor_msgs/CameraInfo  (rectified: K = P, D empty, R = I)\n"
      "  depth/image_color    sensor_msgs/Image       (bgr8, depth coloured as cndcam-viewer does)\n"
      "\n"
      "Parameters:\n"
      "  camera_name      (string, default \"camera\")  frame_id prefix (same as node 1)\n"
      "  depth_backend    (string, default \"sgbm\")    \"sgbm\" or \"nsdnet\" (needs model_dir/model_path)\n"
      "  model_dir        (string, default \"\")        NSDNet engine folder, engine picked by baseline/size\n"
      "  model_path       (string, default \"\")        TensorRT engine file, wins over model_dir\n"
      "  engine_table     (string, default: the installed config/nsdnet_engines.yaml)  engine\n"
      "                   table for the automatic pick; not read when model_path is set\n"
      "  min_disparity    (int, default 0)\n"
      "  num_disparities  (int, default 128)\n"
      "  publish_depth_color (bool, default true)    advertise depth/image_color at all\n"
      "  gpu_rectify      (bool, default true)      rectify on the GPU and feed the depth engine\n"
      "                   device buffers (NSDNet); CPU fallback when unsupported\n"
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
    auto node = std::make_shared<cndcam_ros::StereoDepthNode>(options);
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("stereo_depth_node"), "fatal: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }

  rclcpp::shutdown();
  return 0;
}
