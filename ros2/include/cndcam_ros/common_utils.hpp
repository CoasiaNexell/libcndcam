// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <rclcpp/publisher.hpp>
#include <sensor_msgs/msg/image.hpp>

namespace cndcam_ros {

// A depth range in metres, for colourising depth.
struct DepthColorRange {
  double min_m;
  double max_m;
};

// depth/image_color's range, fixed by the calibrated baseline as
// cndcam-viewer's depthDisplayRange() does: a 20 mm module is short range
// (0.07..0.94 m), a 60 mm one long range (0.19..2.83 m), split at 40 mm.
DepthColorRange depthColorRangeFor(double baseline_m);

// A 16UC1 depth image coloured the way cndcam_imageviewer colours depth
// (image_viewer.cpp): values normalised linearly over [range.min_m,
// range.max_m] to 0..255 (saturating, so nearer is blue and farther red),
// COLORMAP_JET, and 0 ("no data") painted black. bgr8; header copied from
// `depth`.
sensor_msgs::msg::Image colorizeDepth(const sensor_msgs::msg::Image& depth, double depth_scale,
                                      const DepthColorRange& range);

// Publishes `depth` on depth_pub and its colouring on color_pub; a null
// publisher means that topic is not wanted. Coloured from the message as
// published, so the two topics always agree.
void publishDepthImages(sensor_msgs::msg::Image&& depth, double depth_scale, const DepthColorRange& range,
                        const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& depth_pub,
                        const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& color_pub);

}  // namespace cndcam_ros
