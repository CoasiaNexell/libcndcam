// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/common_utils.hpp"

#include <sensor_msgs/image_encodings.hpp>

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <cstring>
#include <memory>

namespace cndcam_ros {

DepthColorRange depthColorRangeFor(double baseline_m) {
  return baseline_m < 0.04 ? DepthColorRange{0.07, 0.94} : DepthColorRange{0.19, 2.83};
}

sensor_msgs::msg::Image colorizeDepth(const sensor_msgs::msg::Image& depth, double depth_scale,
                                      const DepthColorRange& range) {
  const cv::Mat d16(static_cast<int>(depth.height), static_cast<int>(depth.width), CV_16UC1,
                    const_cast<uint8_t*>(depth.data.data()), depth.step);

  // Same arithmetic as cndcam_imageviewer: raw Z16 units, a span of at least
  // one unit, convertTo() saturating below min / above max.
  const double scale = depth_scale > 0 ? depth_scale : 0.001;
  const double lo_raw = range.min_m / scale;
  const double max_raw = range.max_m / scale;
  const double span = (max_raw - lo_raw) > 1.0 ? (max_raw - lo_raw) : 1.0;
  cv::Mat d8;
  d16.convertTo(d8, CV_8U, 255.0 / span, -lo_raw * 255.0 / span);
  cv::Mat cmap;
  cv::applyColorMap(d8, cmap, cv::COLORMAP_JET);
  cmap.setTo(cv::Scalar(0, 0, 0), d16 == 0);

  sensor_msgs::msg::Image out;
  out.header = depth.header;
  out.height = depth.height;
  out.width = depth.width;
  out.encoding = sensor_msgs::image_encodings::BGR8;
  out.is_bigendian = 0;
  out.step = static_cast<uint32_t>(cmap.cols * 3);
  out.data.resize(static_cast<size_t>(out.step) * out.height);
  for (int y = 0; y < cmap.rows; ++y) {
    std::memcpy(out.data.data() + static_cast<size_t>(y) * out.step, cmap.ptr(y), out.step);
  }
  return out;
}

void publishDepthImages(sensor_msgs::msg::Image&& depth, double depth_scale, const DepthColorRange& range,
                        const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& depth_pub,
                        const rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr& color_pub) {
  if (color_pub) {
    color_pub->publish(std::make_unique<sensor_msgs::msg::Image>(colorizeDepth(depth, depth_scale, range)));
  }
  if (depth_pub) {
    depth_pub->publish(std::make_unique<sensor_msgs::msg::Image>(std::move(depth)));
  }
}

}  // namespace cndcam_ros
