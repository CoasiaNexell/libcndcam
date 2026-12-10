// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam_ros/msg_utils.hpp"

namespace cndcam_ros {

const char* encodingFor(cndcam::PixelFormat format) {
  switch (format) {
    case cndcam::PixelFormat::BGR8: return sensor_msgs::image_encodings::BGR8;
    case cndcam::PixelFormat::RGB8: return sensor_msgs::image_encodings::RGB8;
    case cndcam::PixelFormat::GRAY8: return sensor_msgs::image_encodings::MONO8;
    default: return "unknown";
  }
}

std::unique_ptr<sensor_msgs::msg::Image> toImageMsg(const std_msgs::msg::Header& header,
                                                    const cndcam::ImageBuffer& image, const char* encoding) {
  auto msg = std::make_unique<sensor_msgs::msg::Image>();
  msg->header = header;
  msg->height = static_cast<uint32_t>(image.height);
  msg->width = static_cast<uint32_t>(image.width);
  msg->encoding = encoding;
  msg->is_bigendian = 0;
  msg->step = static_cast<uint32_t>(image.stride);
  const size_t size = static_cast<size_t>(image.stride) * static_cast<size_t>(image.height);
  msg->data.assign(image.data, image.data + size);
  return msg;
}

sensor_msgs::msg::Image toDepthImageMsg(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& image) {
  sensor_msgs::msg::Image msg;
  msg.header = header;
  msg.height = static_cast<uint32_t>(image.height);
  msg.width = static_cast<uint32_t>(image.width);
  msg.encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  msg.is_bigendian = 0;
  msg.step = static_cast<uint32_t>(image.stride);
  const size_t size = static_cast<size_t>(image.stride) * static_cast<size_t>(image.height);
  msg.data.assign(image.data, image.data + size);
  return msg;
}

}  // namespace cndcam_ros
