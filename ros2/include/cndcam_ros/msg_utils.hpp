// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <cstdint>
#include <cstring>
#include <memory>

#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/header.hpp>

#include "cndcam/types.hpp"

namespace cndcam_ros {

// One interval for every throttled log line: a failure that repeats per
// frame or per 10 ms timer tick logs at most this often.
constexpr int kLogThrottleMs = 1000;

// ROS encoding for an SDK colour format; "unknown" for anything else.
const char* encodingFor(cndcam::PixelFormat format);

// A copy of `image` as a message, built in a unique_ptr so that publishing it
// by move hands the buffer to an intra-process subscriber without another copy.
std::unique_ptr<sensor_msgs::msg::Image> toImageMsg(const std_msgs::msg::Header& header,
                                                    const cndcam::ImageBuffer& image, const char* encoding);

// A Z16 plane as a 16UC1 message: a plain copy, or (second form) a copy
// that writes 0 -- REP-118 "no data" -- wherever zero_if(value) holds, in the
// same pass.
sensor_msgs::msg::Image toDepthImageMsg(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& image);

template <typename ZeroIf>
sensor_msgs::msg::Image toDepthImageMsg(const std_msgs::msg::Header& header, const cndcam::ImageBuffer& image,
                                        ZeroIf zero_if) {
  sensor_msgs::msg::Image msg;
  msg.header = header;
  msg.height = static_cast<uint32_t>(image.height);
  msg.width = static_cast<uint32_t>(image.width);
  msg.encoding = sensor_msgs::image_encodings::TYPE_16UC1;
  msg.is_bigendian = 0;
  msg.step = static_cast<uint32_t>(image.stride);
  const size_t size = static_cast<size_t>(image.stride) * static_cast<size_t>(image.height);
  msg.data.resize(size);
  for (size_t i = 0; i < size / sizeof(uint16_t); ++i) {
    uint16_t value;
    std::memcpy(&value, image.data + i * sizeof(uint16_t), sizeof(value));
    if (zero_if(value)) value = 0;
    std::memcpy(msg.data.data() + i * sizeof(uint16_t), &value, sizeof(value));
  }
  return msg;
}

}  // namespace cndcam_ros
