// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
//
// checkStereoCameraInfo(): what stops the nodes (no calibration) and what
// only warns (values that look wrong but still make one).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>

#include "cndcam_ros/camera_info.hpp"

using cndcam_ros::checkStereoCameraInfo;
using sensor_msgs::msg::CameraInfo;

namespace {

// A plausible 1920x1080 pinhole eye; `tx` is P[3] (-fx' * B for the right eye).
CameraInfo eye(double tx) {
  CameraInfo info;
  info.width = 1920;
  info.height = 1080;
  info.distortion_model = "plumb_bob";
  info.d = {0.01, -0.02, 0.0, 0.0, 0.0};
  info.k = {1400.0, 0.0, 960.0, 0.0, 1400.0, 540.0, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  info.p = {1350.0, 0.0, 950.0, tx, 0.0, 1350.0, 545.0, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

CameraInfo left() { return eye(0.0); }
CameraInfo right() { return eye(-1350.0 * 0.06); }   // 6 cm

bool mentions(const std::vector<std::string>& warnings, const std::string& text) {
  for (const auto& w : warnings)
    if (w.find(text) != std::string::npos) return true;
  return false;
}

}  // namespace

TEST(CheckStereoCameraInfo, GoodPairPassesWithoutWarnings) {
  const auto c = checkStereoCameraInfo(left(), right());
  EXPECT_TRUE(c.ok()) << c.error;
  EXPECT_TRUE(c.warnings.empty());
}

// The CNS module EEPROM whose right R has det 1.00104: the viewer gets good
// depth from it, so ROS warns and runs.
TEST(CheckStereoCameraInfo, RotationSlightlyOffWarns) {
  CameraInfo r = right();
  const double s = std::cbrt(1.00104);
  for (int i : {0, 4, 8}) r.r[i] = s;
  const auto c = checkStereoCameraInfo(left(), r);
  EXPECT_TRUE(c.ok()) << c.error;
  EXPECT_TRUE(mentions(c.warnings, "right/camera_info: R is not a rotation"));
}

TEST(CheckStereoCameraInfo, SuspiciousValuesWarn) {
  CameraInfo l = left();
  CameraInfo r = right();
  l.k[2] = 2500.0;                 // principal point outside the image
  r.p[0] = 1360.0;                 // rectified focal lengths differ
  r.p[3] = -1360.0 * 2.0;          // 2 m baseline
  const auto c = checkStereoCameraInfo(l, r);
  EXPECT_TRUE(c.ok()) << c.error;
  EXPECT_TRUE(mentions(c.warnings, "left/camera_info: K principal point"));
  EXPECT_TRUE(mentions(c.warnings, "P focal lengths differ"));
  EXPECT_TRUE(mentions(c.warnings, "baseline"));
}

TEST(CheckStereoCameraInfo, NoCalibrationIsAnError) {
  // An all-zero read.
  CameraInfo zero;
  EXPECT_FALSE(checkStereoCameraInfo(zero, zero).ok());
  CameraInfo l = left();
  l.width = 0;
  EXPECT_FALSE(checkStereoCameraInfo(l, right()).ok());
  // An all-0xFF read is NaN.
  CameraInfo r = right();
  r.k[0] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(checkStereoCameraInfo(left(), r).ok());
  r = right();
  r.p[3] = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(checkStereoCameraInfo(left(), r).ok());
  // Focal length zero, no baseline.
  l = left();
  l.k[0] = 0.0;
  EXPECT_FALSE(checkStereoCameraInfo(l, right()).ok());
  EXPECT_FALSE(checkStereoCameraInfo(left(), left()).ok());
}

TEST(CheckStereoCameraInfo, UnusableForRectifierIsAnError) {
  CameraInfo r = right();
  r.width = 1280;
  EXPECT_FALSE(checkStereoCameraInfo(left(), r).ok());
  r = right();
  r.d = {0.1, 0.2};
  EXPECT_FALSE(checkStereoCameraInfo(left(), r).ok());
}
