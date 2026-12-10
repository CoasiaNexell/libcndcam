// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <sensor_msgs/msg/camera_info.hpp>

#include <string>
#include <vector>

#include "cndcam/stereo_calibration.hpp"

namespace cndcam_ros {

// CameraInfo for an image that is already rectified and undistorted (USB
// chip output, depth computed on a rectified pair): K = P from `intrinsics`,
// R = I, D empty. header is left for the caller.
sensor_msgs::msg::CameraInfo rectifiedCameraInfo(int width, int height, const cndcam::Intrinsics& intrinsics);

// CameraInfo for one eye of a calibrated stereo pair, in the form
// stereo_image_proc expects: K and D of the unrectified image (width/height
// = the raw window), R the eye's rectifying rotation (R1/R2) and P its
// projection after rectification (P1/P2; for the right eye P[3] = -fx'*B).
// The same message describes image_raw and image_rect of that eye. header is
// left for the caller.
sensor_msgs::msg::CameraInfo stereoEyeCameraInfo(const cndcam::CameraIntrinsics& raw,
                                                 cndcam::DistortionModel model, const double R[9],
                                                 const double P[12]);

// Calibration checks. The nodes run only on a calibration read from the
// module (GMSL EEPROM, USB device flash); these decide whether what was read,
// or what arrived as camera_info, is one. Each returns "" when it is, and
// otherwise the reason, for an ERROR message.

// A stereo baseline in metres: finite and within 1 mm .. 1 m.
std::string checkBaseline(double baseline_m);

// What a camera_info check found. `error`: there is no calibration to run on
// -- nothing read (no size, a zero focal length: an all-zero read), a
// non-finite value (an all-0xFF read), or one Rectifier cannot take (another
// distortion model or coefficient count, eyes of different sizes, no
// baseline). The nodes refuse it. `warnings`: values that look wrong but
// still make a calibration (R not quite a rotation, a principal point
// outside the image, eyes with different rectified focal lengths, a baseline
// outside 1 mm .. 1 m). The nodes log each once and run on it: an EEPROM
// calibration the viewer computes good depth with must not stop ROS.
struct CameraInfoCheck {
  std::string error;
  std::vector<std::string> warnings;
  bool ok() const { return error.empty(); }
};

// One eye in the stereoEyeCameraInfo() form. Returns the error, "" when
// there is none; appends warnings to `warnings`.
std::string checkEyeCameraInfo(const sensor_msgs::msg::CameraInfo& info, std::vector<std::string>& warnings);

// A left/right pair: each eye as above, the same size and model, and a
// positive baseline in the right P's Tx (-fx' * B). Warns for different
// rectified focal lengths, a left P Tx other than 0 and a baseline outside
// checkBaseline()'s range. Messages name the eye.
CameraInfoCheck checkStereoCameraInfo(const sensor_msgs::msg::CameraInfo& left,
                                      const sensor_msgs::msg::CameraInfo& right);

// B from the right eye's P (Tx = -fx' * B); only meaningful once
// checkStereoCameraInfo() passed.
double baselineFromCameraInfo(const sensor_msgs::msg::CameraInfo& right);

// The rectified camera model a USB module reports (Intrinsics of its
// rectified output): read from the device flash (CalibrationSource
// DeviceFlash), finite, positive focal length, principal point inside a
// width x height image.
std::string checkDeviceFlashIntrinsics(const cndcam::Intrinsics& intrinsics, int width, int height);

}  // namespace cndcam_ros
