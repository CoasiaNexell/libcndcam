// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include "cndcam/idepth_camera.hpp"
#include "cndcam/istereo_raw_source.hpp"
#include <memory>
#include <string_view>

namespace cndcam {

// Translate product metadata to stable public keys used by CLI/tools/docs.
CNDCAM_API std::string_view toString(DeviceFamily family);
CNDCAM_API std::string_view toString(DeviceModel model);

// Create a depth camera by public product name or legacy backend name.
// Preferred public names:
//   "cnd100", "cnd110"
// Legacy/internal names kept for bring-up compatibility:
//   "cnd_usb"
// Return nullptr for unsupported or uncompiled names.
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(std::string_view backend);

// Create a depth camera by product model or family.
// CND* models map to the USB depth-camera backend path.
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(DeviceModel model);
CNDCAM_API std::shared_ptr<IDepthCamera> createDepthCamera(DeviceFamily family);

// Create a stereo raw source by public product name or legacy/internal backend name.
// This is for synchronized left/right capture before rectification or software depth computation.
// Preferred public names:
//   "cns100", "cns101"
// Legacy/internal names include:
//   "cns_gmsl": hardware-adapter slot for the GMSL stereo camera
//   "image_pair": file-backed stereo source for tests and offline replay
//   "synthetic": generated stereo source for demos and smoke tests
// Return nullptr for unsupported or uncompiled names.
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(std::string_view backend);

// Create a stereo raw source by product model or family.
// CNS* models map to the GMSL stereo backend path.
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceModel model);
CNDCAM_API std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceFamily family);

// A family's IStereoRawSource::defaultOpenParams(), for when there is no
// source to ask yet -- a tool settling its settings before it picks one. With
// a source in hand, ask it. A family with none, or a build without its
// backend, gives StereoOpenParams{}.
CNDCAM_API StereoOpenParams defaultStereoOpenParams(DeviceFamily family);

} // namespace cndcam
