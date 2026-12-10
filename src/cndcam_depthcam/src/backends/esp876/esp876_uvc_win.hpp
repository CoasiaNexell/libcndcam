// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The eSP876 UVC device as Windows sees it, for the Extension Unit and the
// capture pins.
//
// Linux reaches the module through uvcvideo: one /dev/video node per pin, and
// UVCIOC_CTRL_QUERY on the colour node for the Extension Unit. Windows' UVC
// class driver (usbvideo.sys) exposes the same device as one Media Foundation
// capture source with both pins as its streams 0 and 1, and the Extension Unit
// as a KS topology node answering IKsControl property requests whose property
// set is the unit's guidExtensionCode. So the two operating systems differ in
// exactly these two places, and everything above them -- the register
// protocol, the flash engine, the mode list, pairing frames -- is shared.
//
// Measured on a CND100 (2375:d100) with Windows 11: two streams, the colour
// pin on 0 and depth on 1; the Extension Unit on topology node 3, answering a
// zero-size GET with ERROR_MORE_DATA and the control's length, the same
// lengths uvcvideo reports.
//
// A "node path" here stands where Linux has /dev/videoN, so the code above can
// keep passing one string around: the device interface's symbolic link names
// the colour pin, and the link with "|1" appended names the depth pin.
//
// The Extension Unit, flash reader and standard controls share a device.
// Capture uses a separate source, shared by both pins and shut down when they
// close, so a mode restart does not reuse a source left by an old reader.
#if defined(_WIN32)

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

// UVC request codes (UVC 1.5, table A-8), under the names <linux/usb/video.h>
// gives them, so the code that issues them is the same on both systems.
#ifndef UVC_SET_CUR
#define UVC_SET_CUR  0x01
#define UVC_GET_CUR  0x81
#define UVC_GET_MIN  0x82
#define UVC_GET_MAX  0x83
#define UVC_GET_RES  0x84
#define UVC_GET_LEN  0x85
#define UVC_GET_INFO 0x86
#define UVC_GET_DEF  0x87
#endif

struct IMFMediaSource;

namespace cndcam {
namespace esp876 {
struct XuInfo;
namespace win {

class UvcDevice;

// The device behind a node path, opened once per process and shared. Null when
// it cannot be opened; `err` is then an errno value saying why.
std::shared_ptr<UvcDevice> acquireDevice(const std::string& node_path, int& err);

// A fresh source for a capture session. The caller owns the reference and its
// shutdown; a source reader with the default shutdown policy can own that job.
IMFMediaSource* createMediaSource(const std::string& node_path, int& err);

// One Extension Unit request, as UVCIOC_CTRL_QUERY would issue it. `len` must
// be the control's length, as on Linux. `err` is an errno value on failure.
bool xuQuery(UvcDevice& dev, std::uint8_t selector, std::uint8_t request, std::uint8_t* data,
             int len, int& err);

// The device's media source, borrowed: valid while `dev` is held.
IMFMediaSource* mediaSource(UvcDevice& dev);

// The symbolic link and stream index a node path names.
std::string linkOf(const std::string& node_path);
int streamOf(const std::string& node_path);

// The capture nodes of the first known eSP876 device whose USB serial contains
// `serial_filter` (any device when it is empty): [0] the colour pin, [1] the
// depth pin. Same contract as esp876::findVideoNodes.
bool findVideoNodes(const std::string& serial_filter, std::vector<std::string>& out);

// "idVendor", "idProduct" (lower-case hex, as sysfs gives them) and "serial".
// Empty for anything else, and for a device without a serial string.
std::string readUsbAttr(const std::string& node_path, const char* attr);

// Diagnostic USB descriptor read through the owning hub, independent of XU
// requests or media-source activation. False leaves descriptor_read false.
bool readExtensionUnitDescriptor(const std::string& node_path, XuInfo& out);

}  // namespace win
}  // namespace esp876
}  // namespace cndcam

#endif  // _WIN32
