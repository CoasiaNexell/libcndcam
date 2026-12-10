// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include <cstdint>
#include <string>
#include <vector>

namespace cndcam {

// One USB device currently attached to the system.
// manufacturer/product/serial are empty when the device exposes no such
// string descriptor (index 0), which is common with stock bridge-chip
// firmware that hasn't been customized yet.
struct UsbDeviceInfo {
    uint16_t    vid = 0;
    uint16_t    pid = 0;
    std::string bus_port;  // Linux: sysfs directory name, e.g. "2-3". Windows: device instance id.
    std::string manufacturer;
    std::string product;
    std::string serial;
    // The rate the link NEGOTIATED, in Mb/s, as text because the kernel writes
    // "1.5" for a low-speed device: Linux sysfs "speed", and the same spelling
    // on Windows, from the parent hub. Empty when it could not be read.
    //
    // This is the number worth showing, not the device's declared USB version:
    // a SuperSpeed camera in a 2.0 port enumerates perfectly well and then
    // offers a different, much smaller set of modes, which looks like a broken
    // camera until you know to check the port.
    std::string link_speed;
};

// "USB 3.2 Gen1 (5000 Mb/s)" and the like, from UsbDeviceInfo::link_speed.
// Returns an empty string when the speed is unknown, so a caller can leave the
// whole mention out rather than print a blank.
CNDCAM_API std::string describeUsbLinkSpeed(const std::string& link_speed);

// Enumerates USB devices currently attached to the system.
// Linux: reads /sys/bus/usb/devices directly (no subprocess, no root
// required). Windows: SetupAPI over GUID_DEVINTERFACE_USB_DEVICE, taking
// VID/PID from the documented "USB\VID_xxxx&PID_xxxx" hardware id.
// Other platforms: returns an empty list.
CNDCAM_API std::vector<UsbDeviceInfo> probeUsbDevices();

// A USB depth-camera candidate this build knows how to recognize by VID:PID.
struct UsbDeviceCandidate {
    uint16_t    vid = 0;
    uint16_t    pid = 0;
    std::string label;
    std::string backend;  // name accepted by createDepthCamera(std::string_view), e.g. "cnd100", "cnd_usb"
};

// Placeholder registry: the CND product's own VID/PID are not assigned yet,
// so this is seeded with reference/dev-kit hardware used to exercise device
// selection before real product hardware exists.
CNDCAM_API const std::vector<UsbDeviceCandidate>& knownUsbDeviceCandidates();

// Looks up a candidate by vid:pid, or nullptr if unrecognized. The returned
// pointer refers to storage owned by knownUsbDeviceCandidates() and is valid
// for the lifetime of the program.
CNDCAM_API const UsbDeviceCandidate* findKnownUsbDeviceCandidate(uint16_t vid, uint16_t pid);

// Looks up a probed device's vid:pid against knownUsbDeviceCandidates() and
// returns its label, or an empty string if unrecognized.
CNDCAM_API std::string describeKnownUsbDevice(uint16_t vid, uint16_t pid);

} // namespace cndcam
