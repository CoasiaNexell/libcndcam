// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/usb_device_probe.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>

#if defined(__linux__)
#include <dirent.h>
#elif defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <initguid.h>  // must precede usbiodef.h so the GUID is defined here
#include <usbiodef.h>
#include <setupapi.h>
#include <cfgmgr32.h>
#include <winioctl.h>
#include <usbioctl.h>
#endif

namespace cndcam {

namespace {

#if defined(__linux__)
std::string readSysfsTrimmed(const std::string& path) {
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return {};
    char buf[256];
    std::string result;
    if (std::fgets(buf, sizeof(buf), f)) {
        result = buf;
        while (!result.empty() && (result.back() == '\n' || result.back() == '\r'))
            result.pop_back();
    }
    std::fclose(f);
    return result;
}

// USB device directories look like "1-2" or "1-2.3"; interface directories
// append ":<config>.<interface>" (e.g. "1-2:1.0") and must be skipped, as
// must the root-hub pseudo devices ("usb1", "usb2", ...).
bool isUsbDeviceDir(const std::string& name) {
    return name.find(':') == std::string::npos && name.find('-') != std::string::npos;
}

#elif defined(_WIN32)
// Reads one SPDRP_* string property, or "" when the device does not report it.
std::string deviceProperty(HDEVINFO set, SP_DEVINFO_DATA& data, DWORD property) {
    char buffer[512] = {};
    if (!SetupDiGetDeviceRegistryPropertyA(set, &data, property, nullptr,
                                           reinterpret_cast<PBYTE>(buffer),
                                           sizeof(buffer) - 1, nullptr)) {
        return {};
    }
    return std::string(buffer);
}

// The negotiated rate, in the sysfs "speed" spelling, or "" when it cannot be
// read. Windows keeps it with the hub rather than the device: the parent hub
// answers for the port the device sits on (its SPDRP_ADDRESS), and the _V2
// query is what tells a 10 Gb/s SuperSpeed link from a 5 Gb/s one.
std::string linkSpeed(HDEVINFO set, SP_DEVINFO_DATA& data) {
    DWORD port = 0;
    if (!SetupDiGetDeviceRegistryPropertyA(set, &data, SPDRP_ADDRESS, nullptr,
                                           reinterpret_cast<PBYTE>(&port), sizeof(port), nullptr)) {
        return {};
    }
    DEVINST hub = 0;
    char hub_id[MAX_DEVICE_ID_LEN] = {};
    if (CM_Get_Parent(&hub, data.DevInst, 0) != CR_SUCCESS ||
        CM_Get_Device_IDA(hub, hub_id, sizeof(hub_id), 0) != CR_SUCCESS) {
        return {};
    }
    GUID hub_interface = GUID_DEVINTERFACE_USB_HUB;
    ULONG size = 0;
    if (CM_Get_Device_Interface_List_SizeA(&size, &hub_interface, hub_id,
                                           CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS ||
        size < 2) {
        return {};
    }
    std::string paths(size, '\0');   // NUL-separated; the first is the hub's
    if (CM_Get_Device_Interface_ListA(&hub_interface, hub_id, &paths[0], size,
                                      CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS) {
        return {};
    }
    HANDLE h = CreateFileA(paths.c_str(), GENERIC_WRITE, FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0,
                           nullptr);
    if (h == INVALID_HANDLE_VALUE) return {};

    std::string speed;
    DWORD returned = 0;
    // The structure ends in a zero-length pipe list, so it lives in a buffer
    // with room for the pipes the hub appends.
    alignas(USB_NODE_CONNECTION_INFORMATION_EX)
        BYTE buffer[sizeof(USB_NODE_CONNECTION_INFORMATION_EX) + 32 * sizeof(USB_PIPE_INFO)] = {};
    auto* info = reinterpret_cast<USB_NODE_CONNECTION_INFORMATION_EX*>(buffer);
    info->ConnectionIndex = port;
    if (DeviceIoControl(h, IOCTL_USB_GET_NODE_CONNECTION_INFORMATION_EX, buffer, sizeof(buffer), buffer,
                        sizeof(buffer), &returned, nullptr)) {
        switch (info->Speed) {
        case UsbLowSpeed:   speed = "1.5"; break;
        case UsbFullSpeed:  speed = "12"; break;
        case UsbHighSpeed:  speed = "480"; break;
        case UsbSuperSpeed: speed = "5000"; break;
        default: break;
        }
    }
    USB_NODE_CONNECTION_INFORMATION_EX_V2 v2{};
    v2.ConnectionIndex = port;
    v2.Length = sizeof(v2);
    v2.SupportedUsbProtocols.Usb300 = 1;
    if (DeviceIoControl(h, IOCTL_USB_GET_NODE_CONNECTION_INFORMATION_EX_V2, &v2, sizeof(v2), &v2,
                        sizeof(v2), &returned, nullptr)) {
        if (v2.Flags.DeviceIsOperatingAtSuperSpeedPlusOrHigher) speed = "10000";
        else if (v2.Flags.DeviceIsOperatingAtSuperSpeedOrHigher) speed = "5000";
    }
    CloseHandle(h);
    return speed;
}

// Hardware IDs use Microsoft's documented "USB\VID_046D&PID_0825&REV_0012"
// form, so this is a fixed-format field rather than free text.
bool parseVidPid(const std::string& hardware_id, uint16_t& vid, uint16_t& pid) {
    const size_t v = hardware_id.find("VID_");
    const size_t p = hardware_id.find("PID_");
    if (v == std::string::npos || p == std::string::npos) return false;
    if (hardware_id.size() < v + 8 || hardware_id.size() < p + 8) return false;
    vid = static_cast<uint16_t>(std::strtoul(hardware_id.substr(v + 4, 4).c_str(), nullptr, 16));
    pid = static_cast<uint16_t>(std::strtoul(hardware_id.substr(p + 4, 4).c_str(), nullptr, 16));
    return true;
}

// Instance IDs end in the device's serial number when it reports one; when it
// does not, Windows substitutes a generated path-based id containing '&'.
std::string serialFromInstanceId(const std::string& instance_id) {
    const size_t last = instance_id.find_last_of('\\');
    if (last == std::string::npos) return {};
    const std::string tail = instance_id.substr(last + 1);
    if (tail.empty() || tail.find('&') != std::string::npos) return {};
    return tail;
}
#endif

} // namespace

std::vector<UsbDeviceInfo> probeUsbDevices() {
    std::vector<UsbDeviceInfo> result;

#if defined(__linux__)
    const char* kRoot = "/sys/bus/usb/devices";
    DIR* dir = opendir(kRoot);
    if (!dir) return result;

    while (dirent* entry = readdir(dir)) {
        const std::string name = entry->d_name;
        if (!isUsbDeviceDir(name)) continue;

        const std::string base = std::string(kRoot) + "/" + name + "/";
        const std::string vid_str = readSysfsTrimmed(base + "idVendor");
        const std::string pid_str = readSysfsTrimmed(base + "idProduct");
        if (vid_str.empty() || pid_str.empty()) continue;

        UsbDeviceInfo info;
        info.vid = static_cast<uint16_t>(std::strtoul(vid_str.c_str(), nullptr, 16));
        info.pid = static_cast<uint16_t>(std::strtoul(pid_str.c_str(), nullptr, 16));
        info.bus_port = name;
        info.manufacturer = readSysfsTrimmed(base + "manufacturer");
        info.product = readSysfsTrimmed(base + "product");
        info.serial = readSysfsTrimmed(base + "serial");
        info.link_speed = readSysfsTrimmed(base + "speed");
        result.push_back(std::move(info));
    }
    closedir(dir);

#elif defined(_WIN32)
    HDEVINFO set = SetupDiGetClassDevsA(&GUID_DEVINTERFACE_USB_DEVICE, nullptr, nullptr,
                                        DIGCF_PRESENT | DIGCF_DEVICEINTERFACE);
    if (set == INVALID_HANDLE_VALUE) return result;

    SP_DEVINFO_DATA data{};
    data.cbSize = sizeof(SP_DEVINFO_DATA);
    for (DWORD i = 0; SetupDiEnumDeviceInfo(set, i, &data); ++i) {
        const std::string hardware_id = deviceProperty(set, data, SPDRP_HARDWAREID);
        UsbDeviceInfo info;
        if (!parseVidPid(hardware_id, info.vid, info.pid)) continue;

        char instance_id[512] = {};
        if (SetupDiGetDeviceInstanceIdA(set, &data, instance_id, sizeof(instance_id) - 1, nullptr)) {
            info.bus_port = instance_id;
            info.serial = serialFromInstanceId(instance_id);
        }
        info.product = deviceProperty(set, data, SPDRP_DEVICEDESC);
        info.manufacturer = deviceProperty(set, data, SPDRP_MFG);
        info.link_speed = linkSpeed(set, data);
        result.push_back(std::move(info));
    }
    SetupDiDestroyDeviceInfoList(set);
#endif

    return result;
}

std::string describeUsbLinkSpeed(const std::string& link_speed) {
    // The names the USB-IF uses for each signalling rate. Gen1 and Gen2 are
    // named rather than numbered because a port labelled "3.0" and one labelled
    // "3.2 Gen1" are the same 5 Gb/s link, and the rate is the part that
    // decides what a camera will offer.
    if (link_speed == "10000") return "USB 3.2 Gen2 (10 Gb/s)";
    if (link_speed == "5000")  return "USB 3.2 Gen1 (5 Gb/s)";
    if (link_speed == "480")   return "USB 2.0 High-Speed (480 Mb/s)";
    if (link_speed == "12")    return "USB Full-Speed (12 Mb/s)";
    if (link_speed == "1.5")   return "USB Low-Speed (1.5 Mb/s)";
    if (link_speed.empty())    return {};
    return link_speed + " Mb/s";
}

const std::vector<UsbDeviceCandidate>& knownUsbDeviceCandidates() {
    static const std::vector<UsbDeviceCandidate> kCandidates = {
        // CND cameras enumerate under CoAsia Nexell's vendor id and open
        // through cnd_usb, which needs no vendor SDK.
        {0x2375, 0xd100, "CND100", "cnd_usb"},
        {0x2375, 0xd110, "CND110", "cnd_usb"},
    };
    return kCandidates;
}

const UsbDeviceCandidate* findKnownUsbDeviceCandidate(uint16_t vid, uint16_t pid) {
    for (const auto& candidate : knownUsbDeviceCandidates()) {
        if (candidate.vid == vid && candidate.pid == pid) return &candidate;
    }
    return nullptr;
}

std::string describeKnownUsbDevice(uint16_t vid, uint16_t pid) {
    if (const UsbDeviceCandidate* candidate = findKnownUsbDeviceCandidate(vid, pid))
        return candidate->label;
    return {};
}

} // namespace cndcam
