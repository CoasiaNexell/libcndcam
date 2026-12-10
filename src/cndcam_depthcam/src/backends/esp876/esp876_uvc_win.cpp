// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "esp876_uvc_win.hpp"
#include "cndcam/detail/portable_crt.hpp"

#if defined(_WIN32)

#include "esp876_descriptor_win.hpp"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <cfgmgr32.h>
// Defines DEVPKEY_Device_InstanceId here rather than expecting a library to.
#include <initguid.h>
#include <devpkey.h>
#include <usbiodef.h>
#include <usbioctl.h>
#include <ks.h>
#include <ksmedia.h>
#include <ksproxy.h>
#include <mfapi.h>
#include <mferror.h>
#include <mfidl.h>
#include <vidcap.h>

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cwctype>
#include <map>
#include <mutex>

namespace cndcam {
namespace esp876 {
namespace win {

namespace {

// The Extension Unit's guidExtensionCode, from its VC_EXTENSION_UNIT
// descriptor -- what any host reads off the device. On Windows it is also the
// KS property set the unit's controls are requested under.
const GUID kExtensionUnitGuid = {
    0xc2b1ccad, 0xabf6, 0x48b8, {0x8e, 0x37, 0x32, 0xd4, 0xf3, 0xa3, 0xfe, 0xec}};

// What the node path appends for the depth pin; see the header.
constexpr char kStreamSeparator = '|';

template <class T> void release(T*& p) {
    if (p) {
        p->Release();
        p = nullptr;
    }
}

// Media Foundation and COM, for the life of the process.
//
// Library code runs on whatever thread its caller has, often one that never
// initialised COM, and the objects it makes outlive any one call. Holding the
// process's multithreaded apartment open makes every such thread an implicit
// member of it, without initialising -- or later uninitialising -- COM on a
// thread that belongs to the application. MFShutdown is never called, for the
// same reason: the source must stay valid until the last holder lets go.
bool ensureMediaFoundation() {
    static const bool ok = [] {
        CO_MTA_USAGE_COOKIE cookie{};
        if (FAILED(CoIncrementMTAUsage(&cookie))) return false;
        return SUCCEEDED(MFStartup(MF_VERSION));
    }();
    return ok;
}

std::wstring widen(const std::string& s) {
    if (s.empty()) return {};
    const int n = MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), nullptr, 0);
    std::wstring w(static_cast<std::size_t>(n), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, s.data(), static_cast<int>(s.size()), &w[0], n);
    return w;
}

std::string narrow(const wchar_t* w) {
    if (!w || !*w) return {};
    const int n = WideCharToMultiByte(CP_UTF8, 0, w, -1, nullptr, 0, nullptr, nullptr);
    if (n <= 1) return {};
    std::string s(static_cast<std::size_t>(n), '\0');
    if (!WideCharToMultiByte(CP_UTF8, 0, w, -1, &s[0], n, nullptr, nullptr)) return {};
    s.resize(static_cast<std::size_t>(n - 1));
    return s;
}

std::string lower(std::string s) {
    std::transform(s.begin(), s.end(), s.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return s;
}

// What a failed property request means, in the errno terms the code above
// already reports in. A STALL -- how the module refuses a request, a busy flash
// mutex among them -- comes back from usbvideo.sys as a general failure, which
// is EPIPE on Linux.
int errnoOf(HRESULT hr) {
    // Compared one by one rather than switched on: HRESULT_FROM_WIN32 is an
    // inline function in some SDK configurations, not a constant.
    auto is = [hr](DWORD win32) { return hr == HRESULT_FROM_WIN32(win32); };
    if (is(ERROR_MORE_DATA) || is(ERROR_INSUFFICIENT_BUFFER)) return ENOBUFS;
    if (is(ERROR_SET_NOT_FOUND) || is(ERROR_NOT_FOUND) || is(ERROR_NOT_SUPPORTED) ||
        hr == E_NOTIMPL || hr == E_NOINTERFACE)
        return ENOTTY;
    if (is(ERROR_GEN_FAILURE)) return EPIPE;
    if (is(ERROR_BUSY) || is(ERROR_SHARING_VIOLATION) || hr == E_ACCESSDENIED) return EBUSY;
    if (is(ERROR_DEVICE_NOT_CONNECTED) || is(ERROR_FILE_NOT_FOUND) ||
        hr == MF_E_VIDEO_RECORDING_DEVICE_INVALIDATED)
        return ENODEV;
    return EIO;
}

bool debugEnabled() {
    static const bool on = [] {
        const std::string e = cndcam::detail::environmentVariable("CNDCAM_ESP876_WIN_DEBUG");
        return !e.empty() && e.front() != '0';
    }();
    return on;
}

// "...#vid_2375&pid_d100&mi_00#..." -> the four hex digits after `key`.
std::string idFromLink(const std::string& link, const char* key) {
    const std::string l = lower(link);
    const std::size_t at = l.find(key);
    if (at == std::string::npos) return {};
    const std::string hex = l.substr(at + std::char_traits<char>::length(key), 4);
    return hex.size() == 4 ? hex : std::string();
}

// The USB serial of the device a capture interface belongs to.
//
// The interface's own instance id is the camera function's (MI_00) and carries
// a Windows-made instance string; the serial is on the parent USB device,
// whose instance id is "USB\VID_xxxx&PID_xxxx\<serial>". A device without a
// serial string gets a Windows-made one there too, recognisable by its '&',
// and is reported as having none -- what sysfs says for such a device.
std::string serialOfLink(const std::string& link) {
    const std::wstring wlink = widen(link);
    DEVPROPTYPE type = 0;
    wchar_t inst[MAX_DEVICE_ID_LEN] = {};
    ULONG size = sizeof(inst);
    if (CM_Get_Device_Interface_PropertyW(wlink.c_str(), &DEVPKEY_Device_InstanceId, &type,
                                          reinterpret_cast<PBYTE>(inst), &size, 0) != CR_SUCCESS)
        return {};
    DEVINST dev = 0, parent = 0;
    if (CM_Locate_DevNodeW(&dev, inst, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS) return {};
    if (CM_Get_Parent(&parent, dev, 0) != CR_SUCCESS) return {};
    wchar_t pid[MAX_DEVICE_ID_LEN] = {};
    if (CM_Get_Device_IDW(parent, pid, MAX_DEVICE_ID_LEN, 0) != CR_SUCCESS) return {};
    const std::string id = narrow(pid);
    const std::size_t slash = id.find_last_of('\\');
    if (slash == std::string::npos) return {};
    const std::string serial = id.substr(slash + 1);
    return serial.find('&') == std::string::npos ? serial : std::string();
}

struct HubPort {
    HANDLE handle = INVALID_HANDLE_VALUE;
    ULONG port = 0;
    ~HubPort() { if (handle != INVALID_HANDLE_VALUE) CloseHandle(handle); }
    HubPort() = default;
    HubPort(const HubPort&) = delete;
    HubPort& operator=(const HubPort&) = delete;
};

bool owningHubPort(const std::string& link, HubPort& out) {
    wchar_t instance[MAX_DEVICE_ID_LEN] = {};
    DEVPROPTYPE type = 0;
    ULONG size = sizeof(instance);
    if (CM_Get_Device_Interface_PropertyW(widen(link).c_str(), &DEVPKEY_Device_InstanceId,
            &type, reinterpret_cast<PBYTE>(instance), &size, 0) != CR_SUCCESS) return false;
    DEVINST device = 0;
    if (CM_Locate_DevNodeW(&device, instance, CM_LOCATE_DEVNODE_NORMAL) != CR_SUCCESS) return false;
    // A capture function can be below a composite USB device. Walk only its
    // own parents until the direct parent exposes a USB hub interface.
    for (int depth = 0; depth < 16; ++depth) {
        DEVINST parent = 0;
        wchar_t parent_id[MAX_DEVICE_ID_LEN] = {};
        if (CM_Get_Parent(&parent, device, 0) != CR_SUCCESS ||
            CM_Get_Device_IDW(parent, parent_id, MAX_DEVICE_ID_LEN, 0) != CR_SUCCESS) return false;
        GUID hub = GUID_DEVINTERFACE_USB_HUB;
        ULONG count = 0;
        if (CM_Get_Device_Interface_List_SizeW(&count, &hub, parent_id,
                CM_GET_DEVICE_INTERFACE_LIST_PRESENT) == CR_SUCCESS && count > 1) {
            std::wstring paths(count, L'\0');
            if (CM_Get_Device_Interface_ListW(&hub, parent_id, &paths[0], count,
                    CM_GET_DEVICE_INTERFACE_LIST_PRESENT) != CR_SUCCESS) return false;
            if (!paths.front()) { device = parent; continue; }
            ULONG property_type = 0;
            size = sizeof(out.port);
            if (CM_Get_DevNode_Registry_PropertyW(device, CM_DRP_ADDRESS, &property_type,
                    &out.port, &size, 0) != CR_SUCCESS || property_type != REG_DWORD ||
                size != sizeof(out.port) || !out.port) return false;
            out.handle = CreateFileW(paths.c_str(), GENERIC_WRITE,
                FILE_SHARE_READ | FILE_SHARE_WRITE, nullptr, OPEN_EXISTING, 0, nullptr);
            return out.handle != INVALID_HANDLE_VALUE;
        }
        device = parent;
    }
    return false;
}

bool configurationDescriptor(const HubPort& hub, UCHAR index, USHORT length,
                             std::vector<std::uint8_t>& out) {
    const DWORD bytes = static_cast<DWORD>(sizeof(USB_DESCRIPTOR_REQUEST) + length);
    // DWORD storage provides the alignment USB_DESCRIPTOR_REQUEST requires.
    std::vector<DWORD> buffer((bytes + sizeof(DWORD) - 1) / sizeof(DWORD), 0);
    auto* request = reinterpret_cast<USB_DESCRIPTOR_REQUEST*>(buffer.data());
    request->ConnectionIndex = hub.port;
    request->SetupPacket.wValue = static_cast<USHORT>((USB_CONFIGURATION_DESCRIPTOR_TYPE << 8) | index);
    request->SetupPacket.wLength = length;
    DWORD returned = 0;
    if (!DeviceIoControl(hub.handle, IOCTL_USB_GET_DESCRIPTOR_FROM_NODE_CONNECTION,
            request, bytes, request, bytes, &returned, nullptr) || returned < bytes) return false;
    out.assign(request->Data, request->Data + length);
    return true;
}

}  // namespace

class UvcDevice {
public:
    ~UvcDevice() {
        release(ks_);
        if (source_) source_->Shutdown();
        release(source_);
    }

    bool open(const std::string& link, int& err) {
        source_ = createMediaSource(link, err);
        if (!source_) return false;

        // The Extension Unit is the topology's device-specific node. The
        // module has one; should a part ever have more, the caller's GET_LEN
        // check at open is what would tell them apart.
        HRESULT hr = source_->QueryInterface(IID_PPV_ARGS(&ks_));
        IKsTopologyInfo* topo = nullptr;
        if (SUCCEEDED(hr)) hr = source_->QueryInterface(IID_PPV_ARGS(&topo));
        if (SUCCEEDED(hr)) {
            DWORD nodes = 0;
            topo->get_NumNodes(&nodes);
            for (DWORD n = 0; n < nodes; ++n) {
                GUID type{};
                if (SUCCEEDED(topo->get_NodeType(n, &type)) && type == KSNODETYPE_DEV_SPECIFIC) {
                    xu_node_ = static_cast<ULONG>(n);
                    break;
                }
            }
        }
        release(topo);
        if (FAILED(hr) || xu_node_ == kNoNode) {
            // A source with no Extension Unit still streams; the XU half simply
            // reports itself unavailable.
            if (debugEnabled())
                CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "%s: no Extension Unit node (0x%08lx)\n",
                             link.c_str(), static_cast<unsigned long>(hr));
            release(ks_);
        }
        link_ = link;
        return true;
    }

    bool query(std::uint8_t selector, std::uint8_t request, std::uint8_t* data, int len,
               int& err) {
        if (!ks_ || xu_node_ == kNoNode) {
            err = ENOTTY;
            return false;
        }
        KSP_NODE p{};
        p.Property.Set = kExtensionUnitGuid;
        p.Property.Id = selector;
        p.NodeId = xu_node_;
        ULONG returned = 0;
        HRESULT hr = E_INVALIDARG;
        std::lock_guard<std::mutex> lock(mutex_);
        switch (request) {
            case UVC_GET_CUR:
                p.Property.Flags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_TOPOLOGY;
                hr = ks_->KsProperty(&p.Property, sizeof(p), data, static_cast<ULONG>(len),
                                     &returned);
                break;
            case UVC_SET_CUR:
                p.Property.Flags = KSPROPERTY_TYPE_SET | KSPROPERTY_TYPE_TOPOLOGY;
                hr = ks_->KsProperty(&p.Property, sizeof(p), data, static_cast<ULONG>(len),
                                     &returned);
                break;
            case UVC_GET_LEN: {
                // There is no GET_LEN request. A GET with no buffer is answered
                // with ERROR_MORE_DATA and the control's length, which is the
                // driver's own GET_LEN. Measured on the CND100: the same lengths
                // uvcvideo reports.
                if (len < 2) break;
                p.Property.Flags = KSPROPERTY_TYPE_GET | KSPROPERTY_TYPE_TOPOLOGY;
                hr = ks_->KsProperty(&p.Property, sizeof(p), nullptr, 0, &returned);
                if (hr == HRESULT_FROM_WIN32(ERROR_MORE_DATA) || (SUCCEEDED(hr) && returned)) {
                    data[0] = static_cast<std::uint8_t>(returned & 0xFF);
                    data[1] = static_cast<std::uint8_t>((returned >> 8) & 0xFF);
                    hr = S_OK;
                } else if (SUCCEEDED(hr)) {
                    hr = HRESULT_FROM_WIN32(ERROR_NOT_SUPPORTED);
                }
                break;
            }
            case UVC_GET_INFO: {
                // Not exposed as such. What the bitmap means -- bit 0 GET, bit 1
                // SET -- is what a basic-support request describes.
                if (len < 1) break;
                KSPROPERTY_DESCRIPTION desc{};
                p.Property.Flags = KSPROPERTY_TYPE_BASICSUPPORT | KSPROPERTY_TYPE_TOPOLOGY;
                hr = ks_->KsProperty(&p.Property, sizeof(p), &desc, sizeof(desc), &returned);
                if (SUCCEEDED(hr)) {
                    data[0] = static_cast<std::uint8_t>(
                        ((desc.AccessFlags & KSPROPERTY_TYPE_GET) ? 0x01 : 0) |
                        ((desc.AccessFlags & KSPROPERTY_TYPE_SET) ? 0x02 : 0));
                }
                break;
            }
            default:
                // MIN/MAX/RES/DEF: nothing here asks for them.
                hr = HRESULT_FROM_WIN32(ERROR_NOT_SUPPORTED);
                break;
        }
        if (FAILED(hr)) {
            err = errnoOf(hr);
            if (debugEnabled())
                CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "XU cs=0x%02x req=0x%02x len=%d: 0x%08lx\n",
                             selector, request, len, static_cast<unsigned long>(hr));
            return false;
        }
        err = 0;
        return true;
    }

    IMFMediaSource* source() const { return source_; }

private:
    static constexpr ULONG kNoNode = ~0UL;

    std::string link_;
    IMFMediaSource* source_ = nullptr;
    IKsControl* ks_ = nullptr;
    ULONG xu_node_ = kNoNode;
    std::mutex mutex_;   // one property request at a time on this device
};

std::string linkOf(const std::string& node_path) {
    const std::size_t at = node_path.rfind(kStreamSeparator);
    return at == std::string::npos ? node_path : node_path.substr(0, at);
}

int streamOf(const std::string& node_path) {
    const std::size_t at = node_path.rfind(kStreamSeparator);
    return at == std::string::npos ? 0 : std::atoi(node_path.c_str() + at + 1);
}

IMFMediaSource* createMediaSource(const std::string& node_path, int& err) {
    if (!ensureMediaFoundation()) {
        err = ENOSYS;
        return nullptr;
    }
    IMFAttributes* attr = nullptr;
    IMFMediaSource* source = nullptr;
    HRESULT hr = MFCreateAttributes(&attr, 2);
    if (SUCCEEDED(hr))
        hr = attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE,
                           MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
    if (SUCCEEDED(hr))
        hr = attr->SetString(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK,
                             widen(linkOf(node_path)).c_str());
    if (SUCCEEDED(hr)) hr = MFCreateDeviceSource(attr, &source);
    release(attr);
    err = FAILED(hr) ? errnoOf(hr) : 0;
    if (FAILED(hr) && debugEnabled())
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "esp876/win", "MFCreateDeviceSource: 0x%08lx\n",
                     static_cast<unsigned long>(hr));
    return source;
}

std::shared_ptr<UvcDevice> acquireDevice(const std::string& node_path, int& err) {
    if (!ensureMediaFoundation()) {
        err = ENOSYS;
        return nullptr;
    }
    const std::string link = lower(linkOf(node_path));
    static std::mutex registry_mutex;
    static std::map<std::string, std::weak_ptr<UvcDevice>> registry;
    std::lock_guard<std::mutex> lock(registry_mutex);
    if (auto held = registry[link].lock()) return held;
    auto dev = std::make_shared<UvcDevice>();
    if (!dev->open(linkOf(node_path), err)) return nullptr;
    registry[link] = dev;
    return dev;
}

bool xuQuery(UvcDevice& dev, std::uint8_t selector, std::uint8_t request, std::uint8_t* data,
             int len, int& err) {
    return dev.query(selector, request, data, len, err);
}

IMFMediaSource* mediaSource(UvcDevice& dev) { return dev.source(); }

std::string readUsbAttr(const std::string& node_path, const char* attr) {
    const std::string link = linkOf(node_path);
    const std::string a(attr ? attr : "");
    if (a == "idVendor") return idFromLink(link, "vid_");
    if (a == "idProduct") return idFromLink(link, "pid_");
    if (a == "serial") return serialOfLink(link);
    return {};
}

bool readExtensionUnitDescriptor(const std::string& node_path, XuInfo& out) {
    out.descriptor_read = false;
    const std::string link = linkOf(node_path);
    const auto vid = idFromLink(link, "vid_"), pid = idFromLink(link, "pid_");
    if (vid.empty() || pid.empty()) return false;
    HubPort hub;
    if (!owningHubPort(link, hub)) return false;
    alignas(USB_NODE_CONNECTION_INFORMATION_EX)
        BYTE buffer[sizeof(USB_NODE_CONNECTION_INFORMATION_EX) + 32 * sizeof(USB_PIPE_INFO)] = {};
    auto* connection = reinterpret_cast<USB_NODE_CONNECTION_INFORMATION_EX*>(buffer);
    connection->ConnectionIndex = hub.port;
    DWORD returned = 0;
    if (!DeviceIoControl(hub.handle, IOCTL_USB_GET_NODE_CONNECTION_INFORMATION_EX,
            buffer, sizeof(buffer), buffer, sizeof(buffer), &returned, nullptr) ||
        returned < sizeof(USB_NODE_CONNECTION_INFORMATION_EX) ||
        connection->ConnectionStatus != DeviceConnected) return false;
    const auto& device = connection->DeviceDescriptor;
    // The port came from this capture interface's ancestry; also reject a
    // stale path whose port now belongs to another kind of USB device.
    if (device.idVendor != std::strtoul(vid.c_str(), nullptr, 16) ||
        device.idProduct != std::strtoul(pid.c_str(), nullptr, 16)) return false;
    out.vendor_id = device.idVendor;
    out.product_id = device.idProduct;
    int interface_number = -1;
    const auto lower_link = lower(link);
    const auto mi = lower_link.find("&mi_");
    if (mi != std::string::npos && lower_link.size() >= mi + 6 &&
        std::isxdigit(static_cast<unsigned char>(lower_link[mi + 4])) &&
        std::isxdigit(static_cast<unsigned char>(lower_link[mi + 5])))
        interface_number = static_cast<int>(std::strtoul(lower_link.substr(mi + 4, 2).c_str(), nullptr, 16));
    for (unsigned index = 0; index < device.bNumConfigurations; ++index) {
        std::vector<std::uint8_t> bytes;
        if (!configurationDescriptor(hub, static_cast<UCHAR>(index),
                static_cast<USHORT>(sizeof(USB_CONFIGURATION_DESCRIPTOR)), bytes))
            return false;
        USB_CONFIGURATION_DESCRIPTOR config{};
        std::memcpy(&config, bytes.data(), sizeof(config));
        if (config.bDescriptorType != USB_CONFIGURATION_DESCRIPTOR_TYPE ||
            config.bLength < sizeof(config) || config.wTotalLength < sizeof(config)) return false;
        if (connection->CurrentConfigurationValue &&
            config.bConfigurationValue != connection->CurrentConfigurationValue) continue;
        if (!configurationDescriptor(hub, static_cast<UCHAR>(index), config.wTotalLength, bytes)) return false;
        return detail::decodeXuDescriptor(bytes.data(), bytes.size(),
            reinterpret_cast<const std::uint8_t*>(&kExtensionUnitGuid), interface_number, out);
    }
    return false;
}

bool findVideoNodes(const std::string& serial_filter, std::vector<std::string>& out) {
    out.clear();
    if (!ensureMediaFoundation()) return false;
    IMFAttributes* attr = nullptr;
    if (FAILED(MFCreateAttributes(&attr, 1))) return false;
    attr->SetGUID(MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE, MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_GUID);
    IMFActivate** devs = nullptr;
    UINT32 count = 0;
    const HRESULT hr = MFEnumDeviceSources(attr, &devs, &count);
    release(attr);
    if (FAILED(hr)) return false;

    // Same vendor list as the Linux scan: one chip, one protocol, each product
    // under its own vendor id.
    static const char* const kKnownVendors[] = {"3438", "2375"};
    for (UINT32 i = 0; i < count; ++i) {
        WCHAR* wlink = nullptr;
        UINT32 n = 0;
        if (out.empty() &&
            SUCCEEDED(devs[i]->GetAllocatedString(
                MF_DEVSOURCE_ATTRIBUTE_SOURCE_TYPE_VIDCAP_SYMBOLIC_LINK, &wlink, &n))) {
            const std::string link = narrow(wlink);
            const std::string vendor = idFromLink(link, "vid_");
            const bool known = std::any_of(std::begin(kKnownVendors), std::end(kKnownVendors),
                                           [&](const char* v) { return vendor == v; });
            if (known && (serial_filter.empty() ||
                          serialOfLink(link).find(serial_filter) != std::string::npos)) {
                // One capture source carries both pins, so one device is two
                // node paths. The first match is the device, as on Linux.
                out.push_back(link);
                out.push_back(link + kStreamSeparator + "1");
            }
        }
        CoTaskMemFree(wlink);
        devs[i]->Release();
    }
    CoTaskMemFree(devs);
    return !out.empty();
}

}  // namespace win
}  // namespace esp876
}  // namespace cndcam

#endif  // _WIN32
