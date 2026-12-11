// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "esp876_xu.hpp"

#include <cerrno>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#if defined(__linux__)
#include <climits>
#include <fcntl.h>
#include <limits.h>
#include <linux/usb/video.h>
#include <linux/uvcvideo.h>
#include <linux/videodev2.h>
#include <stdlib.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#endif

// A default a layout module's own definition replaces; see the defaults below.
#if defined(_MSC_VER)
#define CNDCAM_LAYOUT_WEAK
#else
#define CNDCAM_LAYOUT_WEAK __attribute__((weak))
#endif

namespace cndcam {
namespace esp876 {

namespace {

// The busy bit is advisory: the vendor's Windows reference checks it after every
// CS 3 write and their Linux reference does not, so treat a persistent busy as a
// failure to report rather than a reason to hang.
constexpr int kBusyRetries = 10;

#if defined(__linux__)

// Resolve the USB device that owns a given video node and parse its
// VC_EXTENSION_UNIT descriptor.
//
// This must be tied to the node, not searched for: /sys/bus/usb/devices holds
// every USB device on the machine, and scanning it for the first descriptor
// that looks like an extension unit picks up whichever UVC device enumerated
// first -- on this bench a second capture card, which reported a nonsense
// bUnitID 1 / bControlSize 11. /sys/class/video4linux/<node>/device points at
// the USB *interface*; its parent directory is the device and holds
// `descriptors`.
bool readExtensionUnitDescriptor(const std::string& video_path, XuInfo& out) {
    const std::size_t slash = video_path.find_last_of('/');
    const std::string node = (slash == std::string::npos) ? video_path
                                                          : video_path.substr(slash + 1);
    const std::string link = "/sys/class/video4linux/" + node + "/device/..";
    char resolved[PATH_MAX];
    if (!::realpath(link.c_str(), resolved)) return false;
    const std::string base(resolved);

    // Confirm this really is the module before trusting the descriptor.
    auto readId = [&](const char* file, unsigned& value) {
        FILE* f = std::fopen((base + "/" + file).c_str(), "r");
        if (!f) return false;
        const bool ok = std::fscanf(f, "%x", &value) == 1;
        std::fclose(f);
        return ok;
    };
    unsigned vid = 0, pid = 0;
    if (readId("idVendor", vid) && readId("idProduct", pid)) {
        out.vendor_id = static_cast<std::uint16_t>(vid);
        out.product_id = static_cast<std::uint16_t>(pid);
    }

    FILE* f = std::fopen((base + "/descriptors").c_str(), "rb");
    if (!f) return false;
    std::vector<unsigned char> d(8192);
    const std::size_t n = std::fread(d.data(), 1, d.size(), f);
    std::fclose(f);

    for (std::size_t i = 0; i + 2 < n;) {
        const unsigned len = d[i];
        if (len < 2) break;
        // CS_INTERFACE (0x24) / VC_EXTENSION_UNIT (0x06). Validate the length
        // against the descriptor's own variable-size layout so a stray byte
        // pair inside another descriptor cannot be mistaken for one:
        //   bLength = 24 + bNrInPins + bControlSize
        if (d[i + 1] == 0x24 && d[i + 2] == 0x06 && i + 22 < n) {
            const unsigned nr_in_pins = d[i + 21];
            const std::size_t ctl_size_off = i + 22 + nr_in_pins;
            if (ctl_size_off < n) {
                const unsigned ctl_size = d[ctl_size_off];
                if (len == 24u + nr_in_pins + ctl_size &&
                    ctl_size_off + ctl_size < n) {
                    out.unit_id = d[i + 3];
                    out.num_controls = d[i + 20];
                    out.control_size = static_cast<std::uint8_t>(ctl_size);
                    for (unsigned k = 0; k < ctl_size && k < sizeof(out.bm_controls); ++k)
                        out.bm_controls[k] = d[ctl_size_off + 1 + k];
                    // guidExtensionCode is a little-endian GUID: the first
                    // three fields are byte-swapped, the last two in order.
                    const unsigned char* g = &d[i + 4];
                    char guid[40];
                    std::snprintf(guid, sizeof(guid),
                                  "%02x%02x%02x%02x-%02x%02x-%02x%02x-%02x%02x-"
                                  "%02x%02x%02x%02x%02x%02x",
                                  g[3], g[2], g[1], g[0], g[5], g[4], g[7], g[6], g[8], g[9],
                                  g[10], g[11], g[12], g[13], g[14], g[15]);
                    out.guid = guid;
                    out.descriptor_read = true;
                    return true;
                }
            }
        }
        i += len;
    }
    return false;
}

#elif defined(_WIN32)

bool readExtensionUnitDescriptor(const std::string& video_path, XuInfo& out) {
    return win::readExtensionUnitDescriptor(video_path, out);
}

#endif  // __linux__ || _WIN32

}  // namespace

std::string readUsbAttr(const std::string& node_path, const char* attr) {
#if defined(__linux__)
    const std::size_t slash = node_path.find_last_of('/');
    const std::string node =
        (slash == std::string::npos) ? node_path : node_path.substr(slash + 1);
    const std::string path = "/sys/class/video4linux/" + node + "/device/../" + attr;
    FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return {};
    char buf[128] = {0};
    if (!std::fgets(buf, sizeof(buf), f)) { std::fclose(f); return {}; }
    std::fclose(f);
    std::string s(buf);
    while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
    return s;
#elif defined(_WIN32)
    return win::readUsbAttr(node_path, attr);
#else
    (void)node_path; (void)attr;
    return {};
#endif
}

std::string usbInterfaceOf(const std::string& node_path) {
#if defined(__linux__)
    const std::size_t slash = node_path.find_last_of('/');
    const std::string node =
        (slash == std::string::npos) ? node_path : node_path.substr(slash + 1);
    const std::string link = "/sys/class/video4linux/" + node + "/device";
    char resolved[PATH_MAX];
    if (!::realpath(link.c_str(), resolved)) return {};
    const std::string full(resolved);
    const std::size_t cut = full.find_last_of('/');
    const std::string iface = cut == std::string::npos ? full : full.substr(cut + 1);
    // "<bus>-<port...>:<config>.<interface>", nothing else lives in that slot.
    return iface.find(':') != std::string::npos ? iface : std::string();
#else
    (void)node_path;
    return {};
#endif
}

#if defined(__linux__)
namespace {

bool writeSysfs(const char* path, const std::string& value, int& err) {
    const int fd = ::open(path, O_WRONLY);
    if (fd < 0) { err = errno; return false; }
    const bool ok = ::write(fd, value.data(), value.size()) == static_cast<ssize_t>(value.size());
    err = ok ? 0 : errno;
    ::close(fd);
    return ok;
}

void sleepMs(long ms) {
    struct timespec ts { ms / 1000, (ms % 1000) * 1000000L };
    nanosleep(&ts, nullptr);
}

}  // namespace
#endif

bool rebindUvc(const std::string& node_path, std::string& control_node_after,
               std::string& error) {
#if defined(__linux__)
    control_node_after.clear();
    const std::string iface = usbInterfaceOf(node_path);
    if (iface.empty()) {
        error = node_path + " is not a USB video node";
        return false;
    }
    // uvcvideo is bound through the VideoControl interface; the streaming
    // interfaces follow it. Unbinding anything else would not drop the cache.
    {
        const std::string sub = "/sys/bus/usb/devices/" + iface + "/bInterfaceSubClass";
        FILE* f = std::fopen(sub.c_str(), "r");
        char buf[8] = {0};
        const bool read = f && std::fgets(buf, sizeof buf, f);
        if (f) std::fclose(f);
        if (!read || std::strtoul(buf, nullptr, 16) != 0x01) {
            error = iface + " is not a VideoControl interface";
            return false;
        }
    }
    // The device's serial picks it out again afterwards, when its nodes may
    // have come back under other numbers.
    const std::string serial = readUsbAttr(node_path, "serial");

    const char* kUnbind = "/sys/bus/usb/drivers/uvcvideo/unbind";
    const char* kBind = "/sys/bus/usb/drivers/uvcvideo/bind";
    int err = 0;
    if (!writeSysfs(kUnbind, iface, err)) {
        error = std::string("unbind ") + iface + ": " + std::strerror(err);
        if (err == EACCES || err == EPERM)
            error += ". Run as root, or by hand:\n"
                     "    echo -n " + iface + " | sudo tee " + kUnbind + "\n"
                     "    echo -n " + iface + " | sudo tee " + kBind;
        return false;
    }
    sleepMs(100);
    if (!writeSysfs(kBind, iface, err)) {
        // The device is now unbound and has no video nodes; say so loudly.
        error = std::string("bind ") + iface + ": " + std::strerror(err) +
                " -- the module is UNBOUND; re-plug it or run: echo -n " + iface +
                " | sudo tee " + kBind;
        return false;
    }

    // udev recreates the nodes and applies their permissions shortly after.
    for (int i = 0; i < 50; ++i) {
        std::vector<std::string> nodes;
        if (findVideoNodes(serial, nodes) && !nodes.empty()) {
            control_node_after = nodes.front();
            return true;
        }
        sleepMs(100);
    }
    error = iface + " was rebound but its video nodes did not come back within 5 s";
    return false;
#else
    (void)node_path; (void)control_node_after;
    error = "Linux only";
    return false;
#endif
}

bool findVideoNodes(const std::string& serial_filter, std::vector<std::string>& out) {
#if defined(__linux__)
    out.clear();
    std::string first_serial;
    for (int i = 0; i < 64; ++i) {
        char path[32];
        std::snprintf(path, sizeof(path), "/dev/video%d", i);
        const int fd = ::open(path, O_RDWR);
        if (fd < 0) continue;
        struct v4l2_capability cap;
        std::memset(&cap, 0, sizeof(cap));
        const bool ok = ::ioctl(fd, VIDIOC_QUERYCAP, &cap) == 0;
        ::close(fd);
        if (!ok) continue;
        const std::uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps
                                                                            : cap.capabilities;
        if (!(caps & V4L2_CAP_VIDEO_CAPTURE)) continue;   // skips metadata nodes
        // Which USB vendors put an eSP876 behind this Extension Unit. The chip
        // is the same and so is the protocol, but each product
        // enumerates under its own vendor id, so there is nothing in a node's
        // identity to key on except the list.
        //
        // Not keyed on the Extension Unit GUID, which would be the robust test,
        // because only the node owning the VideoControl interface carries the
        // descriptor and this has to find the depth pin too.
        static const char* const kKnownVendors[] = {
            "3438",   // eYs3D -- G100+ and relatives
            "2375",   // CoAsia Nexell -- CND1xx
        };
        const std::string vendor = readUsbAttr(path, "idVendor");
        bool known = false;
        for (const char* v : kKnownVendors) if (vendor == v) { known = true; break; }
        if (!known) continue;
        if (!serial_filter.empty()) {
            const std::string s = readUsbAttr(path, "serial");
            if (s.find(serial_filter) == std::string::npos) continue;
        }
        // Keep to one device. Two cameras on the same host would otherwise be
        // collected into one list and paired across modules, which looks like a
        // working stereo source and is not.
        const std::string serial = readUsbAttr(path, "serial");
        if (out.empty()) first_serial = serial;
        else if (serial != first_serial) continue;
        out.emplace_back(path);
    }
    return !out.empty();
#elif defined(_WIN32)
    return win::findVideoNodes(serial_filter, out);
#else
    (void)serial_filter;
    out.clear();
    return false;
#endif
}

XuDevice::~XuDevice() { close(); }

bool XuDevice::open(const std::string& device_path) {
#if defined(__linux__)
    close();
    fd_ = ::open(device_path.c_str(), O_RDWR);
    if (fd_ < 0) {
        last_errno_ = errno;
        return false;
    }
    path_ = device_path;
    // A node that does not own the VideoControl interface returns ENOTTY for
    // every Extension Unit query, so reject it here rather than failing later
    // on the first register access.
    layout::RegisterAccess ra;
    if (!layout::registerAccess(ra)) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "XuDevice", "no eSP876 layout module in this build; the Extension Unit "
                     "path is unavailable (see esp876_layout.hpp)\n");
        close();
        return false;
    }
    std::uint8_t len[2] = {0, 0};
    if (!query(ra.selector, UVC_GET_LEN, len, 2)) {
        close();
        return false;
    }
    return true;
#elif defined(_WIN32)
    // Check the layout before acquiring the Windows device, so a build
    // without one does not activate a media source.
    close();
    layout::RegisterAccess ra;
    if (!layout::registerAccess(ra)) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "XuDevice", "no eSP876 layout module in this build; the Extension Unit "
                     "path is unavailable (see esp876_layout.hpp)\n");
        return false;
    }
    int err = 0;
    dev_ = win::acquireDevice(device_path, err);
    if (!dev_) {
        last_errno_ = err;
        return false;
    }
    path_ = device_path;
    std::uint8_t len[2] = {0, 0};
    if (!query(ra.selector, UVC_GET_LEN, len, 2)) {
        close();
        return false;
    }
    return true;
#else
    (void)device_path;
    last_errno_ = ENOSYS;
    return false;
#endif
}

void XuDevice::close() {
#if defined(__linux__)
    if (fd_ >= 0) ::close(fd_);
#elif defined(_WIN32)
    dev_.reset();
#endif
    fd_ = -1;
    path_.clear();
}

bool XuDevice::query(std::uint8_t selector, std::uint8_t request, std::uint8_t* data,
                     int len) const {
#if defined(__linux__)
    if (fd_ < 0) {
        last_errno_ = EBADF;
        return false;
    }
    struct uvc_xu_control_query q;
    std::memset(&q, 0, sizeof(q));
    q.unit = kExtensionUnitId;
    q.selector = selector;
    q.query = request;
    q.size = static_cast<__u16>(len);
    q.data = data;
    if (::ioctl(fd_, UVCIOC_CTRL_QUERY, &q) < 0) {
        last_errno_ = errno;
        return false;
    }
    last_errno_ = 0;
    return true;
#elif defined(_WIN32)
    if (!dev_) {
        last_errno_ = EBADF;
        return false;
    }
    int err = 0;
    const bool ok = win::xuQuery(*dev_, selector, request, data, len, err);
    last_errno_ = err;
    return ok;
#else
    (void)selector; (void)request; (void)data; (void)len;
    last_errno_ = ENOSYS;
    return false;
#endif
}

bool XuDevice::probe(XuInfo& out) const {
#if defined(__linux__) || defined(_WIN32)
    out = XuInfo{};
    // Scan the range the descriptor bitmap can express. A selector the device
    // does not implement simply fails, which is harmless.
    //
    // One selector must not be queried here at all -- not even for GET_INFO.
    // The flash data selector's length is whatever the pending command set it
    // to, and the driver settles on a length the first time the selector is
    // touched. Touching it with no command pending leaves a length that makes
    // every later flash transfer fail with ENOBUFS, and that state outlives the
    // process: a probe run is enough to break the next program's flash reads
    // until the module is re-plugged.
    //
    // So the data selector is reported from the descriptor bitmap only. Its
    // presence is already in bmControls; nothing here needs to ask the device.
    layout::Selectors sel{};
    const bool know_data_cs = layout::selectors(sel);
    for (int cs = 1; cs <= 0x10; ++cs) {
        if (know_data_cs && cs == sel.data) {
            out.present[cs] = true;
            out.length[cs] = -1;   // dynamic, deliberately not queried; see the header
            out.caps[cs] = 0;      // unknown: asking would cost a flash session
            continue;
        }
        std::uint8_t len[2] = {0, 0};
        if (!query(static_cast<std::uint8_t>(cs), UVC_GET_LEN, len, 2)) continue;
        out.present[cs] = true;
        out.length[cs] = len[0] | (len[1] << 8);
        std::uint8_t info = 0;
        if (query(static_cast<std::uint8_t>(cs), UVC_GET_INFO, &info, 1)) out.caps[cs] = info;
    }
    readExtensionUnitDescriptor(path_, out);
    return true;
#else
    (void)out;
    return false;
#endif
}

bool XuDevice::setCur(std::uint8_t selector, const std::uint8_t* data, int len) const {
#if defined(__linux__) || defined(_WIN32)
    // The ioctl takes a non-const pointer even for SET_CUR, so copy.
    std::vector<std::uint8_t> buf(data, data + len);
    return query(selector, UVC_SET_CUR, buf.data(), len);
#else
    (void)selector; (void)data; (void)len;
    return false;
#endif
}

bool XuDevice::getCur(std::uint8_t selector, std::uint8_t* data, int len) const {
#if defined(__linux__) || defined(_WIN32)
    return query(selector, UVC_GET_CUR, data, len);
#else
    (void)selector; (void)data; (void)len;
    return false;
#endif
}

bool XuDevice::readRawRegister(std::uint16_t address, bool is_hw, std::uint8_t& value) const {
    layout::RegisterAccess ra;
    if (!layout::registerAccess(ra)) {
        last_errno_ = ENOSYS;
        return false;
    }
    std::vector<std::uint8_t> p(static_cast<std::size_t>(ra.payload_bytes), 0);
    p[0] = static_cast<std::uint8_t>((is_hw ? ra.flag_hw : ra.flag_fw) | ra.flag_read);
    if (is_hw) {
        p[1] = static_cast<std::uint8_t>(address >> 8);
        p[2] = static_cast<std::uint8_t>(address & 0xFF);
    } else {
        p[1] = static_cast<std::uint8_t>(address & 0xFF);
    }
    std::vector<std::uint8_t> r(static_cast<std::size_t>(ra.payload_bytes), 0);
    std::lock_guard<std::mutex> lock(transfer_mutex_);
    if (!setCur(ra.selector, p.data(), ra.payload_bytes)) return false;
    if (!getCur(ra.selector, r.data(), ra.payload_bytes)) return false;
    value = r[1];
    return true;
}

// Sensor register access: a read arms with SET_CUR and takes the value with
// GET_CUR; a write is SET_CUR and the GET_CUR echo. A written value goes high
// byte first and a read one comes back low byte first.
namespace {
constexpr std::uint8_t kSensorSelector  = 0x02;
constexpr int          kSensorPayload   = 6;
constexpr std::uint8_t kSensorWriteFlag = 0x07;
constexpr std::uint8_t kSensorReadBit   = 0x80;
constexpr std::uint8_t kSensorPortBit   = 0x08;
// The parts of kSensorWriteFlag: always set, 16-bit address, 16-bit data.
constexpr std::uint8_t kI2cBaseFlag     = 0x01;
constexpr std::uint8_t kI2cAddress16Bit = 0x02;
constexpr std::uint8_t kI2cData16Bit    = 0x04;

std::uint8_t sensorFlag(int port, bool read) {
    return static_cast<std::uint8_t>(kSensorWriteFlag | (read ? kSensorReadBit : 0) |
                                     (port ? kSensorPortBit : 0));
}
}  // namespace

bool XuDevice::readI2c(int port, std::uint8_t slave, std::uint16_t address, bool address16,
                       bool data16, std::uint16_t& value) const {
    if (port != 0 && port != 1) {
        last_errno_ = EINVAL;
        return false;
    }
    std::uint8_t p[kSensorPayload] = {};
    p[0] = static_cast<std::uint8_t>(kI2cBaseFlag | kSensorReadBit |
                                     (address16 ? kI2cAddress16Bit : 0) |
                                     (data16 ? kI2cData16Bit : 0) |
                                     (port ? kSensorPortBit : 0));
    p[1] = slave;
    if (address16) {
        p[2] = static_cast<std::uint8_t>(address >> 8);
        p[3] = static_cast<std::uint8_t>(address & 0xFF);
    } else {
        p[2] = static_cast<std::uint8_t>(address & 0xFF);
    }
    std::uint8_t r[kSensorPayload] = {};
    std::lock_guard<std::mutex> lock(transfer_mutex_);
    if (!setCur(kSensorSelector, p, kSensorPayload)) return false;
    if (!getCur(kSensorSelector, r, kSensorPayload)) return false;
    // Low byte first, as readSensorRegister takes it.
    value = data16 ? static_cast<std::uint16_t>(r[1] | (r[2] << 8)) : r[1];
    return true;
}

bool XuDevice::readSensorRegister(int port, std::uint8_t slave, std::uint16_t address,
                                  std::uint16_t& value) const {
    if (port != 0 && port != 1) {
        last_errno_ = EINVAL;
        return false;
    }
    std::uint8_t p[kSensorPayload] = {};
    p[0] = sensorFlag(port, true);
    p[1] = slave;
    p[2] = static_cast<std::uint8_t>(address >> 8);
    p[3] = static_cast<std::uint8_t>(address & 0xFF);
    std::uint8_t r[kSensorPayload] = {};
    std::lock_guard<std::mutex> lock(transfer_mutex_);
    if (!setCur(kSensorSelector, p, kSensorPayload)) return false;
    if (!getCur(kSensorSelector, r, kSensorPayload)) return false;
    value = static_cast<std::uint16_t>(r[1] | (r[2] << 8));
    return true;
}

bool XuDevice::writeSensorRegister(int port, std::uint8_t slave, std::uint16_t address,
                                   std::uint16_t value) const {
    if (port != 0 && port != 1) {
        last_errno_ = EINVAL;
        return false;
    }
    std::uint8_t p[kSensorPayload] = {};
    p[0] = sensorFlag(port, false);
    p[1] = slave;
    p[2] = static_cast<std::uint8_t>(address >> 8);
    p[3] = static_cast<std::uint8_t>(address & 0xFF);
    p[4] = static_cast<std::uint8_t>(value >> 8);
    p[5] = static_cast<std::uint8_t>(value & 0xFF);
    std::uint8_t echo[kSensorPayload] = {};
    std::lock_guard<std::mutex> lock(transfer_mutex_);
    if (!setCur(kSensorSelector, p, kSensorPayload)) return false;
    // Read back: the echo is what the module took.
    if (!getCur(kSensorSelector, echo, kSensorPayload)) return false;
    if (std::memcmp(echo, p, kSensorPayload) != 0) {
        last_errno_ = EIO;
        return false;
    }
    return true;
}

bool XuDevice::writeRawRegister(std::uint16_t address, bool is_hw, std::uint8_t value) const {
    layout::RegisterAccess ra;
    if (!layout::registerAccess(ra)) {
        last_errno_ = ENOSYS;
        return false;
    }
    std::vector<std::uint8_t> p(static_cast<std::size_t>(ra.payload_bytes), 0);
    p[0] = is_hw ? ra.flag_hw : ra.flag_fw;
    if (is_hw) {
        p[1] = static_cast<std::uint8_t>(address >> 8);
        p[2] = static_cast<std::uint8_t>(address & 0xFF);
        p[3] = value;
    } else {
        p[1] = static_cast<std::uint8_t>(address & 0xFF);
        p[2] = value;
    }
    std::lock_guard<std::mutex> lock(transfer_mutex_);
    if (!setCur(ra.selector, p.data(), ra.payload_bytes)) return false;
    // A write is followed by a busy check: read the same control back and retry
    // while the busy bit the layout names is set.
    for (int i = 0; i < kBusyRetries; ++i) {
        std::vector<std::uint8_t> r(static_cast<std::size_t>(ra.payload_bytes), 0);
        if (!getCur(ra.selector, r.data(), ra.payload_bytes)) return false;
        if ((r[0] & ra.busy_mask) == 0) return true;
    }
    last_errno_ = EBUSY;
    return false;
}

bool XuDevice::readRegister(layout::Register reg, std::uint8_t& value) const {
    std::uint16_t address = 0;
    bool is_hw = false;
    if (!layout::registerAddress(reg, address, is_hw)) {
        last_errno_ = ENOSYS;
        return false;
    }
    return readRawRegister(address, is_hw, value);
}

bool XuDevice::writeRegister(layout::Register reg, std::uint8_t value) const {
    std::uint16_t address = 0;
    bool is_hw = false;
    if (!layout::registerAddress(reg, address, is_hw)) {
        last_errno_ = ENOSYS;
        return false;
    }
    return writeRawRegister(address, is_hw, value);
}

// Default for a layout archive built before the depth-quality block existed; a
// layout module that defines it wins. Same arrangement as the calibration-file
// functions in esp876_flash.cpp.
//
// MSVC cannot use the GNU weak function attribute above. Its default is
// compiled only with CNDCAM_ESP876_LAYOUT_STUB; a private MSVC layout module
// must define every function in the current header.
#if !defined(_MSC_VER) || defined(CNDCAM_ESP876_LAYOUT_STUB)
namespace layout {
CNDCAM_LAYOUT_WEAK int depthQualitySetup(std::uint16_t, const MaskedWrite** steps) {
    if (steps) *steps = nullptr;
    return 0;
}
CNDCAM_LAYOUT_WEAK bool rectifierHomography(RectifierHomography&) { return false; }
}  // namespace layout
#endif

// The sparse mode came later still. MSVC has no weak default, so CMake looks in
// a prebuilt layout library for it and defines CNDCAM_ESP876_LAYOUT_WITHOUT_SPARSE
// when the library predates it: the mode is then unavailable rather than the
// link broken.
#if !defined(_MSC_VER) || defined(CNDCAM_ESP876_LAYOUT_STUB) || \
    defined(CNDCAM_ESP876_LAYOUT_WITHOUT_SPARSE)
namespace layout {
CNDCAM_LAYOUT_WEAK bool sparseModeLayout(SparseModeLayout&) { return false; }
}  // namespace layout
#endif

bool XuDevice::applyDepthQuality(std::uint16_t product_id, int& applied, int& total) const {
    applied = 0;
    const layout::MaskedWrite* steps = nullptr;
    total = layout::depthQualitySetup(product_id, &steps);
    // Stop at the first register that does not read back what was written: a
    // later step may assume an earlier one held.
    for (int i = 0; i < total; ++i) {
        const layout::MaskedWrite& w = steps[i];
        std::uint8_t current = 0;
        if (!readRawRegister(w.address, w.is_hw, current)) return false;
        const auto value = static_cast<std::uint8_t>((current & ~w.mask) | w.value);
        if (!writeRawRegister(w.address, w.is_hw, value)) return false;
        std::uint8_t check = 0;
        if (!readRawRegister(w.address, w.is_hw, check)) return false;
        if (check != value) {
            last_errno_ = EIO;
            return false;
        }
        ++applied;
    }
    return true;
}

bool XuDevice::setPostProcess(bool enable, std::uint8_t& readback, bool& precondition_held) const {
    std::uint8_t current = 0;
    if (!readRegister(layout::Register::kHwPostProcess, current)) return false;
    std::uint8_t value = 0;
    if (!layout::buildPostProcessValue(enable, current, value, precondition_held)) {
        last_errno_ = ENOSYS;
        return false;
    }
    if (!writeRegister(layout::Register::kHwPostProcess, value)) return false;
    return readRegister(layout::Register::kHwPostProcess, readback);
}

namespace {
int lowestBit(std::uint8_t mask) {
    int shift = 0;
    while (shift < 8 && !(mask & (1u << shift))) ++shift;
    return shift;
}
}  // namespace

bool XuDevice::writeField(const layout::RegisterField& field, std::uint8_t in_place) const {
    std::uint8_t current = 0;
    if (!readRawRegister(field.address, field.is_hw, current)) return false;
    const auto value = static_cast<std::uint8_t>((current & ~field.mask) | (in_place & field.mask));
    if (!writeRawRegister(field.address, field.is_hw, value)) return false;
    std::uint8_t check = 0;
    if (!readRawRegister(field.address, field.is_hw, check)) return false;
    if (check != value) {
        last_errno_ = EIO;
        return false;
    }
    return true;
}

bool XuDevice::sparseModeAvailable() {
    layout::SparseModeLayout l;
    return layout::sparseModeLayout(l);
}

int XuDevice::sparseParamMax(int index) {
    layout::SparseModeLayout l;
    if (!layout::sparseModeLayout(l) || index < 0 || index >= layout::SparseModeLayout::kParamCount)
        return -1;
    const std::uint8_t mask = l.params[index].mask;
    return mask >> lowestBit(mask);
}

bool XuDevice::readSparseRegisters(RegisterSnapshot& out) const {
    out = RegisterSnapshot{};
    layout::SparseModeLayout l;
    if (!layout::sparseModeLayout(l)) {
        last_errno_ = ENOSYS;
        return false;
    }
    const auto add = [&](const layout::RegisterField& f) {
        for (int i = 0; i < out.count; ++i)
            if (out.address[i] == f.address && out.is_hw[i] == f.is_hw) return true;
        if (out.count >= RegisterSnapshot::kMax) return false;
        out.address[out.count] = f.address;
        out.is_hw[out.count] = f.is_hw;
        if (!readRawRegister(f.address, f.is_hw, out.value[out.count])) return false;
        ++out.count;
        return true;
    };
    for (const auto& f : l.switches)
        if (!add(f)) return false;
    for (const auto& f : l.params)
        if (!add(f)) return false;
    return true;
}

bool XuDevice::restoreRegisters(const RegisterSnapshot& s, RestoreReport* report) const {
    const auto err = [this] { return last_errno_ != 0 ? last_errno_ : EIO; };
    const RestoreReport r = restoreEach(
        s.count,
        [&](int i) { return writeRawRegister(s.address[i], s.is_hw[i], s.value[i]) ? 0 : err(); },
        [&](int i, std::uint8_t& v) { return readRawRegister(s.address[i], s.is_hw[i], v) ? 0 : err(); },
        [&](int i) { return s.value[i]; });
    if (report) *report = r;
    if (!r.ok()) last_errno_ = r.first_error;
    return r.ok();
}

bool XuDevice::enableSparseMode(const int* params, int count) const {
    layout::SparseModeLayout l;
    if (!layout::sparseModeLayout(l) || count != layout::SparseModeLayout::kParamCount) {
        last_errno_ = ENOSYS;
        return false;
    }
    // The switches first, then every field.
    for (int i = 0; i < layout::SparseModeLayout::kSwitchCount; ++i)
        if (!writeField(l.switches[i], l.on[i])) return false;
    for (int i = 0; i < count; ++i)
        if (!writeSparseParam(i, params[i])) return false;
    return true;
}

bool XuDevice::writeSparseParam(int index, int value) const {
    layout::SparseModeLayout l;
    if (!layout::sparseModeLayout(l) || index < 0 ||
        index >= layout::SparseModeLayout::kParamCount) {
        last_errno_ = ENOSYS;
        return false;
    }
    const layout::RegisterField& f = l.params[index];
    const int shift = lowestBit(f.mask);
    const int max = f.mask >> shift;
    if (value < 0 || value > max) {
        last_errno_ = EINVAL;
        return false;
    }
    return writeField(f, static_cast<std::uint8_t>(value << shift));
}

}  // namespace esp876
}  // namespace cndcam
