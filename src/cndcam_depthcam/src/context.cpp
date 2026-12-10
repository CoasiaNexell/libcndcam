// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/context.hpp"
#include "cndcam/device.hpp"
#include "cndcam/logging.hpp"
#include "cndcam/usb_device_probe.hpp"
#include "cndcam/v4l2_device_probe.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <mutex>
#include <thread>
#include <vector>

namespace cndcam {

// Forward declaration of internal device creator
std::shared_ptr<Device> createDeviceFromInfo(const DeviceInfo& info);

class Context::Impl {
public:
    Impl() = default;

    ~Impl() {
        stopWatcher();
    }

    std::vector<DeviceInfo> queryDevices() const {
        std::vector<DeviceInfo> devices;

        // 1. Enumerate USB devices (CND family)
        const auto usb_devices = probeUsbDevices();
        for (const auto& usb : usb_devices) {
            const auto* candidate = findKnownUsbDeviceCandidate(usb.vid, usb.pid);
            bool is_cnd = (candidate != nullptr) ||
                          (usb.vid == 0x1e4e) || // eYs3D
                          (usb.vid == 0x2375);   // CoAsia / CND

            if (is_cnd) {
                DeviceInfo info;
                info.name = candidate ? candidate->label : (usb.product.empty() ? "CND USB Depth Camera" : usb.product);
                info.serial_number = usb.serial;
                info.vid = usb.vid;
                info.pid = usb.pid;
                info.physical_port = usb.bus_port;
                info.connection_type = usb.link_speed.empty() ? "USB" : describeUsbLinkSpeed(usb.link_speed);
                devices.push_back(std::move(info));
            }
        }

        // 2. Enumerate V4L2 / GMSL devices (CNS family, Linux only)
        const auto v4l2_nodes = probeV4l2CaptureDevices();
        for (const auto& node : v4l2_nodes) {
            if (node.card.find("cns") != std::string::npos ||
                node.driver.find("tegra") != std::string::npos ||
                node.card.find("s5k") != std::string::npos) {
                DeviceInfo info;
                info.name = "CNS GMSL Stereo Camera (" + node.card + ")";
                info.physical_port = node.path;
                info.connection_type = "GMSL2 / CSI";
                devices.push_back(std::move(info));
            }
        }

        return devices;
    }

    Result<std::shared_ptr<Device>> getDevice(size_t index) {
        auto list = queryDevices();
        if (index >= list.size()) {
            return Status::Error(StatusCode::DeviceNotFound,
                                 "No device found at index " + std::to_string(index));
        }
        return createDevice(list[index]);
    }

    Result<std::shared_ptr<Device>> getDeviceBySerial(const std::string& serial) {
        auto list = queryDevices();
        for (const auto& info : list) {
            if (info.serial_number == serial || info.physical_port == serial) {
                return createDevice(info);
            }
        }
        return Status::Error(StatusCode::DeviceNotFound,
                             "Device with serial '" + serial + "' was not found");
    }

    Result<std::shared_ptr<Device>> createDevice(const DeviceInfo& info) {
        auto dev = createDeviceFromInfo(info);
        if (!dev) {
            return Status::Error(StatusCode::BackendError,
                                 "Failed to instantiate device handle for " + info.name);
        }
        return dev;
    }

    Status setDevicesChangedCallback(DeviceChangedCallback callback) {
        bool need_start = false;
        bool need_stop = false;
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            callback_ = std::move(callback);
            if (callback_ && !watcher_running_) {
                need_start = true;
            } else if (!callback_ && watcher_running_) {
                need_stop = true;
            }
        }

        if (need_start) startWatcher();
        if (need_stop)  stopWatcher();
        return Status::Ok();
    }

private:
    void startWatcher() {
        if (watcher_running_.exchange(true)) return;
        last_known_devices_ = queryDevices();
        watcher_thread_ = std::thread([this]() {
            while (watcher_running_) {
                {
                    std::unique_lock<std::mutex> lock(cv_mutex_);
                    cv_.wait_for(lock, std::chrono::milliseconds(500), [this]() {
                        return !watcher_running_;
                    });
                }
                if (!watcher_running_) break;

                auto current = queryDevices();
                std::vector<DeviceInfo> added;
                std::vector<DeviceInfo> removed;

                for (const auto& cur : current) {
                    bool found = std::any_of(last_known_devices_.begin(), last_known_devices_.end(),
                        [&](const DeviceInfo& prev) {
                            return prev.vid == cur.vid && prev.pid == cur.pid &&
                                   prev.physical_port == cur.physical_port &&
                                   prev.serial_number == cur.serial_number;
                        });
                    if (!found) added.push_back(cur);
                }

                for (const auto& prev : last_known_devices_) {
                    bool found = std::any_of(current.begin(), current.end(),
                        [&](const DeviceInfo& cur) {
                            return prev.vid == cur.vid && prev.pid == cur.pid &&
                                   prev.physical_port == cur.physical_port &&
                                   prev.serial_number == cur.serial_number;
                        });
                    if (!found) removed.push_back(prev);
                }

                last_known_devices_ = current;
                DeviceChangedCallback cb;
                {
                    std::lock_guard<std::mutex> lock(cb_mutex_);
                    cb = callback_;
                }

                if (cb) {
                    for (const auto& dev : added) {
                        cb(DeviceEvent{DeviceEvent::Type::Connected, dev});
                    }
                    for (const auto& dev : removed) {
                        cb(DeviceEvent{DeviceEvent::Type::Disconnected, dev});
                    }
                }
            }
        });
    }

    void stopWatcher() {
        if (!watcher_running_.exchange(false)) return;
        {
            std::lock_guard<std::mutex> lock(cv_mutex_);
            cv_.notify_all();
        }
        if (watcher_thread_.joinable()) {
            watcher_thread_.join();
        }
    }

    DeviceChangedCallback   callback_;
    std::mutex              cb_mutex_;
    std::atomic<bool>       watcher_running_{false};
    std::thread             watcher_thread_;
    std::mutex              cv_mutex_;
    std::condition_variable cv_;
    std::vector<DeviceInfo> last_known_devices_;
};

Context::Context() : impl_(std::make_unique<Impl>()) {}
Context::~Context() = default;

std::vector<DeviceInfo> Context::queryDevices() const {
    return impl_->queryDevices();
}

Result<std::shared_ptr<Device>> Context::createDevice(const DeviceInfo& info) {
    return impl_->createDevice(info);
}

Result<std::shared_ptr<Device>> Context::getDevice(size_t index) {
    return impl_->getDevice(index);
}

Result<std::shared_ptr<Device>> Context::getDeviceBySerial(const std::string& serial) {
    return impl_->getDeviceBySerial(serial);
}

Status Context::setDevicesChangedCallback(DeviceChangedCallback callback) {
    return impl_->setDevicesChangedCallback(std::move(callback));
}

} // namespace cndcam
