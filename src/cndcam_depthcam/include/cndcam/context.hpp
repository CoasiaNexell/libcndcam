// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/device.hpp"
#include "cndcam/export.hpp"
#include "cndcam/status.hpp"
#include <functional>
#include <memory>
#include <vector>

namespace cndcam {

// Event notification when hardware devices are plugged or unplugged.
struct DeviceEvent {
    enum class Type {
        Connected,
        Disconnected
    };

    Type       type = Type::Connected;
    DeviceInfo device_info;
};

using DeviceChangedCallback = std::function<void(const DeviceEvent& event)>;

// Context manages SDK runtime state, device enumeration, and hot-plug notifications.
class CNDCAM_API Context {
public:
    Context();
    virtual ~Context();

    // Query all currently connected CndCam devices (both USB and GMSL).
    virtual std::vector<DeviceInfo> queryDevices() const;

    // Create a device handle for the specified device information or index.
    virtual Result<std::shared_ptr<Device>> createDevice(const DeviceInfo& info);
    virtual Result<std::shared_ptr<Device>> getDevice(size_t index = 0);
    virtual Result<std::shared_ptr<Device>> getDeviceBySerial(const std::string& serial);

    // Register a callback for device connection / disconnection events (Hot-plug).
    virtual Status setDevicesChangedCallback(DeviceChangedCallback callback);

private:
    class Impl;
#if defined(_MSC_VER)
#pragma warning(push)
#pragma warning(disable : 4251)  // impl_ is private; DLL clients never touch it.
#endif
    std::unique_ptr<Impl> impl_;
#if defined(_MSC_VER)
#pragma warning(pop)
#endif
};

} // namespace cndcam
