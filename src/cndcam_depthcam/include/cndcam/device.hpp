// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/export.hpp"
#include "cndcam/frame.hpp"
#include "cndcam/status.hpp"
#include "cndcam/stream_profile.hpp"
#include <functional>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

namespace cndcam {

// Common sensor control options matching modern depth-camera capabilities.
enum class Option : int {
    Exposure = 0,
    Gain,
    AutoExposure,
    WhiteBalance,
    AutoWhiteBalance,
    LaserPower,
    DepthUnits,
    VisualPreset,
    EmitterEnabled
};

inline std::string_view toString(Option opt) {
    switch (opt) {
    case Option::Exposure:         return "Exposure";
    case Option::Gain:             return "Gain";
    case Option::AutoExposure:     return "AutoExposure";
    case Option::WhiteBalance:     return "WhiteBalance";
    case Option::AutoWhiteBalance: return "AutoWhiteBalance";
    case Option::LaserPower:       return "LaserPower";
    case Option::DepthUnits:       return "DepthUnits";
    case Option::VisualPreset:     return "VisualPreset";
    case Option::EmitterEnabled:   return "EmitterEnabled";
    }
    return "Unknown";
}

struct OptionRange {
    float min = 0.0f;
    float max = 0.0f;
    float step = 0.0f;
    float def = 0.0f;
};

enum class SensorType : int {
    Any = 0,
    Color,
    Depth,
    RawStereo
};

// Information describing a physical or virtual camera device.
struct DeviceInfo {
    std::string name;
    std::string serial_number;
    std::string firmware_version;
    std::string connection_type; // e.g. "USB 3.0", "USB 2.0", "GMSL2"
    uint16_t    vid = 0;
    uint16_t    pid = 0;
    std::string physical_port;
};

// Abstract sensor interface for individual streaming units (Color, Depth, Stereo).
class CNDCAM_API Sensor {
public:
    virtual ~Sensor() = default;

    virtual SensorType getType() const = 0;
    virtual std::string getName() const = 0;

    virtual std::vector<StreamProfile> getStreamProfiles() const = 0;

    virtual Status open(const StreamProfile& profile) = 0;
    virtual Status start(std::function<void(StreamFrame)> callback) = 0;

    // Streaming failures (device lost, no frames) happen on a worker thread and
    // cannot be returned from a call. They are reported here instead; the callback
    // runs on that thread, once per failure episode.
    using ErrorCallback = std::function<void(const Status&)>;
    virtual void   setErrorCallback(ErrorCallback) {}
    // Most recent streaming failure, or Ok after a frame was delivered again.
    virtual Status getLastStatus() const { return Status::Ok(); }
    virtual Status stop() = 0;
    virtual void   close() = 0;
    virtual bool   isOpen() const = 0;
    virtual bool   isStreaming() const = 0;

    virtual bool   supportsOption(Option option) const = 0;
    virtual Result<float> getOption(Option option) const = 0;
    virtual Status setOption(Option option, float value) = 0;
    virtual Result<OptionRange> getOptionRange(Option option) const = 0;
};

// Abstract physical device containing one or more sensors.
class CNDCAM_API Device {
public:
    virtual ~Device() = default;

    virtual DeviceInfo getInfo() const = 0;
    virtual std::vector<std::shared_ptr<Sensor>> getSensors() const = 0;
    virtual std::shared_ptr<Sensor> getSensor(SensorType type) const = 0;

    virtual Status hardwareReset() = 0;
};

class IDepthCamera;

// Wraps an already-created camera in a Device with a Color and a Depth sensor.
// The sensors share the camera: it is opened once, by whichever sensor opens
// first, and read by a single thread that feeds both. Used by the context for
// every backend, and by tests and custom backends to supply their own camera.
CNDCAM_API std::shared_ptr<Device> createDeviceFromCamera(const DeviceInfo& info,
                                                          std::shared_ptr<IDepthCamera> cam);

} // namespace cndcam
