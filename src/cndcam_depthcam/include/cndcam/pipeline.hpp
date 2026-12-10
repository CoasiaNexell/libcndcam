// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/context.hpp"
#include "cndcam/device.hpp"
#include "cndcam/export.hpp"
#include "cndcam/frame.hpp"
#include "cndcam/status.hpp"
#include "cndcam/stream_profile.hpp"
#include <functional>
#include <memory>
#include <vector>

namespace cndcam {

// Config specifies desired stream profiles and target device selection for a Pipeline.
// Header-only, so not exported from the DLL.
class Config {
public:
    Config() = default;

    void enableStream(StreamType type, int width = 0, int height = 0,
                      StreamFormat format = StreamFormat::Any, int fps = 0) {
        StreamProfile p;
        p.type = type;
        p.width = width;
        p.height = height;
        p.format = format;
        p.fps = fps;
        profiles_.push_back(p);
    }

    void enableAllStreams() {
        profiles_.clear();
        all_streams_ = true;
    }

    void enableDevice(std::string serial_number) {
        serial_number_ = std::move(serial_number);
    }

    void disableStream(StreamType type) {
        std::vector<StreamProfile> remaining;
        for (const auto& p : profiles_) {
            if (p.type != type) remaining.push_back(p);
        }
        profiles_ = std::move(remaining);
    }

    // Keep streaming across an unplug: when the device is lost the pipeline releases it,
    // retries start() every retry_interval_ms until the device is back, and resumes with
    // the same configuration. waitForFrames() meanwhile times out (it does not return
    // Disconnected); use Pipeline::setReconnectCallback() to be told. stop() ends it.
    void enableAutoReconnect(bool on = true, unsigned retry_interval_ms = 1000) {
        auto_reconnect_ = on;
        retry_interval_ms_ = retry_interval_ms ? retry_interval_ms : 1000;
    }

    const std::vector<StreamProfile>& requestedProfiles() const { return profiles_; }
    const std::string& requestedSerial() const { return serial_number_; }
    bool isAllStreamsRequested() const { return all_streams_; }
    bool autoReconnect() const { return auto_reconnect_; }
    unsigned retryIntervalMs() const { return retry_interval_ms_; }

private:
    std::vector<StreamProfile> profiles_;
    std::string                serial_number_;
    bool                       all_streams_ = false;
    bool                       auto_reconnect_ = false;
    unsigned                   retry_interval_ms_ = 1000;
};

// Profile containing the active running configuration of a started Pipeline.
// Header-only, so not exported from the DLL.
class PipelineProfile {
public:
    PipelineProfile() = default;
    PipelineProfile(std::shared_ptr<Device> dev, std::vector<StreamProfile> active_streams)
        : device_(std::move(dev)), streams_(std::move(active_streams)) {}

    std::shared_ptr<Device> getDevice() const { return device_; }
    const std::vector<StreamProfile>& getStreams() const { return streams_; }

private:
    std::shared_ptr<Device>    device_;
    std::vector<StreamProfile> streams_;
};

// High-level pipeline entry point (equivalent to rs2::pipeline).
class CNDCAM_API Pipeline {
public:
    Pipeline();
    explicit Pipeline(std::shared_ptr<Context> ctx);
    ~Pipeline();

    // Start streaming with user-specified configuration.
    Status start(const Config& config = {});

    // Stop streaming.
    Status stop();

    // Check if the pipeline is actively streaming.
    bool isStreaming() const;

    // Block until a new synchronized FrameSet arrives or timeout occurs.
    // Until the first FrameSet after start() has arrived, the wait is at least 10 s
    // whatever timeout_ms says: the first frames are known to come late.
    Result<FrameSet> waitForFrames(unsigned int timeout_ms = 5000);

    // Non-blocking poll for incoming frames. Returns true if a new FrameSet was retrieved.
    bool pollForFrames(FrameSet* frames);

    // With Config::enableAutoReconnect(): called with the loss (Disconnected) when the device
    // is lost and with Ok once streaming has resumed. Runs on an internal thread; it must not
    // call stop() or start(). Pass nullptr to remove it.
    using ReconnectCallback = std::function<void(const Status&)>;
    void setReconnectCallback(ReconnectCallback cb);

    // Get the active configuration and associated device.
    Result<PipelineProfile> getActiveProfile() const;
    std::shared_ptr<Device> getDevice() const;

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
