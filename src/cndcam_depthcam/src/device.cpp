// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/device.hpp"
#include "cndcam/context.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam/logging.hpp"
#include "cndcam/types.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <map>
#include <memory>
#include <mutex>
#include <thread>

namespace cndcam {

inline StreamType toStreamType(SensorType type) {
    switch (type) {
    case SensorType::Color: return StreamType::Color;
    case SensorType::Depth: return StreamType::Depth;
    default: return StreamType::Any;
    }
}

// Forward declaration
std::shared_ptr<Device> createDeviceFromInfo(const DeviceInfo& info);

// One IDepthCamera is shared by the Color and Depth sensors of a device. The
// camera hands back a colour+depth pair per grab() and starts its streams on
// the first one, so it must be opened once and read by one thread; the sensors
// subscribe to that single reader instead of each opening and grabbing.
class CameraHub {
public:
    using FrameFn  = std::function<void(const Frame&)>;
    using StatusFn = std::function<void(const Status&)>;   // Ok = recovered

    explicit CameraHub(std::shared_ptr<IDepthCamera> cam) : cam_(std::move(cam)) {}
    ~CameraHub() { shutdown(); }

    // Opens the camera for the first user; later users share that open.
    Status acquire(const OpenParams& params) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (users_ == 0) {
            if (Status s = cam_->openDevice(params); !s.ok()) return s;
        }
        ++users_;
        return Status::Ok();
    }

    // The last user closes the camera.
    void release() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (users_ == 0) return;
            if (--users_ > 0) return;
        }
        shutdown();
    }

    void subscribe(int id, FrameFn frame, StatusFn status) {
        std::lock_guard<std::mutex> lock(mutex_);
        listeners_[id] = Listener{std::move(frame), std::move(status)};
        if (!running_) {
            if (worker_.joinable()) worker_.join();   // A worker that ended on device loss.
            running_ = true;
            worker_ = std::thread([this]() { run(); });
        }
    }

    // When this returns, the listener's callbacks are not running and will not run again,
    // so the caller may destroy whatever they refer to. (Called from inside a callback of
    // the same worker it cannot wait for itself, and returns at once.)
    void unsubscribe(int id) {
        std::thread to_join;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            listeners_.erase(id);
            if (listeners_.empty()) {
                running_ = false;
                to_join = std::move(worker_);
            }
        }
        if (to_join.joinable()) {
            to_join.join();
        } else if (std::this_thread::get_id() != worker_id_.load()) {
            // The reader keeps running for the other sensor: wait out a dispatch that may
            // already hold a copy of this listener.
            std::lock_guard<std::mutex> wait(dispatch_mutex_);
        }
    }

private:
    struct Listener { FrameFn frame; StatusFn status; };
    static constexpr int kStallThreshold = 20;

    void shutdown() {
        std::thread to_join;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            listeners_.clear();
            running_ = false;
            users_ = 0;
            to_join = std::move(worker_);
        }
        if (to_join.joinable()) to_join.join();
        cam_->close();
    }

    // Calls fn(listener) for every current listener. The snapshot is taken after the
    // dispatch lock, so a listener removed by unsubscribe() is either not in it or
    // finishes before unsubscribe() returns.
    template <typename Fn>
    void dispatch(Fn fn) {
        std::lock_guard<std::mutex> d(dispatch_mutex_);
        std::vector<Listener> v;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            for (const auto& kv : listeners_) v.push_back(kv.second);
        }
        for (auto& l : v) fn(l);
    }

    bool isRunning() {
        std::lock_guard<std::mutex> lock(mutex_);
        return running_;
    }

    void run() {
        worker_id_ = std::this_thread::get_id();
        int  fail_streak = 0;
        bool reported = false;
        while (isRunning()) {
            Frame out;
            Status grab_st = cam_->grabFrame(out);
            if (grab_st.ok()) {
                if (fail_streak > 0) {
                    fail_streak = 0;
                    reported = false;
                    dispatch([](Listener& l) { if (l.status) l.status(Status::Ok()); });
                }
                dispatch([&out](Listener& l) { if (l.frame) l.frame(out); });
                continue;
            }
            ++fail_streak;
            // A lost device will not come back by retrying; a slow one might. A busy one
            // (another application holds it) will not either, but it is not an unplug.
            const bool busy = grab_st.code() == StatusCode::DeviceBusy;
            const bool lost = busy || grab_st.code() == StatusCode::Disconnected || !cam_->isOpen();
            if (!reported && (lost || fail_streak >= kStallThreshold)) {
                reported = true;
                Status st = busy
                    ? Status::Error(StatusCode::DeviceBusy,
                                    "device could not stream: " + grab_st.message(), grab_st.systemCode())
                    : lost
                    ? Status::Error(StatusCode::Disconnected,
                                    "device lost while streaming: " + grab_st.message(), grab_st.systemCode())
                    : Status::Error(StatusCode::Timeout,
                                    std::to_string(fail_streak) + " consecutive grab failures: " +
                                        grab_st.message(), grab_st.systemCode());
                CNDCAM_LOG_ERROR("Sensor", st.toString());
                dispatch([&st](Listener& l) { if (l.status) l.status(st); });
            }
            if (lost) break;   // Nothing left to grab from.
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::lock_guard<std::mutex> lock(mutex_);
        running_ = false;
    }

    std::shared_ptr<IDepthCamera>  cam_;
    std::mutex                     mutex_;
    std::mutex                     dispatch_mutex_;   // Held while listener callbacks run.
    std::atomic<std::thread::id>   worker_id_{};
    int                            users_{0};
    bool                           running_{false};
    std::map<int, Listener>        listeners_;
    std::thread                    worker_;
};

// Generic concrete Sensor implementation backed by IDepthCamera
class DepthCamSensor : public Sensor {
public:
    DepthCamSensor(SensorType type, std::string name, std::shared_ptr<IDepthCamera> cam,
                   std::shared_ptr<CameraHub> hub)
        : type_(type), name_(std::move(name)), cam_(std::move(cam)), hub_(std::move(hub)) {}
    ~DepthCamSensor() override { close(); }

    SensorType getType() const override { return type_; }
    std::string getName() const override { return name_; }

    std::vector<StreamProfile> getStreamProfiles() const override {
        std::vector<StreamProfile> profiles;
        if (auto* mode_ctrl = cam_->as<ICaptureModeControl>()) {
            std::vector<CaptureModeInfo> modes;
            if (mode_ctrl->listCaptureModes(modes)) {
                for (const auto& m : modes) {
                    StreamProfile p;
                    if (type_ == SensorType::Depth && m.has_depth) {
                        p.width = m.depth_width;
                        p.height = m.depth_height;
                        p.fps = m.fps;
                        p.type = StreamType::Depth;
                        p.format = StreamFormat::Z16;
                        profiles.push_back(p);
                    } else if (type_ == SensorType::Color && m.has_colour) {
                        p.width = m.colour_width;
                        p.height = m.colour_height;
                        p.fps = m.fps;
                        p.type = StreamType::Color;
                        p.format = StreamFormat::BGR8;
                        profiles.push_back(p);
                    }
                }
            }
        }
        if (profiles.empty()) {
            // Default fallback profile
            StreamProfile def;
            def.type = toStreamType(type_);
            def.width = 1280;
            def.height = 720;
            def.fps = 30;
            def.format = (type_ == SensorType::Depth) ? StreamFormat::Z16 : StreamFormat::BGR8;
            profiles.push_back(def);
        }
        return profiles;
    }

    Status open(const StreamProfile& profile) override {
        if (is_open_) return Status::Ok();
        OpenParams params;
        params.width = profile.width;
        params.height = profile.height;
        params.fps = profile.fps;

        if (Status s = hub_->acquire(params); !s.ok()) return s;
        is_open_ = true;
        active_profile_ = profile;
        return Status::Ok();
    }

    Status start(std::function<void(StreamFrame)> callback) override {
        if (!is_open_) {
            return Status::Error(StatusCode::InvalidParam, "Sensor is not open");
        }
        if (is_streaming_) return Status::Ok();

        callback_ = std::move(callback);
        is_streaming_ = true;
        {
            std::lock_guard<std::mutex> lock(status_mutex_);
            stream_status_ = Status::Ok();
        }
        hub_->subscribe(
            sensor_id_,
            [this](const Frame& out) {
                ImageBuffer buf = (type_ == SensorType::Depth) ? out.depth : out.color;
                if (buf.empty() || !callback_) return;
                cndcam::StreamFrame f(active_profile_, buf, ++frame_seq_, out.timestamp_ns / 1000, out.holder);
                callback_(f);
            },
            [this](const Status& st) {
                ErrorCallback cb;
                {
                    std::lock_guard<std::mutex> lock(status_mutex_);
                    stream_status_ = st;          // Ok = recovered.
                    if (!st.ok()) cb = error_cb_;
                }
                if (cb) cb(st);
            });
        return Status::Ok();
    }

    Status stop() override {
        if (!is_streaming_) return Status::Ok();
        is_streaming_ = false;
        hub_->unsubscribe(sensor_id_);
        return Status::Ok();
    }

    void close() override {
        stop();
        if (is_open_) {
            is_open_ = false;
            hub_->release();
        }
    }

    void setErrorCallback(ErrorCallback cb) override {
        std::lock_guard<std::mutex> lock(status_mutex_);
        error_cb_ = std::move(cb);
    }

    Status getLastStatus() const override {
        std::lock_guard<std::mutex> lock(status_mutex_);
        return stream_status_;
    }

    bool isOpen() const override { return is_open_; }
    bool isStreaming() const override { return is_streaming_; }

    bool supportsOption(Option option) const override {
        switch (option) {
        case Option::Exposure:
        case Option::AutoExposure:
            return cam_->as<IExposureControl>() != nullptr;
        case Option::WhiteBalance:
        case Option::AutoWhiteBalance:
            return cam_->as<IWhiteBalanceControl>() != nullptr;
        default:
            return false;
        }
    }

    Result<float> getOption(Option option) const override {
        if (option == Option::Exposure) {
            if (auto* ctrl = cam_->as<IExposureControl>()) {
                int val = 0;
                if (ctrl->getExposure(val)) return static_cast<float>(val);
            }
        } else if (option == Option::AutoExposure) {
            if (auto* ctrl = cam_->as<IExposureControl>()) {
                bool enabled = false;
                if (ctrl->getAutoExposure(enabled)) return enabled ? 1.0f : 0.0f;
            }
        } else if (option == Option::WhiteBalance) {
            if (auto* ctrl = cam_->as<IWhiteBalanceControl>()) {
                int val = 0;
                if (ctrl->getWhiteBalance(val)) return static_cast<float>(val);
            }
        } else if (option == Option::AutoWhiteBalance) {
            if (auto* ctrl = cam_->as<IWhiteBalanceControl>()) {
                bool enabled = false;
                if (ctrl->getAutoWhiteBalance(enabled)) return enabled ? 1.0f : 0.0f;
            }
        }
        return Status::Error(StatusCode::NotSupported, "Option is not supported by sensor");
    }

    Status setOption(Option option, float value) override {
        if (option == Option::Exposure) {
            if (auto* ctrl = cam_->as<IExposureControl>()) {
                ctrl->setExposure(static_cast<int>(value));
                return Status::Ok();
            }
        } else if (option == Option::AutoExposure) {
            if (auto* ctrl = cam_->as<IExposureControl>()) {
                ctrl->setAutoExposure(value != 0.0f);
                return Status::Ok();
            }
        } else if (option == Option::WhiteBalance) {
            if (auto* ctrl = cam_->as<IWhiteBalanceControl>()) {
                ctrl->setWhiteBalance(static_cast<int>(value));
                return Status::Ok();
            }
        } else if (option == Option::AutoWhiteBalance) {
            if (auto* ctrl = cam_->as<IWhiteBalanceControl>()) {
                ctrl->setAutoWhiteBalance(value != 0.0f);
                return Status::Ok();
            }
        }
        return Status::Error(StatusCode::NotSupported, "Option is not supported by sensor");
    }

    Result<OptionRange> getOptionRange(Option option) const override {
        if (option == Option::Exposure) {
            if (auto* ctrl = cam_->as<IExposureControl>()) {
                ControlRange range;
                if (ctrl->getExposureRange(range)) {
                    return OptionRange{static_cast<float>(range.min), static_cast<float>(range.max),
                                       static_cast<float>(range.step), static_cast<float>(range.def)};
                }
            }
        } else if (option == Option::WhiteBalance) {
            if (auto* ctrl = cam_->as<IWhiteBalanceControl>()) {
                ControlRange range;
                if (ctrl->getWhiteBalanceRange(range)) {
                    return OptionRange{static_cast<float>(range.min), static_cast<float>(range.max),
                                       static_cast<float>(range.step), static_cast<float>(range.def)};
                }
            }
        }
        return Status::Error(StatusCode::NotSupported, "Option range is not supported by sensor");
    }

    std::shared_ptr<IDepthCamera> getRawCamera() const { return cam_; }

private:
    static constexpr int kStallThreshold = 20;
    mutable std::mutex status_mutex_;
    Status             stream_status_ = Status::Ok();
    ErrorCallback      error_cb_;
    SensorType                          type_;
    std::string                         name_;
    std::shared_ptr<IDepthCamera>       cam_;
    bool                                is_open_{false};
    std::atomic<bool>                   is_streaming_{false};
    StreamProfile                       active_profile_;
    std::function<void(StreamFrame)>    callback_;
    std::shared_ptr<CameraHub>          hub_;
    int                                 sensor_id_{static_cast<int>(type_)};
    uint64_t                            frame_seq_{0};
};

// Generic concrete Device implementation
class GenericDevice : public Device {
public:
    GenericDevice(DeviceInfo info, std::shared_ptr<IDepthCamera> cam)
        : info_(std::move(info)), cam_(std::move(cam)) {
        auto hub = std::make_shared<CameraHub>(cam_);
        color_sensor_ = std::make_shared<DepthCamSensor>(SensorType::Color, "Color Sensor", cam_, hub);
        depth_sensor_ = std::make_shared<DepthCamSensor>(SensorType::Depth, "Depth Sensor", cam_, hub);
    }

    DeviceInfo getInfo() const override { return info_; }

    std::vector<std::shared_ptr<Sensor>> getSensors() const override {
        return {color_sensor_, depth_sensor_};
    }

    std::shared_ptr<Sensor> getSensor(SensorType type) const override {
        if (type == SensorType::Color) return color_sensor_;
        if (type == SensorType::Depth) return depth_sensor_;
        return nullptr;
    }

    Status hardwareReset() override {
        if (cam_) {
            cam_->close();
            return Status::Ok();
        }
        return Status::Error(StatusCode::DeviceNotFound, "No device attached to reset");
    }

    std::shared_ptr<IDepthCamera> getRawCamera() const { return cam_; }

private:
    DeviceInfo                    info_;
    std::shared_ptr<IDepthCamera> cam_;
    std::shared_ptr<Sensor>       color_sensor_;
    std::shared_ptr<Sensor>       depth_sensor_;
};

std::shared_ptr<Device> createDeviceFromCamera(const DeviceInfo& info, std::shared_ptr<IDepthCamera> cam) {
    if (!cam) return nullptr;
    return std::make_shared<GenericDevice>(info, std::move(cam));
}

std::shared_ptr<Device> createDeviceFromInfo(const DeviceInfo& info) {
    std::string backend = "cnd_usb";
    if (info.connection_type.find("GMSL") != std::string::npos) {
        backend = "cns_gmsl";
    }

    auto cam = createDepthCamera(backend);
    if (!cam) {
        return nullptr;
    }
    return std::make_shared<GenericDevice>(info, std::move(cam));
}

} // namespace cndcam
