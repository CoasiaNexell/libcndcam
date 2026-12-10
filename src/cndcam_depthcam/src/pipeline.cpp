// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/pipeline.hpp"
#include "cndcam/context.hpp"
#include "cndcam/device.hpp"
#include "cndcam/logging.hpp"
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace cndcam {

class Pipeline::Impl {
public:
    explicit Impl(std::shared_ptr<Context> ctx) : ctx_(std::move(ctx)) {
        if (!ctx_) {
            ctx_ = std::make_shared<Context>();
        }
    }

    ~Impl() {
        stop();
    }

    // All or nothing: when anything fails, every sensor this call opened or started is
    // closed again and the pipeline is as it was before, so start() can simply be retried.
    Status start(const Config& config) {
        std::lock_guard<std::mutex> life(lifecycle_mutex_);
        if (is_streaming_) {
            return Status::Error(StatusCode::DeviceBusy, "Pipeline is already streaming");
        }
        Status s = startImpl(config);
        if (!s.ok()) {
            rollback();
            return s;
        }
        config_ = config;
        if (config.autoReconnect()) startReconnectThread();
        return s;
    }

    // Undo a partly done start(). Does not touch a pipeline that was already streaming.
    void rollback() {
        is_streaming_ = false;
        releaseDevice();
    }

    // Close and forget the device and drop what was queued from it. Leaves is_streaming_
    // alone: a pipeline that is reconnecting is still streaming as far as its caller goes.
    void releaseDevice() {
        std::shared_ptr<Device> dev;
        {
            std::lock_guard<std::mutex> lock(dev_mutex_);
            dev = std::move(device_);
            device_.reset();
            profile_ = PipelineProfile();
        }
        if (dev) {
            for (auto& sensor : dev->getSensors()) {
                if (sensor->isStreaming()) sensor->stop();
                if (sensor->isOpen()) sensor->close();
                sensor->setErrorCallback(nullptr);
            }
        }
        std::lock_guard<std::mutex> lock(queue_mutex_);
        frame_queue_.clear();
        first_frame_seen_ = false;
        latest_color_ = StreamFrame();
        latest_depth_ = StreamFrame();
        queue_cv_.notify_all();
    }

    Status startImpl(const Config& config) {

        // 1. Resolve Device
        Result<std::shared_ptr<Device>> dev_res = Status::Ok();
        if (!config.requestedSerial().empty()) {
            dev_res = ctx_->getDeviceBySerial(config.requestedSerial());
        } else {
            dev_res = ctx_->getDevice(0);
        }

        if (!dev_res.ok()) {
            return dev_res.status();
        }
        {
            std::lock_guard<std::mutex> lock(dev_mutex_);
            device_ = dev_res.value();
        }

        // 2. Resolve requested stream profiles
        std::vector<StreamProfile> active_profiles;
        auto req_profiles = config.requestedProfiles();
        if (req_profiles.empty() || config.isAllStreamsRequested()) {
            // Default both Color and Depth
            StreamProfile color_p{StreamType::Color, StreamFormat::BGR8, 1280, 720, 30};
            StreamProfile depth_p{StreamType::Depth, StreamFormat::Z16, 1280, 720, 30};
            req_profiles.push_back(color_p);
            req_profiles.push_back(depth_p);
        }

        auto color_sensor = device_->getSensor(SensorType::Color);
        auto depth_sensor = device_->getSensor(SensorType::Depth);

        // The defaults ask for both streams, and a device with only one of them is fine.
        // A stream the caller named itself that the device cannot give is an error.
        const bool defaults = config.requestedProfiles().empty() || config.isAllStreamsRequested();
        for (const auto& req : req_profiles) {
            std::shared_ptr<Sensor> sensor;
            if (req.type == StreamType::Color) sensor = color_sensor;
            else if (req.type == StreamType::Depth) sensor = depth_sensor;
            if (!sensor) {
                if (defaults) continue;
                return Status::Error(StatusCode::NotSupported,
                                     "this device has no sensor for the requested stream type");
            }
            Status s = sensor->open(req);
            if (!s.ok()) return s;
            active_profiles.push_back(req);
        }
        if (active_profiles.empty()) {
            return Status::Error(StatusCode::NotSupported,
                                 "no requested stream is available on this device");
        }

        {
            std::lock_guard<std::mutex> lock(dev_mutex_);
            profile_ = PipelineProfile(device_, active_profiles);
        }

        // 3. Start Streaming & Frame Collection Loop
        is_streaming_ = true;
        {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            want_color_ = want_depth_ = false;
            for (const auto& p : active_profiles) {
                if (p.type == StreamType::Color) want_color_ = true;
                if (p.type == StreamType::Depth) want_depth_ = true;
            }
            unpaired_ = 0;
            latest_color_ = StreamFrame();
            latest_depth_ = StreamFrame();
            frame_queue_.clear();
            first_frame_seen_ = false;
            stream_error_ = Status::Ok();
        }
        auto_reconnect_ = config.autoReconnect();
        const int gen = ++generation_;
        auto on_error = [this, gen](const Status& st) {
            // A lost device is handled by the reconnect thread instead of being handed to
            // the caller. Both sensors report the same loss; only the first one counts.
            if (auto_reconnect_ && st.code() == StatusCode::Disconnected) {
                requestReconnect(gen, st);
                return;
            }
            std::lock_guard<std::mutex> lock(queue_mutex_);
            stream_error_ = st;
            queue_cv_.notify_all();
        };
        if (color_sensor) color_sensor->setErrorCallback(on_error);
        if (depth_sensor) depth_sensor->setErrorCallback(on_error);

        // Start sensors with callback adding to synced queue
        auto on_color_frame = [this](StreamFrame f) {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            latest_color_ = std::move(f);
            stream_error_ = Status::Ok();
            checkAndPushFrameSet();
        };

        auto on_depth_frame = [this](StreamFrame f) {
            std::lock_guard<std::mutex> lock(queue_mutex_);
            latest_depth_ = std::move(f);
            stream_error_ = Status::Ok();
            checkAndPushFrameSet();
        };

        if (color_sensor && color_sensor->isOpen()) {
            Status s = color_sensor->start(on_color_frame);
            if (!s.ok()) return s;
        }
        if (depth_sensor && depth_sensor->isOpen()) {
            Status s = depth_sensor->start(on_depth_frame);
            if (!s.ok()) return s;
        }

        return Status::Ok();
    }

    Status stop() {
        stopReconnectThread();   // Before taking the lifecycle lock: it may be inside start().
        std::lock_guard<std::mutex> life(lifecycle_mutex_);
        if (!is_streaming_) return Status::Ok();
        is_streaming_ = false;
        reconnecting_ = false;

        std::shared_ptr<Device> dev = getDevice();
        if (dev) {
            for (auto& s : dev->getSensors()) {
                if (s->isStreaming()) s->stop();
                if (s->isOpen()) s->close();
            }
        }

        queue_cv_.notify_all();
        return Status::Ok();
    }

    bool isStreaming() const { return is_streaming_; }

    Result<FrameSet> waitForFrames(unsigned int timeout_ms) {
        if (!is_streaming_) {
            return Status::Error(StatusCode::InvalidParam, "Pipeline is not streaming");
        }

        std::unique_lock<std::mutex> lock(queue_mutex_);
        // Streams start on the first grab and the first frameset is known to take
        // several seconds (CND USB: mode start-up). Until one has arrived the
        // caller's timeout is stretched to a start-up grace so a normal start is
        // not reported as a Timeout; once frames flow, timeout_ms applies as given.
        // Not while reconnecting: the device is away and the caller's timeout is what it asked for.
        if (!first_frame_seen_ && !reconnecting_ && timeout_ms < kFirstFrameGraceMs) timeout_ms = kFirstFrameGraceMs;
        bool ok = queue_cv_.wait_for(lock, std::chrono::milliseconds(timeout_ms), [this]() {
            return !is_streaming_ || !frame_queue_.empty() || streamLost();
        });

        if (!is_streaming_) {
            return Status::Error(StatusCode::Disconnected, "Pipeline stopped while waiting for frames");
        }

        // Frames already queued are still good; report the failure once they run out.
        if (frame_queue_.empty() && streamLost()) {
            return stream_error_;
        }

        if (!ok || frame_queue_.empty()) {
            std::string msg = "Timeout waiting for frames (" + std::to_string(timeout_ms) + " ms)";
            // A stalled stream was reported by the sensor; say so, but only after the
            // caller's wait, so a loop that retries on Timeout does not spin.
            if (!stream_error_.ok()) msg += "; " + stream_error_.message();
            if (reconnecting_) msg += "; the device was lost and the pipeline is reconnecting";
            return Status::Error(StatusCode::Timeout, std::move(msg));
        }

        FrameSet fs = std::move(frame_queue_.front());
        frame_queue_.pop_front();
        return fs;
    }

    bool pollForFrames(FrameSet* frames) {
        if (!is_streaming_ || !frames) return false;
        std::lock_guard<std::mutex> lock(queue_mutex_);
        if (frame_queue_.empty()) return false;

        *frames = std::move(frame_queue_.front());
        frame_queue_.pop_front();
        return true;
    }

    Result<PipelineProfile> getActiveProfile() const {
        if (!is_streaming_) {
            return Status::Error(StatusCode::InvalidParam, "Pipeline is not active");
        }
        std::lock_guard<std::mutex> lock(dev_mutex_);
        return profile_;
    }

    std::shared_ptr<Device> getDevice() const {
        std::lock_guard<std::mutex> lock(dev_mutex_);
        return device_;
    }

    void setReconnectCallback(Pipeline::ReconnectCallback cb) {
        std::lock_guard<std::mutex> lock(cb_mutex_);
        reconnect_cb_ = std::move(cb);
    }

private:
    // --- Auto-reconnect -------------------------------------------------------------
    // The sensors report a lost device from their reader thread, which cannot also close
    // and reopen them, so a thread of the pipeline's own does: it releases the dead device,
    // then retries startImpl() until the device is back or stop() is called.

    void requestReconnect(int gen, const Status& loss) {
        {
            std::lock_guard<std::mutex> lock(reconnect_mutex_);
            if (gen != generation_ || gen == handled_generation_) return;
            handled_generation_ = gen;
            loss_ = loss;
            reconnect_requested_ = true;
        }
        reconnect_cv_.notify_all();
    }

    void startReconnectThread() {
        {
            std::lock_guard<std::mutex> lock(reconnect_mutex_);
            stop_reconnect_ = false;
            reconnect_requested_ = false;
        }
        if (!reconnect_thread_.joinable()) reconnect_thread_ = std::thread([this] { reconnectLoop(); });
    }

    void stopReconnectThread() {
        {
            std::lock_guard<std::mutex> lock(reconnect_mutex_);
            stop_reconnect_ = true;
        }
        reconnect_cv_.notify_all();
        if (reconnect_thread_.joinable()) reconnect_thread_.join();
    }

    void notifyReconnect(const Status& st) {
        Pipeline::ReconnectCallback cb;
        {
            std::lock_guard<std::mutex> lock(cb_mutex_);
            cb = reconnect_cb_;
        }
        if (cb) cb(st);
    }

    // True when stop() was called during the wait.
    bool waitInterruptible(unsigned ms) {
        std::unique_lock<std::mutex> lock(reconnect_mutex_);
        return reconnect_cv_.wait_for(lock, std::chrono::milliseconds(ms), [this] { return stop_reconnect_; });
    }

    void reconnectLoop() {
        for (;;) {
            Status loss;
            {
                std::unique_lock<std::mutex> lock(reconnect_mutex_);
                reconnect_cv_.wait(lock, [this] { return stop_reconnect_ || reconnect_requested_; });
                if (stop_reconnect_) return;
                loss = loss_;
                reconnect_requested_ = false;
            }
            CNDCAM_LOG_WARN("Pipeline", "device lost (" << loss.message() << "); reconnecting");
            reconnecting_ = true;
            notifyReconnect(loss);
            {
                std::lock_guard<std::mutex> life(lifecycle_mutex_);
                releaseDevice();
            }
            for (;;) {
                if (waitInterruptible(config_.retryIntervalMs())) return;
                Status s;
                {
                    std::lock_guard<std::mutex> life(lifecycle_mutex_);
                    s = startImpl(config_);
                    if (!s.ok()) releaseDevice();
                }
                if (s.ok()) break;
                CNDCAM_LOG_DEBUG("Pipeline", "reconnect attempt failed: " << s.toString());
            }
            CNDCAM_LOG_INFO("Pipeline", "device is back; streaming resumed");
            reconnecting_ = false;
            notifyReconnect(Status::Ok());
        }
    }

    // A lost or busy device will not come back by waiting, so it ends a wait at once; a
    // stall (Timeout) might recover, so it does not. Call with queue_mutex_ held.
    bool streamLost() const {
        return stream_error_.code() == StatusCode::Disconnected ||
               stream_error_.code() == StatusCode::DeviceBusy;
    }

    // Called with queue_mutex_ held after a stream's latest frame was replaced.
    //
    // The camera returns a colour+depth pair per grab and the sensors deliver
    // its two halves one after the other, so a FrameSet is made only once both
    // halves of the same capture (same timestamp) are in. Emitting on every
    // callback gave two FrameSets per capture, one of them a new colour with the
    // previous depth. A stream that never pairs up (a depth-only capture mode)
    // would stall that rule, so after kMaxUnpaired callbacks without a match it
    // falls back to emitting whatever is available.
    void checkAndPushFrameSet() {
        const bool have_color = latest_color_.isValid();
        const bool have_depth = latest_depth_.isValid();
        bool ready;
        if (want_color_ && want_depth_) {
            if (have_color && have_depth && latest_color_.timestampUs() == latest_depth_.timestampUs()) {
                ready = true;
                unpaired_ = 0;
            } else {
                ready = ++unpaired_ > kMaxUnpaired && (have_color || have_depth);
            }
        } else {
            ready = (want_color_ && have_color) || (want_depth_ && have_depth);
        }
        if (!ready) return;

        FrameSet fs;
        if (have_color) fs.addFrame(latest_color_);
        if (have_depth) fs.addFrame(latest_depth_);

        // Limit queue size to avoid memory bloat
        if (frame_queue_.size() >= 5) {
            frame_queue_.pop_front();
        }
        frame_queue_.push_back(std::move(fs));
        first_frame_seen_ = true;
        queue_cv_.notify_one();
    }

    static constexpr unsigned int kFirstFrameGraceMs = 10000;
    static constexpr int          kMaxUnpaired = 3;

    std::shared_ptr<Context> ctx_;
    mutable std::mutex       dev_mutex_;                 // Guards device_ and profile_.
    std::shared_ptr<Device>  device_;
    PipelineProfile          profile_;
    std::atomic<bool>        is_streaming_{false};
    std::mutex               lifecycle_mutex_;           // start(), stop() and reconnect attempts.

    Config                   config_;                    // What start() was given, for reconnecting.
    bool                     auto_reconnect_ = false;
    std::atomic<bool>        reconnecting_{false};
    std::atomic<int>         generation_{0};             // Bumped by every startImpl().
    int                      handled_generation_ = 0;    // Guarded by reconnect_mutex_.
    std::mutex               reconnect_mutex_;
    std::condition_variable  reconnect_cv_;
    bool                     stop_reconnect_ = false;    // Guarded by reconnect_mutex_.
    bool                     reconnect_requested_ = false;
    Status                   loss_;
    std::thread              reconnect_thread_;
    std::mutex               cb_mutex_;
    Pipeline::ReconnectCallback reconnect_cb_;

    std::mutex               queue_mutex_;
    std::condition_variable  queue_cv_;
    std::deque<FrameSet>     frame_queue_;
    StreamFrame              latest_color_;
    StreamFrame              latest_depth_;
    Status                   stream_error_ = Status::Ok();   // Guarded by queue_mutex_.
    bool                     first_frame_seen_ = false;      // Guarded by queue_mutex_.
    bool                     want_color_ = false;            // Streams this start() opened.
    bool                     want_depth_ = false;            // Guarded by queue_mutex_.
    int                      unpaired_ = 0;                  // Callbacks since the last pair.
};

Pipeline::Pipeline() : impl_(std::make_unique<Impl>(nullptr)) {}
Pipeline::Pipeline(std::shared_ptr<Context> ctx) : impl_(std::make_unique<Impl>(std::move(ctx))) {}
Pipeline::~Pipeline() = default;

Status Pipeline::start(const Config& config) {
    return impl_->start(config);
}

Status Pipeline::stop() {
    return impl_->stop();
}

bool Pipeline::isStreaming() const {
    return impl_->isStreaming();
}

Result<FrameSet> Pipeline::waitForFrames(unsigned int timeout_ms) {
    return impl_->waitForFrames(timeout_ms);
}

void Pipeline::setReconnectCallback(ReconnectCallback cb) {
    impl_->setReconnectCallback(std::move(cb));
}

bool Pipeline::pollForFrames(FrameSet* frames) {
    return impl_->pollForFrames(frames);
}

Result<PipelineProfile> Pipeline::getActiveProfile() const {
    return impl_->getActiveProfile();
}

std::shared_ptr<Device> Pipeline::getDevice() const {
    return impl_->getDevice();
}

} // namespace cndcam
