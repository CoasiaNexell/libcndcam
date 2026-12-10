// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#undef NDEBUG   // These tests are the point; assert must stay live in Release.
// Error-path tests: a failed open()/grab() must say why, not just return false.
#include "check.hpp"
#include "cndcam/calc_depth_factory.hpp"
#include "cndcam/context.hpp"
#include "cndcam/device.hpp"
#include "cndcam/decorators/align_decorator.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/logging.hpp"
#include "cndcam/pipeline.hpp"
#include "cndcam/stereo_pipeline.hpp"
#include <cassert>
#include <atomic>
#include <cstdint>
#include <memory>
#include <chrono>
#include <iostream>
#include <vector>
#include <thread>

#define CHECK_(c) do { if (!(c)) { std::cerr << "CHECK failed: " #c " line " << __LINE__ << "\n"; std::abort(); } } while (0)

using namespace cndcam;

namespace {

// A camera that always fails and says so through lastStatus().
class FailingCamera final : public IDepthCamera {
public:
    bool       open(const OpenParams&) override { st_ = Status::Error(StatusCode::PermissionDenied, "no access", 13); return false; }
    void       close() override {}
    bool       isOpen() const override { return false; }
    bool       grab(Frame&) override { st_ = Status::Error(StatusCode::Disconnected, "unplugged"); return false; }
    Intrinsics intrinsics() const override { return {}; }
    void*      queryCapability(std::string_view) override { return nullptr; }
    Status     lastStatus() const override { return st_; }
private:
    Status st_;
};

void testErrnoMapping() {
    assert(codeFromErrno(EACCES) == StatusCode::PermissionDenied);
    assert(codeFromErrno(EBUSY) == StatusCode::DeviceBusy);
    assert(codeFromErrno(ENOENT) == StatusCode::DeviceNotFound);
    assert(codeFromErrno(ENODEV) == StatusCode::DeviceNotFound);
    assert(codeFromErrno(ETIMEDOUT) == StatusCode::Timeout);
    assert(codeFromErrno(EIO) == StatusCode::Disconnected);
}

void testTakeFailure() {
    beginOperation();
    // Nothing recorded: falls back to the last warning, then to the given code.
    assert(takeFailure(StatusCode::Timeout).code() == StatusCode::Timeout);
    setLogCallback([](LogLevel, const char*, const char*) {});
    CNDCAM_LOG_WARN("t", "the reason");
    Status s = takeFailure(StatusCode::BackendError);
    assert(s.code() == StatusCode::BackendError && s.message() == "the reason");
    // A recorded status wins over the fallback.
    CNDCAM_MAKE_ERRNO(EACCES, "t", "denied");
    assert(takeFailure(StatusCode::BackendError).code() == StatusCode::PermissionDenied);
    beginOperation();
    assert(getLastStatus().ok());
    setLogCallback(nullptr);
}

void testDecoratorForwardsStatus() {
    auto inner = std::make_shared<FailingCamera>();
    AlignDecorator dec(inner);
    assert(!dec.open({}));
    assert(dec.lastStatus().code() == StatusCode::PermissionDenied);
    assert(dec.lastStatus().systemCode() == 13);
    Frame f;
    assert(!dec.grab(f));
    assert(dec.lastStatus().code() == StatusCode::Disconnected);
    // The camera underneath fails on its own as well.
    assert(inner->open({}) == false);
}

void testImagePairMissingFile() {
    auto src = createStereoRawSource("image_pair");
    assert(src);
    StereoOpenParams p;
    p.left_serial = "/nonexistent/left.png";
    p.right_serial = "/nonexistent/right.png";
    assert(!src->open(p));
    const Status s = src->lastStatus();
    assert(!s.ok());
    assert(!s.message().empty());
    std::cout << "image_pair: " << s.toString() << "\n";
}

// Sources that used to say nothing when they failed: each must name the cause.
void testStereoSourcesExplainFailure() {
    setLogCallback([](LogLevel, const char*, const char*) {});
    StereoFrame frame;

    auto synthetic = createStereoRawSource("synthetic");
    CHECK_(synthetic);
    CHECK_(!synthetic->grab(frame));                              // Not open yet.
    CHECK_(synthetic->lastStatus().code() == StatusCode::Disconnected);
    CHECK_(synthetic->openDevice(StereoOpenParams{}).ok());
    CHECK_(synthetic->grabFrame(frame).ok());
    CHECK_(synthetic->lastStatus().ok());

    setLogCallback(nullptr);
}

// A backend with no CUDA input says so, instead of a bare false from calcCuda().
void testCalcCudaExplainsFailure() {
    auto engine = createCalcDepth("sgbm");
    CHECK_(engine);
    CudaImageBuffer l, r;
    Frame out;
    const Status st = engine->calcCudaFrame(l, r, out);
    CHECK_(!st.ok());
    CHECK_(st.code() == StatusCode::NotSupported);
    CHECK_(!st.message().empty());
}

// The contract: whatever a backend does or does not implement, a failed open
// or grab is never reported as Ok by the Status entry points.
class SilentCamera final : public IDepthCamera {   // Fails, implements no lastStatus().
public:
    bool       open(const OpenParams&) override { return false; }
    void       close() override {}
    bool       isOpen() const override { return false; }
    bool       grab(Frame&) override { return false; }
    Intrinsics intrinsics() const override { return {}; }
    void*      queryCapability(std::string_view) override { return nullptr; }
};

void testFailureIsNeverOk() {
    SilentCamera cam;
    CHECK_(!cam.openDevice({}).ok());
    Frame f;
    CHECK_(!cam.grabFrame(f).ok());
    FailingCamera failing;
    CHECK_(failing.openDevice({}).code() == StatusCode::PermissionDenied);
    CHECK_(failing.grabFrame(f).code() == StatusCode::Disconnected);

    auto src = createStereoRawSource("image_pair");
    StereoOpenParams p;
    p.left_serial = "/nonexistent/l.png";
    p.right_serial = "/nonexistent/r.png";
    CHECK_(!src->openDevice(p).ok());
    StereoFrame sf;
    CHECK_(!src->grabFrame(sf).ok());          // Never opened.

    StereoPipeline pipe;
    Frame out;
    const Status gs = pipe.grabWithStatus(out);   // No source set.
    CHECK_(gs.code() == StatusCode::InvalidParam);
    CHECK_(!pipe.lastStatus().ok());
}

// Factories: a name or product they do not know gives nullptr, never a guess.
void testFactoryNames() {
    setLogCallback([](LogLevel, const char*, const char*) {});
    CHECK_(createDepthCamera("cnd100") != nullptr);
    CHECK_(createDepthCamera("no_such_camera") == nullptr);
    CHECK_(createDepthCamera("") == nullptr);
    CHECK_(createStereoRawSource("synthetic") != nullptr);
    CHECK_(createStereoRawSource("no_such_source") == nullptr);
    CHECK_(createStereoRawSource("") == nullptr);
    // A CNS is not a depth camera and a CND is not a raw stereo source.
    CHECK_(createDepthCamera(DeviceFamily::CNS) == nullptr);
    CHECK_(createDepthCamera(DeviceModel::CNS100) == nullptr);
    CHECK_(createStereoRawSource(DeviceFamily::CND) == nullptr);
    CHECK_(createStereoRawSource(DeviceModel::CND110) == nullptr);

    CHECK_(createCalcDepth("sgbm") != nullptr);
    CHECK_(createCalcDepth("no_such_engine") == nullptr);
    CHECK_(createCalcDepth("") == nullptr);
    setLogCallback(nullptr);
}

// A source that fails without a reason, for the IStereoRawSource defaults.
class SilentSource final : public IStereoRawSource {
public:
    bool             open(const StereoOpenParams&) override { return false; }
    void             close() override {}
    bool             isOpen() const override { return false; }
    bool             grab(StereoFrame&) override { return false; }
    StereoIntrinsics intrinsics() const override { return {}; }
    void*            queryCapability(std::string_view) override { return nullptr; }
};

// The base classes' Status wrappers, when the backend gives no reason, and the
// synthetic source as the working case.
void testDefaultStatusCodes() {
    SilentCamera cam;
    Frame f;
    CHECK_(cam.openDevice({}).code() == StatusCode::BackendError);
    CHECK_(cam.grabFrame(f).code() == StatusCode::Timeout);
    SilentSource src;
    StereoFrame sf;
    CHECK_(!src.openDevice({}).ok());
    CHECK_(!src.grabFrame(sf).ok());

    auto synthetic = createStereoRawSource("synthetic");
    CHECK_(synthetic);
    StereoOpenParams p;
    p.width = 160; p.height = 120;
    CHECK_(synthetic->openDevice(p).ok());
    StereoFrame a, b;
    CHECK_(synthetic->grabFrame(a).ok());
    CHECK_(synthetic->grabFrame(b).ok());
    CHECK_(a.left.width == p.width && a.left.height == p.height);
    CHECK_(a.right.width == p.width && a.right.height == p.height);
    CHECK_(b.seq > a.seq);
    synthetic->close();
}

// A depth engine that records what it was asked and fails without a reason.
class RecordingEngine final : public ICalcDepth {
public:
    explicit RecordingEngine(int* calls, bool open_ok = true) : calls_(calls), open_ok_(open_ok) {}
    bool open(const StereoParams&) override { open_ = open_ok_; return open_; }
    void close() override { open_ = false; }
    bool isOpen() const override { return open_; }
    bool calc(const ImageBuffer&, const ImageBuffer&, Frame&) override { ++*calls_; return false; }
    Intrinsics intrinsics() const override { return {}; }
private:
    int* calls_;
    bool open_ok_;
    bool open_ = false;
};

void testCalcDepthDefaults() {
    int calls = 0;
    RecordingEngine refusing(&calls, false);
    CHECK_(refusing.openEngine({}).code() == StatusCode::BackendError);
    RecordingEngine engine(&calls);
    CHECK_(engine.openEngine({}).ok());
    CHECK_(engine.preferredInputFormat() == PixelFormat::BGR8);
    CHECK_(!engine.supportsCudaInput());
    CHECK_(engine.memoryUsage().empty());
    Frame out;
    CHECK_(engine.calcFrame({}, {}, out).code() == StatusCode::BackendError);
}

StereoRectifyParams identityRig(int w, int h) {
    StereoRectifyParams p{};
    p.left.width = w; p.left.height = h;
    p.left.fx = p.left.fy = 200.0; p.left.cx = w / 2.0; p.left.cy = h / 2.0;
    p.right = p.left;
    p.baseline_m = 0.05;
    p.R1[0] = p.R1[4] = p.R1[8] = 1.0;
    p.R2[0] = p.R2[4] = p.R2[8] = 1.0;
    p.P1[0] = p.P1[5] = 200.0; p.P1[2] = w / 2.0; p.P1[6] = h / 2.0; p.P1[10] = 1.0;
    for (int i = 0; i < 12; ++i) p.P2[i] = p.P1[i];
    p.P2[3] = -200.0 * 0.05;
    return p;
}

// StereoPipeline: an injected engine is the one used, bad input never reaches
// it, and grabbing with no source is InvalidParam.
void testStereoPipelineInputs() {
    setLogCallback([](LogLevel, const char*, const char*) {});
    const int w = 64, h = 48;
    StereoParams sp;
    sp.width = w; sp.height = h;

    StereoPipeline closed;
    Frame out;
    CHECK_(!closed.process(ImageBuffer{}, ImageBuffer{}, out));   // Never opened.


    int calls = 0;
    StereoPipeline pipe;
    CHECK_(pipe.openWithStatus(identityRig(w, h), sp, std::make_unique<RecordingEngine>(&calls)).ok());
    std::vector<std::uint8_t> pixels(static_cast<std::size_t>(w) * h * 3, 128);
    const ImageBuffer img{pixels.data(), w, h, w * 3, PixelFormat::BGR8};
    CHECK_(!pipe.process(img, img, out));
    CHECK_(calls == 1);
    CHECK_(!pipe.process(ImageBuffer{}, img, out));             // An empty eye.
    CHECK_(calls == 1);
    // Opened, but with nothing to grab from.
    CHECK_(pipe.grabWithStatus(out).code() == StatusCode::InvalidParam);
    setLogCallback(nullptr);
}

// Replacing the sink while other threads log must neither crash nor lose the
// guarantee that a message goes to exactly one sink.
void testLogCallbackRace() {
    std::atomic<bool> stop{false};
    std::atomic<long> delivered{0};
    std::vector<std::thread> loggers;
    for (int i = 0; i < 4; ++i)
        loggers.emplace_back([&] { while (!stop) CNDCAM_LOG_WARN("race", "message"); });
    for (int i = 0; i < 2000; ++i) {
        setLogCallback([&](LogLevel, const char*, const char*) { ++delivered; });
        if (i % 7 == 0) setLogCallback(nullptr);   // Default sink would print; keep it brief.
        if (i % 7 == 0) setLogCallback([&](LogLevel, const char*, const char*) { ++delivered; });
    }
    stop = true;
    for (auto& t : loggers) t.join();
    setLogCallback(nullptr);
    CHECK_(delivered > 0);
}


// --- Two sensors, one camera ---------------------------------------------------------

// Like the real USB camera: starts its streams on the first grab and cannot cope
// with two threads doing that at once or with being opened a second time.
class OneShotCamera final : public IDepthCamera {
public:
    bool open(const OpenParams&) override { ++opens; if (open_) ++reopens; open_ = true; return true; }
    void close() override { open_ = false; ++closes; }
    bool isOpen() const override { return open_; }
    bool grab(Frame& out) override {
        if (in_grab_.exchange(true)) ++overlaps;
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        out = Frame();
        static const uint8_t pixels[64] = {};
        out.color.data = pixels; out.color.width = 4; out.color.height = 4; out.color.stride = 12;
        out.depth.data = pixels; out.depth.width = 4; out.depth.height = 4; out.depth.stride = 8;
        in_grab_ = false;
        return true;
    }
    Intrinsics intrinsics() const override { return {}; }
    void* queryCapability(std::string_view) override { return nullptr; }
    std::atomic<int> opens{0}, reopens{0}, closes{0}, overlaps{0};
private:
    std::atomic<bool> open_{false}, in_grab_{false};
};

void testSensorsShareOneCamera() {
    auto cam = std::make_shared<OneShotCamera>();
    DeviceInfo info;
    auto dev = createDeviceFromCamera(info, cam);
    CHECK_(dev);
    auto color = dev->getSensor(SensorType::Color);
    auto depth = dev->getSensor(SensorType::Depth);
    CHECK_(color && depth);

    std::atomic<int> c_frames{0}, d_frames{0};
    CHECK_(color->open(color->getStreamProfiles().front()).ok());
    CHECK_(depth->open(depth->getStreamProfiles().front()).ok());
    CHECK_(cam->opens == 1);                       // Opened once, not once per sensor.
    CHECK_(color->start([&](StreamFrame) { ++c_frames; }).ok());
    CHECK_(depth->start([&](StreamFrame) { ++d_frames; }).ok());
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK_(cam->overlaps == 0);                    // One reader.
    CHECK_(c_frames > 5 && d_frames > 5);          // Both sensors get the pair.

    // One sensor stopping must not stop the other or close the camera.
    CHECK_(color->stop().ok());
    const int before = d_frames;
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    CHECK_(d_frames > before);
    CHECK_(cam->isOpen());

    color->close();
    CHECK_(cam->isOpen());                         // Depth still uses it.
    depth->close();
    CHECK_(!cam->isOpen());                        // Last user closes it.
    CHECK_(cam->reopens == 0);

    // And it can be used again afterwards.
    CHECK_(depth->open(depth->getStreamProfiles().front()).ok());
    CHECK_(cam->opens == 2);
    depth->close();
}

// Once a sensor's stop() returns, its callback must not run again even though the shared
// reader keeps going for the other sensor: the caller may free what the callback uses.
void testStoppedSensorCallbackNeverRuns() {
    auto cam = std::make_shared<OneShotCamera>();
    auto dev = createDeviceFromCamera(DeviceInfo{}, cam);
    auto color = dev->getSensor(SensorType::Color);
    auto depth = dev->getSensor(SensorType::Depth);
    CHECK_(color->open(color->getStreamProfiles().front()).ok());
    CHECK_(depth->open(depth->getStreamProfiles().front()).ok());
    CHECK_(depth->start([](StreamFrame) {}).ok());

    // The callback is slow on purpose, and stop() is called while it is inside it.
    std::atomic<int> late{0};
    for (int i = 0; i < 20; ++i) {
        auto stopped = std::make_shared<std::atomic<bool>>(false);
        auto entered = std::make_shared<std::atomic<bool>>(false);
        CHECK_(color->start([stopped, entered, &late](StreamFrame) {
            *entered = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(8));
            if (*stopped) ++late;              // Its captures would be gone by now.
        }).ok());
        while (!*entered) std::this_thread::yield();
        CHECK_(color->stop().ok());
        *stopped = true;
        std::this_thread::sleep_for(std::chrono::milliseconds(12));
    }
    CHECK_(late == 0);
    depth->close();
    color->close();
}

// --- Pipeline with injected devices -----------------------------------------------

class FakeSensor final : public Sensor {
public:
    FakeSensor(SensorType t, Status open_result = Status::Ok()) : type_(t), open_result_(std::move(open_result)) {}
    SensorType getType() const override { return type_; }
    std::string getName() const override { return "fake"; }
    std::vector<StreamProfile> getStreamProfiles() const override { return {}; }
    Status open(const StreamProfile&) override {
        if (fail_opens_ > 0) { --fail_opens_; return Status::Error(StatusCode::DeviceNotFound, "device is not there yet"); }
        if (!open_result_.ok()) return open_result_;
        open_ = true;
        return Status::Ok();
    }
    Status start(std::function<void(StreamFrame)> cb) override {
        streaming_ = true;
        frame_cb_ = std::move(cb);
        if (fail_with_.ok()) return Status::Ok();
        if (error_cb_) error_cb_(fail_with_);   // As a worker thread would on a lost device.
        return Status::Ok();
    }
    Status stop() override { streaming_ = false; return Status::Ok(); }
    void   close() override { open_ = false; streaming_ = false; }
    void   emit(uint64_t ts = 1) {   // One frame, as a worker thread would deliver it.
        static const uint8_t px[64] = {};
        ImageBuffer b; b.data = px; b.width = 4; b.height = 4; b.stride = 8;
        StreamProfile p; p.type = type_ == SensorType::Depth ? StreamType::Depth : StreamType::Color;
        if (frame_cb_) frame_cb_(StreamFrame(p, b, ts, ts));
    }
    std::function<void(StreamFrame)> frame_cb_;
    bool   isOpen() const override { return open_; }
    bool   isStreaming() const override { return streaming_; }
    bool   supportsOption(Option) const override { return false; }
    Result<float> getOption(Option) const override { return Status::Error(StatusCode::NotSupported, "x"); }
    Status setOption(Option, float) override { return Status::Error(StatusCode::NotSupported, "x"); }
    Result<OptionRange> getOptionRange(Option) const override { return Status::Error(StatusCode::NotSupported, "x"); }
    void setErrorCallback(ErrorCallback cb) override { error_cb_ = std::move(cb); }

    Status open_result_;
    std::atomic<int> fail_opens_{0};   // The next N open() calls fail.
    Status fail_with_;
    ErrorCallback error_cb_;   // Public so a test can report a stream error as a worker would.
private:
    SensorType    type_;
    bool          open_ = false, streaming_ = false;
};

class FakeDevice final : public Device {
public:
    FakeDevice(std::shared_ptr<FakeSensor> color, std::shared_ptr<FakeSensor> depth)
        : color_(std::move(color)), depth_(std::move(depth)) {}
    DeviceInfo getInfo() const override { return {}; }
    std::vector<std::shared_ptr<Sensor>> getSensors() const override {
        std::vector<std::shared_ptr<Sensor>> v;
        if (color_) v.push_back(color_);
        if (depth_) v.push_back(depth_);
        return v;
    }
    std::shared_ptr<Sensor> getSensor(SensorType t) const override {
        return t == SensorType::Color ? std::shared_ptr<Sensor>(color_)
             : t == SensorType::Depth ? std::shared_ptr<Sensor>(depth_) : nullptr;
    }
    Status hardwareReset() override { return Status::Ok(); }
private:
    std::shared_ptr<FakeSensor> color_, depth_;
};

class FakeContext final : public Context {
public:
    explicit FakeContext(std::shared_ptr<Device> d) : dev_(std::move(d)) {}
    Result<std::shared_ptr<Device>> getDevice(size_t) override { return dev_; }
    Result<std::shared_ptr<Device>> getDeviceBySerial(const std::string&) override { return dev_; }
private:
    std::shared_ptr<Device> dev_;
};

// An unplug with Config::enableAutoReconnect(): the pipeline lets go of the device, retries,
// and resumes by itself; stop() ends it at any point.
void testAutoReconnect() {
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto depth = std::make_shared<FakeSensor>(SensorType::Depth);
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, depth));
    Pipeline pipe(ctx);
    std::atomic<int> lost{0}, back{0};
    pipe.setReconnectCallback([&](const Status& st) {
        if (st.ok()) ++back;
        else if (st.code() == StatusCode::Disconnected) ++lost;
    });
    const auto emit_pair = [&](uint64_t ts) { color->emit(ts); depth->emit(ts); };
    const auto wait_for = [](auto pred) {
        for (int i = 0; i < 300 && !pred(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(10));
        return pred();
    };
    // Both sensors report one loss, as the real reader does.
    const auto unplug = [&] {
        auto c = color->error_cb_; auto d = depth->error_cb_;
        const Status gone = Status::Error(StatusCode::Disconnected, "capture device lost");
        c(gone); d(gone);
    };

    Config cfg;
    cfg.enableAutoReconnect(true, 30);
    CHECK_(pipe.start(cfg).ok());
    emit_pair(1);
    CHECK_(pipe.waitForFrames(200).ok());

    depth->fail_opens_ = 2;                       // The device is not back for the first two tries.
    unplug();
    CHECK_(wait_for([&] { return back == 1; }));
    CHECK_(lost == 1);                            // One loss, not one per sensor.
    CHECK_(pipe.isStreaming() && color->isOpen() && depth->isOpen());
    emit_pair(2);                                 // And frames flow again.
    const auto after = pipe.waitForFrames(500);
    CHECK_(after.ok() && after->getColorFrame().timestampUs() == 2);

    unplug();                                     // It can happen again.
    CHECK_(wait_for([&] { return back == 2; }));
    CHECK_(lost == 2);

    // While the device is away the caller sees a wait that times out and says why, not a
    // Disconnected it would have to handle; stop() then ends the retrying promptly.
    depth->fail_opens_ = 1000000;
    unplug();
    CHECK_(wait_for([&] { return lost == 3; }));
    const auto d0 = std::chrono::steady_clock::now();
    const auto during = pipe.waitForFrames(60);
    CHECK_(std::chrono::steady_clock::now() - d0 < std::chrono::seconds(2));   // The caller's 60 ms, not the 10 s start-up grace.
    CHECK_(!during.ok() && during.code() == StatusCode::Timeout);
    CHECK_(during.message().find("reconnecting") != std::string::npos);
    const auto t0 = std::chrono::steady_clock::now();
    CHECK_(pipe.stop().ok());
    CHECK_(std::chrono::steady_clock::now() - t0 < std::chrono::seconds(2));
    CHECK_(!pipe.isStreaming() && !color->isOpen() && !depth->isOpen());

    // Without it, a loss is handed to the caller as before.
    depth->fail_opens_ = 0;
    CHECK_(pipe.start().ok());
    auto c = color->error_cb_;
    c(Status::Error(StatusCode::Disconnected, "capture device lost"));
    CHECK_(pipe.waitForFrames(100).code() == StatusCode::Disconnected);
    CHECK_(pipe.stop().ok());
}

void testPipelineRollback() {
    // The depth sensor refuses to open after the colour sensor already did.
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto depth = std::make_shared<FakeSensor>(SensorType::Depth,
                                              Status::Error(StatusCode::DeviceBusy, "depth is busy"));
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, depth));
    Pipeline pipe(ctx);

    Status s = pipe.start();
    CHECK_(s.code() == StatusCode::DeviceBusy);
    CHECK_(s.message() == "depth is busy");
    CHECK_(!color->isOpen());                 // Rolled back, not left holding the device.
    CHECK_(!pipe.isStreaming());
    CHECK_(pipe.getDevice() == nullptr);

    // Retry works once the cause is gone.
    depth->open_result_ = Status::Ok();
    CHECK_(pipe.start().ok());
    CHECK_(pipe.isStreaming() && color->isOpen() && depth->isOpen());
    CHECK_(pipe.start().code() == StatusCode::DeviceBusy);   // Already streaming; state untouched.
    CHECK_(pipe.isStreaming() && color->isOpen());
    CHECK_(pipe.stop().ok());
    CHECK_(!color->isOpen() && !depth->isOpen());
}

void testPipelineRequestedStreams() {
    // Only a colour sensor. Defaults tolerate that; an explicit depth request does not.
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, nullptr));
    Pipeline pipe(ctx);
    CHECK_(pipe.start().ok());
    CHECK_(pipe.stop().ok());

    Config cfg;
    cfg.enableStream(StreamType::Depth, 640, 480, StreamFormat::Z16, 30);
    const Status s = pipe.start(cfg);
    CHECK_(s.code() == StatusCode::NotSupported);
    CHECK_(!color->isOpen() && !pipe.isStreaming());
}

void testPipelineReportsStreamLoss() {
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto depth = std::make_shared<FakeSensor>(SensorType::Depth);
    depth->fail_with_ = Status::Error(StatusCode::Disconnected, "unplugged");
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, depth));
    Pipeline pipe(ctx);
    CHECK_(pipe.start().ok());
    const auto r = pipe.waitForFrames(200);   // Returns the loss at once, not after the timeout.
    CHECK_(!r.ok());
    CHECK_(r.code() == StatusCode::Disconnected);
    CHECK_(pipe.stop().ok());
}

// The first frames are known to come late: a short timeout must not turn a normal
// start into a Timeout, but once frames flow the caller's timeout applies as given.
void testFirstFrameGrace() {
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, nullptr));
    Pipeline pipe(ctx);
    CHECK_(pipe.start().ok());
    std::thread late([&] { std::this_thread::sleep_for(std::chrono::milliseconds(600)); color->emit(); });
    const auto t0 = std::chrono::steady_clock::now();
    const auto first = pipe.waitForFrames(100);
    const auto waited = std::chrono::steady_clock::now() - t0;
    late.join();
    CHECK_(first.ok());
    CHECK_(waited > std::chrono::milliseconds(400));   // It really waited past 100 ms.

    const auto t1 = std::chrono::steady_clock::now();
    const auto next = pipe.waitForFrames(100);          // Nothing more is coming.
    CHECK_(!next.ok() && next.code() == StatusCode::Timeout);
    CHECK_(std::chrono::steady_clock::now() - t1 < std::chrono::seconds(2));
    CHECK_(pipe.stop().ok());
}

// One capture gives one FrameSet whose colour and depth are the same instant,
// not one per stream callback with the other stream's previous frame.
void testFrameSetsArePaired() {
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto depth = std::make_shared<FakeSensor>(SensorType::Depth);
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, depth));
    Pipeline pipe(ctx);
    CHECK_(pipe.start().ok());

    for (uint64_t ts = 100; ts < 110; ++ts) {      // The sensors call back colour first, then depth.
        color->emit(ts);
        FrameSet fs;
        CHECK_(!pipe.pollForFrames(&fs));          // Half a capture is not a FrameSet.
        depth->emit(ts);
        CHECK_(pipe.pollForFrames(&fs));
        CHECK_(fs.getColorFrame().isValid() && fs.getDepthFrame().isValid());
        CHECK_(fs.getColorFrame().timestampUs() == ts && fs.getDepthFrame().timestampUs() == ts);
        CHECK_(!pipe.pollForFrames(&fs));          // And exactly one per capture.
    }
    CHECK_(pipe.stop().ok());

    // A single requested stream is delivered as it comes.
    Config only_color;
    only_color.enableStream(StreamType::Color, 4, 4, StreamFormat::BGR8, 30);
    CHECK_(pipe.start(only_color).ok());
    color->emit(7);
    FrameSet fs;
    CHECK_(pipe.pollForFrames(&fs) && fs.getColorFrame().isValid() && !fs.getDepthFrame().isValid());
    CHECK_(pipe.stop().ok());

    // A stream that never delivers must not stall the other (depth-only capture modes).
    CHECK_(pipe.start().ok());
    int sets = 0;
    for (uint64_t ts = 200; ts < 210; ++ts) { color->emit(ts); if (pipe.pollForFrames(&fs)) ++sets; }
    CHECK_(sets > 0);
    CHECK_(pipe.stop().ok());
}

// A stalled stream (Timeout) may recover, so waitForFrames() still waits out the caller's
// timeout -- a loop that retries on Timeout must not spin -- and names the stall. A lost
// device (Disconnected) ends the wait at once, as testPipelineReportsStreamLoss checks.
void testStallDoesNotSpin() {
    auto color = std::make_shared<FakeSensor>(SensorType::Color);
    auto ctx = std::make_shared<FakeContext>(std::make_shared<FakeDevice>(color, nullptr));
    Pipeline pipe(ctx);
    CHECK_(pipe.start().ok());
    color->emit(1);
    CHECK_(pipe.waitForFrames(100).ok());           // First frameset: normal.

    color->error_cb_(Status::Error(StatusCode::Timeout, "20 consecutive grab failures: no frame delivered"));
    const auto t0 = std::chrono::steady_clock::now();
    const auto r = pipe.waitForFrames(300);
    const auto waited = std::chrono::steady_clock::now() - t0;
    CHECK_(!r.ok() && r.code() == StatusCode::Timeout);
    CHECK_(waited > std::chrono::milliseconds(250));                       // It waited, not spun.
    CHECK_(r.message().find("no frame delivered") != std::string::npos);   // And says why.

    color->emit(2);                                  // Frames flowing again clears the stall.
    CHECK_(pipe.waitForFrames(100).ok());
    CHECK_(pipe.stop().ok());
}

}  // namespace

NXTEST_CASE(error_paths) {
    testAutoReconnect();
    testStoppedSensorCallbackNeverRuns();
    testCalcCudaExplainsFailure();
    testStereoSourcesExplainFailure();
    testStallDoesNotSpin();
    testFrameSetsArePaired();
    testFirstFrameGrace();
    testSensorsShareOneCamera();
    testPipelineRollback();
    testPipelineRequestedStreams();
    testPipelineReportsStreamLoss();
    testLogCallbackRace();
    testFailureIsNeverOk();
    testErrnoMapping();
    testTakeFailure();
    testDecoratorForwardsStatus();
    testImagePairMissingFile();
    testFactoryNames();
    testDefaultStatusCodes();
    testCalcDepthDefaults();
    testStereoPipelineInputs();
    std::cout << "test_error_paths: OK\n";
    return 0;
}
