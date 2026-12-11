// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/istereo_raw_source.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "nexell/swisp/session.hpp"
#if defined(__linux__)
#include "tegra/tegra_eye_capture.hpp"
#endif
#include <opencv2/videoio.hpp>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace cndcam {

// The CNS GMSL stereo pair: the two V4L2 captures, the
// pairing, and the sensors. The pictures and the 3A loops are the Nexell SW
// ISP's (nexell::swisp::IspSession, libnexell_swisp): each matched pair goes
// to the session with the sensor state it was shot at, and the session's
// exposure and white balance loops write the sensors back through this
// source (SensorBridge). Native timestamp pairing on Linux, with an OpenCV
// fallback for a source the native path cannot open.
class CnsGmslAdapter final : public IStereoRawSource,
                             public IStereoSensorModes,
                             public IStereoSensorControl,
                             public IStereoHostFrames,
                             public IStereoRawPlanes,
                             public IMemoryReport,
                             public IStereoStreamInfo,
                             public IStereoIspControl,
                             public IStereoBoardTemperature,
                             public ISensorExposureControl {
public:
    explicit CnsGmslAdapter(DeviceModel model = DeviceModel::CNS100);
    ~CnsGmslAdapter() override;
    CnsGmslAdapter(const CnsGmslAdapter&) = delete;
    CnsGmslAdapter& operator=(const CnsGmslAdapter&) = delete;

    // The ISP settings as the module profile ships them, for `model`: the
    // SW ISP's defaultConfig() of `module_profile` (empty: the one installed
    // with the SW ISP) and the usage profile, with the overrides file
    // (/var/lib/nexell_swisp/overrides.yaml) over them when it is there.
    // defaultStereoOpenParams(DeviceFamily::CNS) asks with no model: CNS100.
    static StereoOpenParams shippedOpenParams(DeviceModel model = DeviceModel::CNS100,
                                              const std::string& module_profile = std::string(),
                                              const std::string& usage_profile = std::string());
    StereoOpenParams defaultOpenParams() const override { return shippedOpenParams(model_); }
    StereoOpenParams defaultOpenParamsFor(const std::string& module_profile,
                                          const std::string& usage_profile = std::string()) const override {
        return shippedOpenParams(model_, module_profile, usage_profile);
    }

    bool             open(const StereoOpenParams& params) override;
    void             close() override;
    bool             isOpen() const override;
    bool             grab(StereoFrame& out) override;
    StereoIntrinsics intrinsics() const override { return intr_; }
    Status           lastStatus() const override { return last_status_; }
    void*            queryCapability(std::string_view id) override {
        if (id == IStereoSensorModes::kId) return static_cast<IStereoSensorModes*>(this);
        if (id == IStereoSensorControl::kId && hasSensorControls())
            return static_cast<IStereoSensorControl*>(this);
        if (id == IStereoHostFrames::kId) return static_cast<IStereoHostFrames*>(this);
        if (id == IStereoRawPlanes::kId) return static_cast<IStereoRawPlanes*>(this);
        if (id == IMemoryReport::kId) return static_cast<IMemoryReport*>(this);
        if (id == IStereoStreamInfo::kId) return static_cast<IStereoStreamInfo*>(this);
        if (id == IStereoIspControl::kId && hasIspControl())
            return static_cast<IStereoIspControl*>(this);
        if (id == ISensorExposureControl::kId && hasSensorControls())
            return static_cast<ISensorExposureControl*>(this);
        if (id == IStereoBoardTemperature::kId && board_temp_sensor_.load() >= 0)
            return static_cast<IStereoBoardTemperature*>(this);
        return nullptr;
    }

    // --- IStereoSensorModes, IMemoryReport, IStereoStreamInfo ---
    std::vector<StereoSensorMode> sensorModes() const override;
    int currentSensorMode() const override { return sensor_mode_; }
    std::vector<MemoryItem> memoryUsage() const override;
    // The left capture's: both eyes are opened with the same size and format.
    // Only the native path has the captures to ask.
    bool streamInfo(StereoStreamInfo& info) const override;

    // --- IStereoSensorControl: driver units, [left] the left device ---
    bool getLeftExposure(int& value) override;
    bool getRightExposure(int& value) override;
    bool getLeftGain(int& value) override;
    bool getRightGain(int& value) override;
    bool getExposureRange(ControlRange& range) override;
    bool getGainRange(ControlRange& range) override;
    void setLeftExposure(int value) override;
    void setRightExposure(int value) override;
    void setLeftGain(int value) override;
    void setRightGain(int value) override;
    bool getAutoExposure(bool& on) override;
    void setAutoExposure(bool on) override;
    bool getAutoWhiteBalance(bool& on) override;
    void setAutoWhiteBalance(bool on) override;

    // --- IStereoHostFrames, IStereoRawPlanes, IStereoIspControl ---
    void setHostFrames(bool on) override;
    bool hostFrames() const override { return host_frames_; }
    void setWantRaw(bool on) override;
    bool wantRaw() const override { return want_raw_; }
    IspConfig ispConfig() const override;
    IspApplyResult setIspConfig(const IspConfig& config) override;

    // --- IStereoBoardTemperature: the node open() found the sensor on ---
    Result<double> boardTemperature() override;

    // --- ISensorExposureControl: sensor 0 the left device, 1 the right ---
    int sensorCount() override;
    bool readSensorExposure(int index, SensorExposure& out) override;
    bool getSensorGainRange(int index, double& min, double& max) override;
    bool setSensorGain(int index, double gain) override;
    bool getAnalogGainRange(int index, double& min, double& max) override;
    bool setAnalogGain(int index, double gain) override;
    bool getDigitalGainRange(int index, double& min, double& max) override;
    bool setDigitalGain(int index, double gain) override;

private:
    Status last_status_ = Status::Ok();
    // Why the capture threads stopped, when they did on an error grab() can
    // name (the SW ISP refusing a frame); under capture_mutex_.
    Status stream_failure_ = Status::Ok();
    Status streamFailure();
    // The session's way to the sensors: its loops read and write them here,
    // on their own thread. Sensor 0 is the left device, before any swap.
    class SensorBridge final : public nexell::swisp::SensorControl {
    public:
        explicit SensorBridge(CnsGmslAdapter& owner) : owner_(owner) {}
        bool exposureRange(int sensor, int& min_us, int& max_us) override;
        bool gainRange(int sensor, int& min, int& max) override;
        bool exposure(int sensor, int& us) override;
        bool gain(int sensor, int& value) override;
        bool balance(int sensor, int& red, int& blue) override;
        bool setExposure(int sensor, int us) override;
        bool setGain(int sensor, int value) override;
        bool setBalance(int sensor, int red, int blue) override;
        void prepareGainWrites(int sensor) override;

    private:
        CnsGmslAdapter& owner_;
    };

    // The runtime ISP config needs the session and the threads that take it
    // on a frame boundary.
    bool hasIspControl() const;
    // Gain and exposure are driver controls, so only the native V4L2 path can
    // reach them; the OpenCV fallback has no way to touch a driver-private id.
    bool hasSensorControls() const;
    // Whether the session's exposure loop runs.
    bool autoExposureOn();
#if defined(__linux__)
    // The capture behind sensor `index`, null when absent.
    TegraEyeCapture* sensorCapture(int index) const;
    // Hand gain to the subdev's manual controls, seeded with the split the
    // driver is running so the part not being set stays where it was.
    bool enterManualGain(TegraEyeCapture& dev);
    // Back to the total (autogain on), the manual controls reset to x1 first.
    bool leaveManualGain(TegraEyeCapture& dev);
    // The manual controls to x1, when they are not already.
    bool resetManualGain(TegraEyeCapture& dev);
#endif

    // Whether V4L2 settled on the geometry the sensor mode reads out. False
    // means the VI would write short rows from a wider sensor, so the caller
    // must not stream.
    bool geometryMatches();

    bool openImpl(const StereoOpenParams& params);
    bool grabImpl(StereoFrame& out);
    bool openCapture(cv::VideoCapture& cap, const std::string& source, int width, int height);
    void captureLoop();
#if defined(__linux__)
    // The native path runs as three stages, each on its own thread, and the
    // session's loops on a fourth:
    //
    //   captureDequeueLoop(eye) x2  wait on the device, hold the buffer
    //   pairingLoop()               match the two by timestamp, drop the rest
    //   ispLoop()                   the matched pair through the session
    //
    // Pairing comes BEFORE the ISP because it only needs timestamps, which the
    // V4L2 buffer carries at dequeue. A frame the pairing drops then costs no
    // conversion at all.
    //
    // The buffer is held, not copied, from dequeue until the ISP is done with
    // it: the GPU reads the dma_buf in place. Two rules follow, and breaking
    // either is silent. A buffer must not be requeued before the convert that
    // reads it has finished, or the VI writes the next frame into memory CUDA
    // is still reading; and no more than TegraEyeCapture::maxHeld() may be
    // out at once, or the driver has none left to fill.
    void captureDequeueLoop(int eye);
    // Give every buffer the stages still hold back to the driver.
    void releaseHeldBuffers();
    void pairingLoop();
    void ispLoop();
#endif

    // Gain as read back this frame, in device order (before swap_lr_).
    int gain_left_ = -1;
    int gain_right_ = -1;

#if defined(__linux__)
    // capture -> pairing. One held buffer per eye, overwritten: pairing wants
    // the newest from each, and an older one would only pair with a stale
    // partner. Overwriting means releasing what was there, which is why this
    // side owns a release path of its own.
    std::thread dequeue_threads_[2];
    std::mutex held_mutex_;
    std::condition_variable held_cv_;
    TegraV4l2Held held_[2];
    uint64_t held_seq_[2] = {0, 0};
    bool held_failed_[2] = {false, false};

    // pairing -> ISP. The matched pair, and the frames the pairing dropped to
    // reach it so the exposure loop can count them.
    std::thread pairing_thread_;
    std::mutex isp_mutex_;
    std::condition_variable isp_cv_;
    TegraV4l2Held isp_pair_[2];
    int  isp_pair_dropped_ = 0;
    bool isp_pair_ready_ = false;
    bool isp_stop_ = false;
    std::thread isp_thread_;
#endif

    cv::VideoCapture left_cap_;
    cv::VideoCapture right_cap_;
#if defined(__linux__)
    std::unique_ptr<TegraEyeCapture> native_left_;
    std::unique_ptr<TegraEyeCapture> native_right_;
#endif
    // The capture with the board's temperature sensor, as sensorCapture()
    // numbers them: 0 the left device, 1 the right, -1 none (an ES board, the
    // OpenCV fallback) or closed.
    std::atomic<int> board_temp_sensor_{-1};
    // The Nexell SW ISP behind the native captures; null on the OpenCV
    // fallback and for YUV input, which the CPU converts.
    SensorBridge bridge_{*this};
    std::unique_ptr<nexell::swisp::IspSession> session_;
    bool             native_capture_ = false;
    // Whether grab() fills StereoFrame::left/right. Off only when the consumer
    // has said it reads the device view alone; the session then skips the
    // download. Survives a reopen through open(), which re-applies it.
    std::atomic<bool> host_frames_{true};
    // The model this source was created for; its defaults carry it.
    DeviceModel      model_ = DeviceModel::CNS100;
    PixelFormat      preferred_format_ = PixelFormat::BGR8;
    int              sensor_mode_ = -1;
    // Range the driver reports for its sensor_mode control. Empty (max < min)
    // on anything that has no such control, which is how the mode list stays
    // hidden for a plain UVC camera.
    int              sensor_mode_min_ = 0;
    int              sensor_mode_max_ = -1;
    // The modes open() chose from: the driver's own list when it gives one,
    // with the profile's measured windows, else the profile's.
    std::vector<StereoSensorMode> modes_;
    bool             swap_lr_ = false;
    int              width_ = 640;
    int              height_ = 480;
    double           capture_fps_ = 0.0;
    uint64_t         seq_ = 0;
    StereoIntrinsics intr_{};

    bool async_capture_ = false;
    std::atomic<bool> capture_running_{false};
    bool capture_failed_ = false;
    uint64_t captured_seq_ = 0;
    uint64_t consumed_seq_ = 0;
    // Device pointers for the frame in latest_left_/right_, when the capture
    // ran on the GPU. Null on the CPU path, which is how grab() decides
    // whether to publish a CUDA view at all.
    const void* latest_cuda_left_ = nullptr;
    const void* latest_cuda_right_ = nullptr;
    size_t      latest_cuda_pitch_ = 0;
    cv::Mat latest_left_;
    cv::Mat latest_right_;
    // Keeps the session's host planes alive while latest_left_/right_ view
    // them.
    std::shared_ptr<const void> latest_holder_;
    // The CFA planes beside them, when want_raw_ asked. Same pairing, same
    // lock, same sequence counter.
    cv::Mat latest_raw_left_;
    cv::Mat latest_raw_right_;
    PixelFormat latest_raw_left_format_ = PixelFormat::Unknown;
    PixelFormat latest_raw_right_format_ = PixelFormat::Unknown;
    std::atomic<bool> want_raw_{false};
    StereoCaptureMeta latest_capture_meta_;
    std::mutex capture_mutex_;
    std::condition_variable capture_cv_;
    std::thread capture_thread_;

    // The config in force when there is no session to ask (closed, or no
    // ISP on this path).
    IspConfig isp_cfg_{};

    // The sensor behind the module profile (IspSession::sensorInfo()), read
    // at open.
    nexell::swisp::SensorInfo sensor_info_{};
};

} // namespace cndcam
