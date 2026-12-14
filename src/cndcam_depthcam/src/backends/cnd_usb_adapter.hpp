// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/idepth_camera.hpp"
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/istereo_raw_source.hpp"
#include "cndcam/stereo_capabilities.hpp"

#include "esp876/esp876_depth.hpp"
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

// The eYs3D eSP876 over USB, as IDepthCamera. This is the one backend for that
// device; there is deliberately not a second adapter per transport.
//
// The eSP876 computes stereo depth on-chip and sends colour plus depth over USB.
// From the host it is a direct-depth camera like RealSense and belongs in
// cndcam_depthcam; raw stereo computed on the host belongs in cndcam_calcdepth,
// which is what CndUsbStereoSource at the bottom of this header feeds.
//
// The transport is XU/V4L2: the kernel's uvcvideo driver plus the device's UVC
// Extension Unit (see esp876/esp876_xu.hpp). No vendor SDK, no libusb, no
// custom driver. Windows uses Media Foundation and KS for the same protocol.
//
// What it offers:
// Native Windows uses standard UVC exposure/WB/power-line controls on the
// same Media Foundation device; getters determine which controls are offered.
//
//   XU     ICaptureModeControl      modes enumerated from the device
//          IDepthModeControl        the older form of the same choice
//          IExposureControl         exposure_auto / exposure_absolute
//          IWhiteBalanceControl     white_balance_automatic / _temperature
//          IDepthDeviceControl      power_line_frequency
//          IHardwarePostProcessControl  the chip's post-process block, on top of
//                                   the vendor depth-quality settings
//          ISparseModeControl       the chip's sparse mode, on top of those too,
//                                   when the layout module knows it
//          IDeviceInfo              firmware build, from the module's string table
//          IDeviceTemperature       the module's board temperature sensor
//      The camera controls here are plain V4L2 -- VIDIOC_QUERYCTRL, G_CTRL,
//      S_CTRL on the node -- and only the depth-format register and the flash
//      go through the Extension Unit. So what a module offers is whatever it
//      answers QUERYCTRL for, and that differs between products: a G100+ has
//      exactly the four above, while a CND100 adds automatic and manual white
//      balance. The list is read from the device, never assumed.
//
//      Verified on hardware, including an exposure write round-trip (auto off,
//      100/250/40 set and read back exactly, auto restored). Neither module
//      exposes gain, brightness, contrast, saturation, sharpness, gamma or hue,
//      so none of them is part of the interface.
//
//      A CND answers six controls and a G100+ four; white balance is the
//      difference, and it is declared unconditionally because QUERYCTRL is what
//      decides. Measured on a CND100, identical on both link rates:
//        white_balance_automatic     bool,  default 1
//        white_balance_temperature   2800-6500 K, step 1, default 4500
//        power_line_frequency        0 off / 1 50Hz / 2 60Hz
//        auto_exposure               1 manual / 3 aperture priority
//        exposure_time_absolute      1..INT_MAX  (see the caveats below)
//        exposure_dynamic_framerate  bool,  default 0   -- not bridged, no interface
//
//      TWO KNOWN DEFECTS in what is bridged, both about units and limits
//      rather than reachability:
//        exposure_time_absolute is UVC's 100 us unit, passed through raw, while
//          the viewer's field is named _us and a RealSense really does report
//          microseconds -- so one label spans two scales and a CND's number is
//          100x off in meaning.
//        its range comes back 1..INT_MAX because the driver does not constrain
//          it. The real ceiling is the frame interval, so a slider built on the
//          reported range is useless.
class CndUsbAdapter final : public IDepthCamera,
                          public IExposureControl,
                          public IWhiteBalanceControl,
                          public IDepthDeviceControl,
                          public ICaptureModeControl,
                          public IDepthModeControl,
                          public IHardwarePostProcessControl,
                          public ISparseModeControl,
                          public ISensorExposureControl,
                          public IStereoStreamInfo,
                          public IDeviceInfo,
                          public IDeviceTemperature,
                          public IThermalDepthCompensation,
                          public IChipRectification,
                          public IChipCorrectionStore {
public:
    CndUsbAdapter();
    ~CndUsbAdapter() override;
    CndUsbAdapter(const CndUsbAdapter&) = delete;
    CndUsbAdapter& operator=(const CndUsbAdapter&) = delete;

    // --- IDepthCamera common operations ---
    bool       open(const OpenParams& params) override;
    void       close() override;
    bool       isOpen() const override;
    bool       grab(Frame& out) override;
    Intrinsics intrinsics() const override;
    Status     lastStatus() const override { return last_status_; }

    void* queryCapability(std::string_view id) override;

    // --- IExposureControl ---
    bool getAutoExposure(bool& enabled) override;
    bool getExposure(int& value) override;
    bool getExposureRange(ControlRange& range) override;
    void setAutoExposure(bool enabled) override;
    void setExposure(int value) override;
    bool exposureTracksAuto() override;
    bool whiteBalanceTracksAuto() override;

    // --- IWhiteBalanceControl ---
    bool getAutoWhiteBalance(bool& enabled) override;
    bool getWhiteBalance(int& value) override;
    bool getWhiteBalanceRange(ControlRange& range) override;
    void setAutoWhiteBalance(bool enabled) override;
    void setWhiteBalance(int value) override;

    // --- IDepthDeviceControl ---
    bool getPowerLineFrequency(int& value) override;
    void setPowerLineFrequency(int value) override;

    // --- ICaptureModeControl (XU transport only) ---
    bool listCaptureModes(std::vector<CaptureModeInfo>& out) override;
    bool getCaptureMode(int& id) override;
    bool setCaptureMode(int id) override;

    // --- IDepthModeControl, superseded; forwards to the above ---
    bool listDepthModes(std::vector<DepthModeInfo>& out) override;
    bool getDepthMode(int& id) override;
    bool setDepthMode(int id) override;

    // --- IHardwarePostProcessControl (XU transport only) ---
    bool getHardwarePostProcess(bool& enabled) override;
    void setHardwarePostProcess(bool enabled) override;

    // --- ISparseModeControl (XU transport, with a layout that knows it) ---
    bool listSparseParams(std::vector<SparseParamInfo>& out) override;
    bool getSparseMode(bool& enabled) override;
    bool setSparseMode(bool enabled) override;
    bool getSparseParam(SparseParam id, int& value) override;
    bool setSparseParam(SparseParam id, int value) override;
    bool resetSparseDefaults(std::vector<int>& values) override;

    // --- ISensorExposureControl (XU transport only) ---
    int  sensorCount() override;
    bool readSensorExposure(int index, SensorExposure& out) override;
    bool getSensorGainRange(int index, double& min, double& max) override;
    bool setSensorGain(int index, double gain) override;
    bool getAnalogGainRange(int index, double& min, double& max) override;
    bool setAnalogGain(int index, double gain) override;
    bool getDigitalGainRange(int index, double& min, double& max) override;
    bool setDigitalGain(int index, double gain) override;
    bool getSensorExposureRange(int index, double& min_ms, double& max_ms) override;
    bool setSensorExposure(int index, double ms) override;
#if defined(__linux__) || defined(_WIN32)
    // True only when the module's AE is known to be off.
    bool moduleAeOff();
    // The rate the sensors run at, which turns their lines into time.
    int sensorFps();
#endif

    // --- IStereoStreamInfo: the colour pin as negotiated (XU transport only) ---
    bool streamInfo(StereoStreamInfo& info) const override;

    // --- IDeviceInfo ---
    bool getFirmwareVersion(char* buf, std::size_t size) override;
    bool getSerialNumber(char* buf, std::size_t size) override;   // XU transport only

    // --- IDeviceTemperature (XU transport only) ---
    bool readTemperature(double& celsius) override;

    // --- IThermalDepthCompensation (XU transport only) ---
    ThermalDepthConfig getThermalCompensationConfig() const override;
    void setThermalCompensationConfig(const ThermalDepthConfig& cfg) override;
    ThermalDepthStatus getThermalCompensationStatus() const override;
    bool calibrateThermalStaticOffset(double ground_truth_m, double measured_m,
                                      double* out_dd_static_px = nullptr) override;
    bool recordThermalCalibrationPoint(double ground_truth_m, double measured_m,
                                       ThermalCalibrationPoint& out_pt) override;
    bool applyThermalTwoPointCalibration(const ThermalCalibrationPoint& p1,
                                         const ThermalCalibrationPoint& p2,
                                         std::string* why = nullptr) override;
    bool calibrateThermalTwoPoint(double t1_c, double gt1_m, double meas1_m,
                                  double t2_c, double gt2_m, double meas2_m,
                                  std::string* why = nullptr) override;
    bool saveThermalCompensationToFlash(const std::string& backup_dir = "",
                                        std::string* why = nullptr) override;
    bool eraseThermalCompensationFromFlash(const std::string& backup_dir = "",
                                         std::string* why = nullptr) override;

    // --- IChipRectification (XU transport, rectified modes) ---
    bool chipRectifyParams(StereoRectifyParams& out) override;
    bool setChipRightRotation(const double R2[9]) override;

    // --- IChipCorrectionStore (XU transport, rectified modes) ---
    bool writeChipCorrectionToModule(const CalibrationCorrection& c, const std::string& backup_dir,
                                     std::string* why) override;

private:
    Status last_status_ = Status::Ok();
    // XU/V4L2 transport state. Held behind a pointer so this header stays free
    // of <linux/videodev2.h>; null while closed.
    struct XuTransport;
    std::unique_ptr<XuTransport> xu_;

    bool       is_open_ = false;
    // Read at open, from whichever transport opened. Empty when it could not be.
    std::string firmware_version_;
    // The USB serial of the device the XU transport opened.
    std::string serial_number_;
    // What the caller passed, before resolveOpenParams() filled the blanks.
    OpenParams original_params_{};
    int        width_   = 1280;
    int        height_  = 720;
    int        fps_     = 30;
    // Consecutive dropped grabs, so transient frame misses stay quiet but a
    // camera that has genuinely stopped still reports itself.
    int        grab_fail_streak_ = 0;
    Intrinsics intr_{};

    // Bring up the XU/V4L2 transport, leaving nothing to undo on failure.
    bool openImpl(const OpenParams& params);
    bool grabImpl(Frame& out);
    bool openXu(const OpenParams& params);

};


// The same eSP876 seen as a raw stereo pair, for cndcam_rectify +
// cndcam_calcdepth instead of the chip's own depth engine. That is what lets
// NSDNet or SGBM run on the very camera whose hardware depth they are being
// compared against.
//
// Why this is a separate class rather than another face of CndUsbAdapter:
// IDepthCamera and IStereoRawSource both declare intrinsics() with the same
// parameters and different return types (Intrinsics vs StereoIntrinsics), and
// C++ does not allow overloading on return type. One class cannot implement
// both. It shares this backend's transport and this file, and is created from
// the same "cnd_usb" factory key through createStereoRawSource().
//
// Transport: native XU on Linux/Windows. CNDCAM_HAS_CND_USB_STEREO says
// whether this build has it.
//
// The device delivers both eyes in ONE frame, side by side: the colour pin
// negotiates 2560x720 and each half is a 1280x720 eye. Following
// CnsGmslAdapter, StereoOpenParams::width/height is therefore the PER-EYE size
// and the capture is opened at twice the width. That matches the module's own
// calibration, whose left_width/left_height are 1280x720.
//
// Which of the chip's two stereo output modes to use decides whether the
// calibration is applied once or twice:
//
//   raw (DepthMode::kColorOnlyRaw, the default)
//       Unrectified imagery straight off the sensors -- what a calibration
//       describes. The module's flash carries left_K / left_D / R / T for the
//       unrectified cameras plus the R1/R2/P1/P2/Q computed from them, so
//       cndcam_rectify applies it and the depth is metric on a known geometry
//       (rectified fx 587.413, baseline 59.856 mm). Measured 60/30/15/10 fps at
//       2560x720.
//
//   hardware-rectified (DepthMode::kColorOnlyRectified)
//       The chip rectifies before sending, and it genuinely does: the best
//       vertical alignment of the two halves sits at dy = 0, where the raw
//       pair's sits at dy = -3 to -4. It saves the remap, and it reaches 60 fps
//       at 2560x720 where the raw pair is equally fast but needs the remap.
//       Reachable with CNDCAM_CND_USB_STEREO_MODE=rectified.
//
//       Do NOT apply the rectification maps on top. Rectifying an
//       already-rectified pair is not a no-op: the maps apply the inverse of a
//       distortion the input no longer has, and that inverse survives as pure
//       warp. Feed an identity calibration instead, or none. Do still take fx
//       and the baseline from the calibration: the chip's rectified geometry IS
//       the one in P1, so this mode yields metric depth too, with an identity
//       remap and the real fx.
//
// Only the colour pin is opened, so this never contends for the depth pin and
// needs no frame-counter pairing and no ZD table.
//
// Expect the FIRST grab() after open() to block for about 3.2 seconds. Measured
// at 3176 ms for 30 fps and 3173 ms for 60 fps -- the same figure at both, so it
// is the module starting its pipeline, not bandwidth. Every frame after that
// arrives on time: 30.2 and 60.2 fps sustained at 2560x720. A benchmark that
// does not warm up will report roughly a third of the real rate, and a caller
// that treats a slow first frame as a failure will give up on a working device.
//
// One device-wide caveat shared with CndUsbAdapter: the depth-format register is
// a single register on the module, and its value PERSISTS across streaming and
// across process exit (measured for every mode we tried). Both classes write at
// open(), so using them one after another is safe. Holding both open at once is
// not: the second open silently reconfigures the first, and the hardware offers
// nothing to arbitrate with.
#if defined(__linux__) || defined(_WIN32)
#define CNDCAM_HAS_CND_USB_STEREO 1
#endif
class CndUsbStereoSource final : public IStereoRawSource,
                                 public ICaptureModeControl,
                                 public ISensorExposureControl,
                                 public IExposureControl,
                                 public IWhiteBalanceControl,
                                 public IStereoStreamInfo,
                                 public IDeviceInfo,
                                 public IDeviceTemperature {
public:
    CndUsbStereoSource();
    ~CndUsbStereoSource() override;
    CndUsbStereoSource(const CndUsbStereoSource&) = delete;
    CndUsbStereoSource& operator=(const CndUsbStereoSource&) = delete;

    // width/height are per eye; 0 means 1280x720. fps 0 means 30.
    // left_serial, when set, must appear in the device's USB serial.
    bool             open(const StereoOpenParams& params = {}) override;
    void             close() override;
    bool             isOpen() const override;
    bool             grab(StereoFrame& out) override;
    StereoIntrinsics intrinsics() const override;
    Status           lastStatus() const override { return last_status_; }
    void*            queryCapability(std::string_view id) override;

    // --- ICaptureModeControl ---
    // The same device, so the same capability, answered from this face too. The
    // list here covers the modes this face delivers -- a stereo pair, with or
    // without the chip's own rectification -- and marks them
    // Face::kStereoSource so a caller offering every mode of the device in one
    // list knows which interface to open a given choice through.
    bool listCaptureModes(std::vector<CaptureModeInfo>& out) override;
    bool getCaptureMode(int& id) override;
    bool setCaptureMode(int id) override;

    // --- ISensorExposureControl ---
    int  sensorCount() override;
    bool readSensorExposure(int index, SensorExposure& out) override;
    bool getSensorGainRange(int index, double& min, double& max) override;
    bool setSensorGain(int index, double gain) override;
    bool getAnalogGainRange(int index, double& min, double& max) override;
    bool setAnalogGain(int index, double gain) override;
    bool getDigitalGainRange(int index, double& min, double& max) override;
    bool setDigitalGain(int index, double gain) override;
    bool getSensorExposureRange(int index, double& min_ms, double& max_ms) override;
    bool setSensorExposure(int index, double ms) override;

    // --- IExposureControl / IWhiteBalanceControl: the module's AE and AWB, the
    // same UVC controls and units as CndUsbAdapter's ---
    bool getAutoExposure(bool& enabled) override;
    bool getExposure(int& value) override;
    bool getExposureRange(ControlRange& range) override;
    void setAutoExposure(bool enabled) override;
    void setExposure(int value) override;
    bool exposureTracksAuto() override { return false; }
    bool getAutoWhiteBalance(bool& enabled) override;
    bool getWhiteBalance(int& value) override;
    bool getWhiteBalanceRange(ControlRange& range) override;
    void setAutoWhiteBalance(bool enabled) override;
    void setWhiteBalance(int value) override;
    bool whiteBalanceTracksAuto() override { return false; }

    // --- IStereoStreamInfo: the colour pin as negotiated (XU transport only) ---
    bool streamInfo(StereoStreamInfo& info) const override;

    // --- IDeviceInfo: read at open (XU transport only) ---
    bool getFirmwareVersion(char* buf, std::size_t size) override;
    bool getSerialNumber(char* buf, std::size_t size) override;

    // --- IDeviceTemperature: the same device, so the same sensor ---
    bool readTemperature(double& celsius) override;

private:
    Status last_status_ = Status::Ok();
    // Write the output mode and bring the colour pin up. Shared by open() and
    // setCaptureMode(), because a mode switch is a restart of the stream.
    bool openImpl(const StereoOpenParams& params);
    bool grabImpl(StereoFrame& out);
    bool openWith(const StereoOpenParams& params, esp876::DepthMode mode);

    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace cndcam
