// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/depth_capabilities.hpp"   // ControlRange
#include "cndcam/status.hpp"               // Result
#include "cndcam/types.hpp"                // MemoryItem
#include <string>
#include <string_view>
#include <vector>

namespace cndcam {

// Stereo-source sync and pairing control.
class IStereoSyncControl {
public:
    static constexpr std::string_view kId = "cndcam.StereoSyncControl";
    virtual ~IStereoSyncControl() = default;
    virtual bool getHardwareSyncEnabled(bool&) { return false; }
    virtual bool getFrameOffset(int&) { return false; }   // Signed frame offset between left/right streams.
    virtual void setHardwareSyncEnabled(bool) {}
    virtual void setFrameOffset(int) {}
};

// Per-sensor control for stereo raw sources.
//
// The two eyes are addressed separately on purpose: they are independent
// sensors, and a stereo pair whose exposures have drifted apart is exactly the
// case this exists to fix. The ranges are shared -- both eyes are the same
// part -- and come from the driver, in whatever units it uses.
class IStereoSensorControl {
public:
    static constexpr std::string_view kId = "cndcam.StereoSensorControl";
    virtual ~IStereoSensorControl() = default;
    virtual bool getLeftExposure(int&) { return false; }
    virtual bool getRightExposure(int&) { return false; }
    virtual bool getLeftGain(int&) { return false; }
    virtual bool getRightGain(int&) { return false; }
    virtual bool getExposureRange(ControlRange&) { return false; }
    virtual bool getGainRange(ControlRange&) { return false; }
    virtual void setLeftExposure(int) {}
    virtual void setRightExposure(int) {}
    virtual void setLeftGain(int) {}
    virtual void setRightGain(int) {}
    // The source's own exposure loop, when it has one. While it runs it owns
    // exposure AND gain on both eyes: a manual write to either is overwritten
    // at its next commit, and one written to a single eye leaves the pair
    // apart until then.
    //
    // setAutoExposure is a request. The source applies it between frames, and
    // may decline -- getAutoExposure reports false afterwards when it did.
    virtual bool getAutoExposure(bool&) { return false; }
    virtual void setAutoExposure(bool) {}
    // The source's own white balance loop, apart from the exposure loop: either
    // runs without the other. Off, the balance and colour matrix the loop last
    // wrote stay where they are; on again, it measures afresh from the scene.
    // A request applied between frames, like setAutoExposure, and declined
    // by a source with no calibration to run on -- getAutoWhiteBalance
    // returns false there, so a caller can tell there is nothing to toggle.
    virtual bool getAutoWhiteBalance(bool&) { return false; }
    virtual void setAutoWhiteBalance(bool) {}
};

#if CNDCAM_WITH_SWISP
// The ISP's user settings while streaming; see isp_config.hpp. Only in a build
// with the Nexell SW ISP (cndcam/build_config.hpp).
//
// Whole configs, not single fields: read the one in force, change what you
// need, hand it back. The source checks it, applies it from the next frame
// boundary -- every field on the same frame, both eyes alike -- and stamps the
// frames it applies to with the returned config_id
// (StereoCaptureMeta::isp_config_id). Fields it could not take as given come
// back in IspApplyResult::adjusted, and ispConfig() reports what it actually
// applied, not what was asked.
//
// The output format (StereoOpenParams::preferred_format) is not here: it is
// fixed at open. IStereoSensorControl's auto exposure and white balance
// switches are IspConfig::ae.enabled and awb.enabled.
class IStereoIspControl {
public:
    static constexpr std::string_view kId = "cndcam.StereoIspControl";
    virtual ~IStereoIspControl() = default;
    virtual IspConfig ispConfig() const = 0;
    virtual IspApplyResult setIspConfig(const IspConfig& config) = 0;
};
#endif

// One geometry the driver can be put into. On a Tegra VI sensor the resolution
// is chosen by the sensor_mode control rather than by VIDIOC_S_FMT, and each
// mode allows its own set of frame rates.
struct StereoSensorMode {
    int              index = -1;   // Value written to the driver's sensor_mode control.
    int              width = 0;
    int              height = 0;
    std::vector<int> fps;          // Frame rates this mode accepts, ascending.
    // Where the window sits in the sensor's binned frame, top-left corner.
    // -1 when not known. A calibration file names the window each of its modes
    // was made for, and a driver that reads elsewhere makes that calibration
    // wrong by the difference -- invisibly, a few pixels of disparity.
    int              read_x = -1;
    int              read_y = -1;
};

// Sensor-mode enumeration for stereo raw sources.
//
// Query only, on purpose: switching mode means re-running S_FMT and
// re-mapping the buffers, so it can only happen while the device is closed.
// The caller applies a choice by putting it in StereoOpenParams::sensor_mode
// (plus width/height/fps) and reopening -- there is no setter here that could
// pretend to change the mode of a running stream.
class IStereoSensorModes {
public:
    static constexpr std::string_view kId = "cndcam.StereoSensorModes";
    virtual ~IStereoSensorModes() = default;
    // Empty when the source has no fixed mode table (any resolution S_FMT
    // accepts is valid), which is the normal case outside Tegra VI.
    virtual std::vector<StereoSensorMode> sensorModes() const { return {}; }
    // Mode the source was last opened with; -1 when none was requested.
    virtual int currentSensorMode() const { return -1; }
};

// Whether the source has to put each frame in host memory.
//
// A source that captures onto the device offers both views of every frame, and
// the host copy costs a download per eye. A consumer that reads only the device
// view -- a CUDA depth engine with a CUDA viewer behind it -- can say so and
// stop paying for it, at which point StereoFrame::left and ::right come back
// empty and only cuda_left/cuda_right are filled.
//
// On by default, because an empty ImageBuffer is not what an existing caller
// expects. Turning it off is a statement about the whole consumer chain: every
// stage that could still fall back to the host pair has to be able to do
// without it.
class IStereoHostFrames {
public:
    static constexpr std::string_view kId = "cndcam.StereoHostFrames";
    virtual ~IStereoHostFrames() = default;
    virtual void setHostFrames(bool on) = 0;
    virtual bool hostFrames() const = 0;
};

// Whether the source also hands out the CFA planes beside the picture, after
// it has been opened.
//
// IspConfig::want_raw is the same switch, given at open or through
// IStereoIspControl, applied from the next frame boundary; the two are kept in
// step. That is the right answer when a consumer wants the mosaic for every
// frame. This is for the other case:
// a consumer that wants one frame's mosaic, on demand, and does not want to pay
// a copy of the mapped buffer per eye per frame -- about 4 MB each at
// 1920x1080 -- for the whole session to get it.
//
// The flag takes effect on the NEXT grab, not retroactively on the pair already
// in hand: the mosaic has to be copied out of the V4L2 mapping before that
// buffer goes back to the driver, so by the time a consumer holds a frame the
// chance to take its mosaic has passed. A caller doing a single-shot capture
// therefore turns this on, takes the frame after, and turns it off.
//
// Only a raw-Bayer source can honour it; the rest accept the call and leave
// StereoFrame::raw_left/raw_right empty.
//
// NOT thread-safe against a grab in flight. The flag is read inside the capture
// path, so set it from the thread that calls grab(), not from a UI thread while
// that thread is blocked in one.
class IStereoRawPlanes {
public:
    static constexpr std::string_view kId = "cndcam.StereoRawPlanes";
    virtual ~IStereoRawPlanes() = default;
    virtual void setWantRaw(bool on) = 0;
    virtual bool wantRaw() const = 0;
};


// What the source has allocated: its capture buffers and its ISP's, per eye.
// The buffers are allocated when the stream opens and when a stage is first
// turned on, and none per frame, so ask once frames are flowing and with the
// stages you mean to use switched on. A snapshot for logging: it is read
// without stopping the capture threads.
class IMemoryReport {
public:
    static constexpr std::string_view kId = "cndcam.MemoryReport";
    virtual ~IMemoryReport() = default;
    virtual std::vector<MemoryItem> memoryUsage() const = 0;
};

// What the stream was opened as, per eye: the size and pixel format the driver
// settled on, which is not always what was asked for. Fixed for as long as the
// stream is open, so there is nothing to measure -- for the rate the sensor
// actually delivers, take the spacing of StereoCaptureMeta's timestamps.
struct StereoStreamInfo {
    int width = 0;
    int height = 0;
    // The format as it reaches the ISP: the CFA phase -- the colour of the
    // top-left pixel and the one beside it, as the V4L2 fourcc spells it --
    // and the sample depth, e.g. "GRBG 10-bit". The fourcc itself for a
    // format that is not Bayer.
    std::string pixel_format;
};

class IStereoStreamInfo {
public:
    static constexpr std::string_view kId = "cndcam.StereoStreamInfo";
    virtual ~IStereoStreamInfo() = default;
    // False while no stream is open, or on a path that does not know -- the
    // OpenCV fallback hides the format behind its own conversion.
    virtual bool streamInfo(StereoStreamInfo& info) const = 0;
};

// The camera board's temperature sensor (CNS100, CNS101 CS boards), read from
// the sensor on each call -- the driver's camera_board_temperature control.
// A CS board has one, on one of its two nodes; an ES board has none, and its
// source does not offer this capability. Ask once the camera is open: which
// node has it is found then.
class IStereoBoardTemperature {
public:
    static constexpr std::string_view kId = "cndcam.StereoBoardTemperature";
    virtual ~IStereoBoardTemperature() = default;
    // Degrees Celsius, -55 to 125, in the sensor's 0.125 C steps -- the unit
    // IDeviceTemperature::readTemperature() gives for a CND module. On failure the status says why, with the
    // driver's errno as its system code:
    //   NotSupported  no sensor (EINVAL), or the camera is closed
    //   Disconnected  the camera link is down or the driver is going (ENODEV)
    //   IoError       the sensor did not answer three reads (EIO)
    //   BackendError  the sensor read outside -55 to 125 C (ERANGE)
    virtual Result<double> boardTemperature() = 0;
};
} // namespace cndcam
