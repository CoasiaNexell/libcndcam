// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/build_config.hpp"
#include "cndcam/depth_metrics.hpp"
#include "cndcam/image_buffer.hpp"
#if CNDCAM_WITH_SWISP
#include "cndcam/isp_config.hpp"
#endif
#include "cndcam/status.hpp"
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <string_view>

namespace cndcam {

// Product family exposed to SDK users.
enum class DeviceFamily : int {
    CND = 0,
    CNS = 1
};

// Shipping model identifiers. Use these in public selectors rather than backend names.
enum class DeviceModel : int {
    CND100 = 0,
    CND110 = 1,
    CNS100 = 2,
    CNS101 = 3
};

enum class DeviceKind : int {
    DepthCamera = 0,
    StereoSource = 1
};

enum class BackendKind : int {
    Dcam = 0,
    GmslStereo = 1,
    Synthetic = 3,
    ImagePair = 4
};

struct ProductProfile {
    DeviceModel  model = DeviceModel::CND100;
    DeviceFamily family = DeviceFamily::CND;
    DeviceKind   kind = DeviceKind::DepthCamera;
    BackendKind  backend = BackendKind::Dcam;

    int          default_width = 640;
    int          default_height = 480;
    int          default_fps = 30;

    double       baseline_m = 0.0;
    double       min_depth_m = 0.1;
    double       max_depth_m = 16.0;

    bool         default_align_to_color = true;
    // A calibration file for this model. Empty for every model: a calibration
    // belongs to one unit, so a model has none to offer -- a CND carries its
    // own in flash, a CNS module in its EEPROM, and any other is a file
    // someone names for the unit in front of them.
    const char*  calibration_profile = "";
    // A depth preset an application loads under its own for this model. Empty
    // for every model: the depth engine starts from StereoParams' defaults, and
    // a faster or filtered setting is a preset someone chooses.
    const char*  depth_preset = "";
    // The video nodes a stereo source opens when StereoOpenParams leaves
    // left_serial / right_serial empty: as the module is mounted. Empty for
    // a device that is found some other way.
    const char*  default_left_node = "";
    const char*  default_right_node = "";
};

inline std::string_view toString(DeviceKind kind) {
    switch (kind) {
    case DeviceKind::DepthCamera: return "depth_camera";
    case DeviceKind::StereoSource: return "stereo_source";
    }
    return "unknown";
}

inline std::string_view toString(BackendKind backend) {
    switch (backend) {
    case BackendKind::Dcam: return "cnd_usb";
    case BackendKind::GmslStereo: return "cns_gmsl";
    case BackendKind::Synthetic: return "synthetic";
    case BackendKind::ImagePair: return "image_pair";
    }
    return "unknown";
}

inline const ProductProfile& getProductProfile(DeviceModel model) {
    // The baseline is decoded from a CND100's own flash on 2026-10-07: 60.21 mm,
    // agreeing with its P2[0][3] and Q[3][2]. It is the one number here that
    // has been measured.
    //
    // Depth range is still an estimate. Replace it when a CND100 specification
    // or a measurement exists.
    //
    // Geometry and rate are the same 1280x720 @30 the sibling uses, and the
    // same bus-speed caveat applies: on USB 2.0 this module offers 5 fps and
    // nothing faster, so a failure to match a mode is a question about the port
    // before it is a question about the code.
    static const ProductProfile kCnd100{
        DeviceModel::CND100, DeviceFamily::CND, DeviceKind::DepthCamera, BackendKind::Dcam,
        1280, 720, 30,
        0.06021, 0.3, 10.0,
        true, "", ""
    };
    // From the specification, checked against a CND110 on 2026-10-07.
    //
    // 1280x720 @30 is a geometry at a rate both pins offer. The device also
    // advertises @60, but colour plus depth at that rate is close to the USB 3
    // ceiling -- too close to make it the default. Ask for 60 explicitly to use
    // it.
    //
    // WHAT THE RATE DEPENDS ON: the module advertises a different mode list per
    // bus speed. On USB 2.0 the same geometry is offered at 5 fps and nothing
    // faster exists, so a request for 30 matches no mode and the open fails
    // with a message about geometry rather than about the cable. If that
    // happens, check the port before the code.
    //
    // Depth range is the specification's 10~100 cm. The baseline is decoded
    // from the module's own flash -- 19.9075 mm, agreeing with its P2[0][3] and
    // Q[3][2] -- and with the specified 2 cm.
    static const ProductProfile kCnd110{
        DeviceModel::CND110, DeviceFamily::CND, DeviceKind::DepthCamera, BackendKind::Dcam,
        1280, 720, 30,
        0.0199075, 0.1, 1.0,
        true, "", ""
    };
    static const ProductProfile kCns100{
        DeviceModel::CNS100, DeviceFamily::CNS, DeviceKind::StereoSource, BackendKind::GmslStereo,
        1920, 1080, 30,
        0.06, 0.3, 10.0,
        false, "", "",
        "101", "100"
    };
    static const ProductProfile kCns101{
        DeviceModel::CNS101, DeviceFamily::CNS, DeviceKind::StereoSource, BackendKind::GmslStereo,
        1920, 1080, 30,
        0.02, 0.1, 3.0,
        false, "", "",
        "101", "100"
    };

    switch (model) {
    case DeviceModel::CND100: return kCnd100;
    case DeviceModel::CND110: return kCnd110;
    case DeviceModel::CNS100: return kCns100;
    case DeviceModel::CNS101: return kCns101;
    }
    return kCnd100;
}

inline DeviceModel defaultModelForFamily(DeviceFamily family) {
    switch (family) {
    case DeviceFamily::CND: return DeviceModel::CND100;
    case DeviceFamily::CNS: return DeviceModel::CNS100;
    }
    return DeviceModel::CND100;
}

// Distortion model, suitable for mapping to CameraInfo distortion conventions.
enum class DistortionModel : int {
    None = 0,            // No distortion, or already rectified.
    PlumbBob,            // Five Brown-Conrady coefficients (k1,k2,p1,p2,k3).
    RationalPolynomial,  // Eight coefficients.
    Equidistant          // fisheye(Kannala-Brandt) -> "equidistant"
};

// Where a camera model came from. Two backends can report the same fx with very
// different standing behind it, and the difference does not show in the number:
// a GMSL source with no calibration file reports a plausible fx derived from the
// frame width, while an eSP876 reports one decoded from the module's own flash.
// Metric depth is only as good as this, so it travels with the intrinsics rather
// than living in a log line.
enum class CalibrationSource : int {
    Unknown = 0,   // Not stated. Treat as untrustworthy for metric work.
    Estimated,     // Derived from the frame geometry, not measured. Plausible and wrong.
    HostFile,      // Loaded from a calibration file on the host.
    DeviceFlash,   // Read out of an eSP876 module's own flash.
    DeviceEeprom,  // Read out of a GMSL module's own EEPROM.
};

// Short name for logs and UI. Never empty.
inline const char* toString(CalibrationSource s) {
    switch (s) {
        case CalibrationSource::Estimated:   return "estimated";
        case CalibrationSource::HostFile:    return "host file";
        case CalibrationSource::DeviceFlash: return "device flash";
        case CalibrationSource::DeviceEeprom: return "device eeprom";
        case CalibrationSource::Unknown:     break;
    }
    return "unknown";
}

// True when the model was measured for this unit rather than guessed. Metric
// output -- point clouds, hover readouts, anything in millimetres -- is only
// meaningful when this holds.
inline bool isMeasured(CalibrationSource s) {
    return s == CalibrationSource::HostFile || s == CalibrationSource::DeviceFlash ||
           s == CalibrationSource::DeviceEeprom;
}

// Camera intrinsics.
struct Intrinsics {
    int    width  = 0;
    int    height = 0;
    double fx = 0.0, fy = 0.0;
    double cx = 0.0, cy = 0.0;
    double depth_scale = 0.001; // Raw depth units to meters; Z16 commonly uses 1 mm = 0.001.

    DistortionModel distortion_model = DistortionModel::None;
    double          distortion[5] = {0.0, 0.0, 0.0, 0.0, 0.0}; // k1,k2,p1,p2,k3

    // Where fx/fy/cx/cy came from. Defaults to Unknown so a backend that has not
    // been taught to say cannot be mistaken for one that measured.
    CalibrationSource calibration_source = CalibrationSource::Unknown;
};

// Camera-open parameters.
struct OpenParams {
    DeviceModel model  = DeviceModel::CND100;
    int         width  = 0;
    int         height = 0;
    int         fps    = 0;
    std::string serial;          // Select a serial among multiple cameras; empty selects the first device.
    // Whether to align depth to the color frame. true aligns RGBD at extra CPU cost;
    // false leaves frames unaligned for speed. Unsupported backends ignore this.
    bool        align_to_color = true;
};

// Stereo raw-source open parameters.
// Unlike OpenParams for hardware depth cameras, these describe capture settings
// for left/right images before rectification or software depth computation.
struct StereoOpenParams {
    DeviceModel model  = DeviceModel::CNS100;
    // Size and rate per eye. 0 takes the model's default (ProductProfile;
    // 1920x1080 @30 on the CNS pair). A sensor whose geometry is a driver
    // mode opens the mode with this size and rate, and fails to open when
    // it has none, rather than streaming at a size nobody asked for.
    int         width  = 0;
    int         height = 0;
    int         fps    = 0;
    // Device path, serial, or endpoint for each sensor. Empty takes the
    // model's nodes as the module is mounted (CNS: left 101, right 100).
    std::string left_serial;
    std::string right_serial;
    bool        swap_lr = false;      // Swap left/right outputs after capture.
    // What the consumer will actually use. Only sources that can deliver
    // either honour it -- a Bayer sensor, where colour costs a demosaic pass;
    // the rest keep producing BGR8. Read StereoFrame's own format tag for what
    // actually arrived rather than assuming this was applied.
    PixelFormat preferred_format = PixelFormat::BGR8;
    // Advanced: the driver mode index, for sensors whose geometry is
    // selected by a control rather than by VIDIOC_S_FMT (Tegra VI). -1, the
    // default, picks the mode from width/height/fps. Given, it must agree
    // with any width/height/fps also given, or open() fails.
    int         sensor_mode = -1;
#if CNDCAM_WITH_SWISP
    // The ISP as a user sets it: AE, AWB, CCM, tone, lens shading, noise
    // reduction, sharpening, raw planes; see isp_config.hpp. The source's defaultOpenParams() holds the
    // shipped values. The same struct is changed while streaming through
    // IStereoIspControl. Only in a build with the Nexell SW ISP
    // (build_config.hpp): nothing else has an ISP to set.
    IspConfig   isp;
#endif
    // The SW ISP's module profile: sensor, lens, colour calibration and
    // tuning. Empty: the one installed with the SW ISP
    // (<prefix>/share/nexell_swisp/profiles/cns/module.bin for the CNS pair,
    // the installed profiles packed and integrity-checked). The released SW
    // ISP takes no other: anything here fails open() (NotSupported); only an
    // internal SW ISP build reads a module.yaml of your own. Changes for one
    // machine: /var/lib/nexell_swisp/overrides.yaml (isp_config,
    // awb_calibration), read over the module.
    std::string module_profile;
    // A colour tuning YAML to use instead of the module profile's
    // (awb_calibration). Empty, the module's. For trying a calibration
    // without editing the profile.
    std::string white_balance_calibration;
    // The usage profile laid over the module profile: one installed beside
    // it (<prefix>/share/nexell_swisp/profiles/usage/view_low_light.yaml,
    // view_high_light.yaml) or one of your own
    // (/var/lib/nexell_swisp/usage/<name>.yaml). Its isp_config is in `isp`
    // when these parameters came from defaultOpenParamsFor(); a tuning
    // section in it is ignored with a warning. Empty, the module's
    // (view_low_light for the CNS pair); a file that is not there is a
    // warning, and the camera opens on the module alone. Changing it takes a
    // reopen.
    std::string usage_profile;
};

inline OpenParams resolveOpenParams(const OpenParams& user) {
    OpenParams resolved = user;
    const auto& profile = getProductProfile(user.model);
    if (resolved.width <= 0) resolved.width = profile.default_width;
    if (resolved.height <= 0) resolved.height = profile.default_height;
    if (resolved.fps <= 0) resolved.fps = profile.default_fps;
    if (resolved.align_to_color == OpenParams{}.align_to_color) {
        resolved.align_to_color = profile.default_align_to_color;
    }
    return resolved;
}

inline StereoOpenParams resolveStereoOpenParams(const StereoOpenParams& user) {
    StereoOpenParams resolved = user;
    const auto& profile = getProductProfile(user.model);
    if (resolved.width <= 0) resolved.width = profile.default_width;
    if (resolved.height <= 0) resolved.height = profile.default_height;
    if (resolved.fps <= 0) resolved.fps = profile.default_fps;
    return resolved;
}

inline ValidationCriteria defaultValidationCriteria(DeviceModel model) {
    ValidationCriteria crit;
    const auto& profile = getProductProfile(model);
    crit.plausible_min_m = profile.min_depth_m;
    crit.plausible_max_m = profile.max_depth_m;
    return crit;
}

// Common metadata shared by depth frames and raw stereo frames.
struct FrameMeta {
    uint64_t    timestamp_ns = 0;
    uint64_t    seq          = 0;

    // Pixel-memory owner hiding implementation details such as cv::Mat.
    // Public headers need not know its type, so it is stored as void.
    std::shared_ptr<void> holder;

    void setCaptureMeta(uint64_t timestamp, uint64_t sequence) {
        timestamp_ns = timestamp;
        seq          = sequence;
    }

    void copyCaptureMetaFrom(const FrameMeta& other) {
        setCaptureMeta(other.timestamp_ns, other.seq);
    }
};

// The auto exposure loop as of one frame, for a source that runs one (CNS
// GMSL with ae.enabled). For display and diagnosis: nothing in the
// picture depends on it. Everything below means nothing while `active` is
// false.
//
// Scene, target, error and saturation hold the last METERED frame. While a
// commit is on its way to the sensor nothing is measured, and a zero there
// would read as a real value.
struct AeDiagnostics {
    bool  active = false;
    int   state = 0;                // 0 INIT, 1 SEARCH, 2 TRACK, 3 LOCK.
    bool  metered = false;          // This frame was measured.
    bool  committed = false;        // This frame wrote a new exposure.
    bool  at_limit = false;         // Off target with the actuator at an end stop.
    int   exposure_us = 0;
    int   exposure_min_us = 0;
    int   exposure_max_us = 0;
    float gain_x = 1.0f;            // Gain the loop set, as the multiplier the sensor runs.
    float gain_max_x = 1.0f;        // Ceiling the loop is allowed; 1 means time only.
    int   write_failures = 0;       // Sensor writes the driver refused, since the loop started.
    float scene_log2 = 0.0f;        // log2 of the frame's mean: linear light, black removed.
    float target_log2 = 0.0f;       // The band's centre, after key compensation.
    float error_stops = 0.0f;       // How far outside the band; 0 inside it.
    float worst_saturation = 0.0f;  // Clipped fraction in the worst zone.
    int   frames_dropped = 0;
};

// Per-sensor capture metadata for a stereo pair. Valid hardware timestamps use
// the monotonic V4L2 clock domain and can be compared directly.
struct StereoCaptureMeta {
    bool     valid = false;
    uint64_t left_timestamp_ns = 0;
    uint64_t right_timestamp_ns = 0;
    uint64_t left_sequence = 0;
    uint64_t right_sequence = 0;
    uint64_t pair_delta_ns = 0;
    // The IspConfig this pair was processed with: 0 for the one given at open,
    // then the config_id IStereoIspControl::setIspConfig() returned. Both eyes
    // of a pair always share one.
    uint32_t isp_config_id = 0;

    // When each capture stage started or finished for this pair, steady_clock
    // nanoseconds (CLOCK_MONOTONIC); differences between them are stage times.
    // NOT the clock of the timestamps above: the Tegra VI stamps on its own,
    // measured 27.8 s ahead of CLOCK_MONOTONIC on a Jetson Orin (constant, both
    // eyes, end of frame), so those compare only with each other. 0 for a
    // stage that did not run -- no statistics or writes without auto exposure.
    uint64_t left_wait_started_ns = 0;  // read() began waiting for a buffer.
    uint64_t left_dequeued_ns = 0;      // Buffer taken from V4L2.
    uint64_t left_uploaded_ns = 0;      // Raw plane on the GPU.
    uint64_t left_processed_ns = 0;     // Demosaic, black level, shading, AE statistics.
    uint64_t left_downloaded_ns = 0;    // Result back on the host.
    uint64_t right_wait_started_ns = 0;
    uint64_t right_dequeued_ns = 0;
    uint64_t right_uploaded_ns = 0;
    uint64_t right_processed_ns = 0;
    uint64_t right_downloaded_ns = 0;
    // When the exposure loop last wrote the sensor. NOT one of this frame's
    // stamps, unlike every field above it: the loop runs on its own thread and
    // what it writes exposes a LATER frame, so the gap between this and any
    // stamp above means nothing and can be negative.
    uint64_t ae_written_ns = 0;

    // Sensor gain as each driver's control holds it, in the driver's own units
    // -- divide by sensor_gain_factor for the multiplier (100 on the s5k3lu, so
    // 1600 is x16). -1 when the source has no such control.
    //
    // What the control holds is not proof of what the sensor runs: a value
    // written while override_enable was off is stored and never applied, so
    // this is the number to compare, not a measurement.
    int      sensor_gain_left = -1;
    int      sensor_gain_right = -1;
    int      sensor_gain_factor = 0;

    // The auto exposure loop's state as of this frame; see AeDiagnostics.
    AeDiagnostics ae;
};

// Common pipeline output: color, depth, and metadata.
// holder owns pixel memory; color and depth are views into it.
// Where a host stereo engine computed a frame's depth. Unknown for a device
// that measures depth itself and for engines that do not say.
enum class DepthComputeDevice : int {
    Unknown = 0,
    Cpu     = 1,
    Cuda    = 2,
};

struct Frame : public FrameMeta {
    // Primary colour image, or the LEFT eye when color_right is also set.
    // EMPTY is a valid state: a depth-only capture mode produces no colour at
    // all, so every consumer must check color.empty() rather than assume a
    // colour plane exists.
    ImageBuffer color;
    // Second eye, for modes that deliver a stereo pair alongside depth. Empty
    // for every other mode, which is all of them on a single-sensor device --
    // a GMSL camera hands up one raw image per device and never fills this, so
    // shaping Frame around the eSP876 costs those backends nothing.
    ImageBuffer color_right;
    // Depth as the device or the depth engine produced it. The library applies
    // no post-processing filter; call cndcam_depthfilter on this (or on
    // `disparity`) to filter it.
    ImageBuffer depth;
    // Optional per-pixel confidence (GRAY8), aligned with depth: 0 is invalid/minimum
    // and 255 is maximum. Corresponds to OAK/ZED confidence maps. Empty by default
    // when the backend provides no confidence. Used for downstream fusion, masking,
    // and software-versus-AI depth quality comparisons.
    ImageBuffer confidence;
    CudaImageBuffer cuda_color;
    CudaImageBuffer cuda_color_right;
    CudaImageBuffer cuda_depth;
    Intrinsics  intrinsics;
    StereoCaptureMeta stereo_capture;

    // StereoPipeline stage stamps, steady_clock nanoseconds (CLOCK_MONOTONIC):
    // process() entered, crop/resize/rectification done, depth done. The
    // same clock as the capture stage stamps in stereo_capture, so a consumer
    // can lay the whole path out in one timeline. 0 when no pipeline made this.
    uint64_t pipeline_started_ns = 0;
    uint64_t pipeline_rectified_ns = 0;
    uint64_t pipeline_depth_ns = 0;
    // Optional disparity (DISPARITY_F32, pixels, 0 = invalid) as the stereo
    // engine computed it, before metric Z16 quantization. Its resolution and
    // pixel scale are those of the engine: the AI engine's model output, or
    // SGBM's compute resolution. Depth from it is
    // Z = fx_d * disparity_baseline_m / d, with fx_d the focal length at the
    // disparity's own width (intrinsics.fx * disparity.width / depth width
    // when the two cover the same field of view).
    ImageBuffer disparity;
    // Rectified stereo baseline in metres. Set by every producer that knows
    // it -- host stereo and the CND chip alike -- including when it publishes
    // metric depth only, so depth can be turned back into disparity
    // (d = intrinsics.fx * disparity_baseline_m / Z). 0 when unknown.
    double disparity_baseline_m = 0.0;
    // Device snapshot of the same raw disparity, owned by holder.
    CudaImageBuffer cuda_disparity;
    // Where the depth engine ran for this frame (the SGBM backend sets it).
    DepthComputeDevice depth_compute = DepthComputeDevice::Unknown;
};

// Stereo pair intrinsics and baseline before depth computation.
struct StereoIntrinsics {
    Intrinsics left;
    Intrinsics right;
    double     baseline_m = 0.0;

    // Source of the pair, including the baseline. The per-eye fields carry the
    // same value; this is the one to read when asking about the stereo model as
    // a whole, because baseline_m belongs to neither eye.
    CalibrationSource calibration_source = CalibrationSource::Unknown;
};

// Common raw stereo output: left/right images and pair metadata.
// holder owns pixel memory; left and right are views into it.
struct StereoFrame : public FrameMeta {
    ImageBuffer left;
    ImageBuffer right;
    CudaImageBuffer cuda_left;
    CudaImageBuffer cuda_right;
    StereoIntrinsics intrinsics;
    StereoCaptureMeta capture;
    // The CFA planes the above were demosaiced from, when StereoOpenParams::
    // want_raw asked for them; empty otherwise. Same exposure and same
    // timestamp as left/right by construction -- they are that frame, before
    // the ISP -- which is the reason to take them from here rather than by
    // opening the sensor a second time, which V4L2 would refuse anyway.
    //
    // Held by FrameMeta::holder like left/right, so they stay valid exactly as
    // long. The source copies them out of the V4L2 mapping before requeueing
    // it, since that buffer is handed back to the driver on the next grab.
    //
    // Last in the struct on purpose: a consumer built against an older header
    // does not know these exist and never reads them, so adding them does not
    // move anything it does read.
    ImageBuffer raw_left;
    ImageBuffer raw_right;
};

// One buffer a pipeline stage holds, for saying what the stage costs in
// memory. `bytes` is what was allocated, padding included, and `count` how many
// buffers of that kind there are; a stage lists only what it allocated itself,
// so buffers it borrows from the stage before it are not counted twice.
// Device memory unless `host` says otherwise -- on Jetson both come out of the
// same DRAM, but only the device side shows up as nvmap.
struct MemoryItem {
    std::string name;
    std::size_t bytes = 0;   // All `count` buffers together.
    int count = 1;
    bool host = false;
};

} // namespace cndcam
