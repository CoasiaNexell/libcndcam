// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/stereo_calibration.hpp"
#include "cndcam/types.hpp"

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace cndcam {

struct ControlRange {
    float min = 0.0f;
    float max = 0.0f;
    float step = 0.0f;
    float def = 0.0f;
};

// One selectable capture mode of a depth camera, for IDepthModeControl.
//
// A mode bundles things a caller cannot choose independently: the depth payload
// format, whether the output is rectified, and how colour and depth are carried.
// The eSP876 is the motivating case -- its depth format is a register write that
// has to happen before the UVC format is committed, so it cannot be exposed as
// an ordinary V4L2 control.
// One selectable capture mode.
//
// The flags describe WHAT THE MODE PRODUCES, not how good it is, because that
// is what a caller has to branch on. A depth camera family like the eSP876
// offers modes that differ in kind and not merely in size: some carry no
// colour, some carry two eyes in one frame, some interleave colour and depth
// into a single stream, some deliver depth at half the colour height. A list
// that cannot say those things cannot be used to pick a mode.
struct CaptureModeInfo {
    int  id = 0;                 // Opaque handle; pass back to setCaptureMode()
    char description[64] = {};   // Human-readable, for a UI list

    // --- what arrives ---
    // has_colour false means Frame::color comes back EMPTY. Fifteen of the
    // eSP876's USB3 modes are like this; a consumer that assumes colour is
    // present will read a null pointer.
    bool has_colour = false;
    bool has_depth = false;
    // Both eyes in one frame: Frame::color is the left eye and
    // Frame::color_right the right. The pair is what feeds cndcam_rectify and
    // cndcam_calcdepth when depth is computed on the host instead of on-chip.
    bool colour_is_pair = false;
    // Depth registers against the colour frame pixel-for-pixel. False means the
    // two were produced from unrectified imagery and do not correspond.
    bool rectified = false;
    // One stream carries colour and depth as alternating frames, so a grab must
    // sort them apart rather than reading two nodes.
    bool interleaved = false;
    // Depth arrives as disparity and needs the unit's disparity-to-distance
    // table before it means millimetres. setCaptureMode() refuses such a mode
    // when no table is available rather than publishing disparity as depth.
    bool needs_lookup_table = false;

    // --- geometry ---
    // Zero when the corresponding stream is absent. colour and depth sizes can
    // differ: the scale-down modes halve the depth height, so the two cannot be
    // indexed with the same coordinates.
    int colour_width = 0, colour_height = 0;
    int depth_width = 0, depth_height = 0;
    int fps = 0;

    // Which interface delivers this mode. A device can present more than one
    // face -- hardware depth through IDepthCamera, raw imagery through
    // IStereoRawSource -- and a caller offering every mode in one list needs to
    // know which one to open, instead of finding out at grab() time.
    enum class Face { kDepthCamera, kStereoSource, kBoth };
    Face face = Face::kDepthCamera;
};

// Selectable capture modes, where the choice is not expressible as independent
// V4L2 controls. Backends that only ever run one configuration should not
// implement this -- a UI hides the control when it is absent.
//
// Mode selection is a property of the DEVICE, not of one of its interfaces, so
// this capability is answered by every face a device presents and every face
// returns the same list. That is why it is not called IDepthModeControl any
// more: the previous name put it on IDepthCamera, which left a device's raw
// stereo face unable to enumerate anything.
class ICaptureModeControl {
public:
    static constexpr std::string_view kId = "cndcam.CaptureModeControl";
    virtual ~ICaptureModeControl() = default;

    // Modes this device can actually run, in a stable order. False when the
    // device offers no choice.
    virtual bool listCaptureModes(std::vector<CaptureModeInfo>& out) = 0;
    virtual bool getCaptureMode(int& id) = 0;
    // Restarts streaming. False leaves the previous mode running when it can be
    // restored, so a rejected choice does not cost the caller its stream.
    virtual bool setCaptureMode(int id) = 0;
};

// Superseded by ICaptureModeControl and kept for one release so existing
// callers keep working. DepthModeInfo cannot express a mode with no colour, a
// stereo pair, or a colour/depth size mismatch, which is why it was replaced;
// a backend implementing both maps the fields it can and drops the rest.
struct DepthModeInfo {
    int  id = 0;
    char description[64] = {};

    int color_width = 0, color_height = 0;
    int depth_width = 0, depth_height = 0;
    int fps = 0;

    bool rectified = false;
    bool interleaved = false;
    bool needs_lookup_table = false;
};

class IDepthModeControl {
public:
    static constexpr std::string_view kId = "cndcam.DepthModeControl";
    virtual ~IDepthModeControl() = default;

    virtual bool listDepthModes(std::vector<DepthModeInfo>& out) = 0;
    virtual bool getDepthMode(int& id) = 0;
    virtual bool setDepthMode(int id) = 0;
};

// Hardware-depth-camera-specific capability interfaces.

// Exposure control.
class IExposureControl {
public:
    static constexpr std::string_view kId = "cndcam.ExposureControl";
    virtual ~IExposureControl() = default;
    virtual bool getAutoExposure(bool&) { return false; }
    virtual bool getExposure(int&) { return false; }
    virtual bool getExposureRange(ControlRange&) { return false; }
    virtual void setAutoExposure(bool) {}
    virtual void setExposure(int) {}
    // Whether getExposure() follows the camera's own loop while auto exposure
    // is on, or only ever returns the last value a caller set.
    //
    // A RealSense reports the live figure, so a reader watching it sees the
    // loop work. A UVC camera generally does not: exposure_time_absolute is
    // defined as the MANUAL setting, and the eSP876 leaves it at whatever was
    // written last -- measured on a CND100, constant across 36 samples over 25
    // seconds while the loop was visibly adapting the picture. A consumer that
    // showed that number as live would be presenting a stale manual value as
    // the current exposure, which reads as a loop that is not running.
    //
    // True by default: that is what the backends written before this assumed,
    // and a camera that does track is the easier case to be wrong about.
    virtual bool exposureTracksAuto() { return true; }
};

// What one image sensor is running at, read from the sensor itself.
struct SensorExposure {
    double exposure_ms = 0.0;    // integration time
    double analog_gain = 0.0;    // multiples of x1
    double digital_gain = 0.0;   // multiples of x1
};

// The sensors' own exposure and gain, whoever set them, and their gain set
// directly.
//
// The reading is what IExposureControl cannot give while the camera's loop
// runs (see exposureTracksAuto()): the loop writes the sensors directly, so
// asking them is the only way to see what it chose. Valid with the loop off
// too, where it shows what a manual setting actually became on the sensor.
//
// Gain has no control of its own on such a camera, so it is set on the
// sensors. Set it with the camera's loop off: while the loop runs it rewrites
// gain within a frame or two. A value holds until the loop or another set
// changes it, or the sensor is powered down.
//
// Each call is a few register transfers over the control channel. Calls may
// come from different threads, but not while the source closes or changes
// mode.
class ISensorExposureControl {
public:
    static constexpr std::string_view kId = "cndcam.SensorExposureControl";
    virtual ~ISensorExposureControl() = default;
    // How many sensors can be reached, 0 when none can.
    virtual int sensorCount() { return 0; }
    // Sensor `index`, 0 .. sensorCount() - 1, in the order the device numbers
    // them; which of them is the left eye is the backend's to say.
    virtual bool readSensorExposure(int /*index*/, SensorExposure& /*out*/) { return false; }
    // The total gain the sensor runs, analogue times digital, in multiples
    // of x1 -- one figure, as a sensor driver's gain control takes it.
    virtual bool getSensorGainRange(int /*index*/, double& /*min*/, double& /*max*/) { return false; }
    // Clamped to that range and to the sensor's own steps. The backend splits
    // it as the sensor's driver would: analogue up to its ceiling, digital
    // for the rest.
    virtual bool setSensorGain(int /*index*/, double /*gain*/) { return false; }
    // The two parts on their own, for a caller that sets them apart rather
    // than as one total. Analogue up to the same ceiling setSensorGain stops
    // it at; digital from x1 to what the total leaves above that ceiling.
    // Each writes its own part and leaves the other where it is. Refused
    // (false) while the camera's exposure loop runs, which would rewrite them.
    virtual bool getAnalogGainRange(int /*index*/, double& /*min*/, double& /*max*/) { return false; }
    virtual bool setAnalogGain(int /*index*/, double /*gain*/) { return false; }
    virtual bool getDigitalGainRange(int /*index*/, double& /*min*/, double& /*max*/) { return false; }
    virtual bool setDigitalGain(int /*index*/, double /*gain*/) { return false; }
    // The integration time on its own, in milliseconds as readSensorExposure
    // reports it, written to the sensor and leaving both gains where they are.
    //
    // Beside IExposureControl::setExposure, not instead of it: that one is the
    // camera's own control, and what the camera makes of it is the camera's
    // business. On a CND110 the firmware takes the UVC
    // exposure as a brightness to reach -- MEASURED, AE off: the integration
    // time stays at the frame's maximum and the analogue gain moves instead,
    // x5.3 at 5 ms up to x8.3 at 30 ms. This writes the time and only the time.
    //
    // The range is what the sensor can integrate within one frame at the rate
    // it runs, so it changes with the mode. Clamped to it and to whole lines.
    // Refused while the camera's exposure loop runs, as the gains are.
    virtual bool getSensorExposureRange(int /*index*/, double& /*min_ms*/, double& /*max_ms*/) { return false; }
    virtual bool setSensorExposure(int /*index*/, double /*ms*/) { return false; }
};

// White-balance control.
class IWhiteBalanceControl {
public:
    static constexpr std::string_view kId = "cndcam.WhiteBalanceControl";
    virtual ~IWhiteBalanceControl() = default;
    virtual bool getAutoWhiteBalance(bool&) { return false; }
    virtual bool getWhiteBalance(int&) { return false; }
    virtual bool getWhiteBalanceRange(ControlRange&) { return false; }
    virtual void setAutoWhiteBalance(bool) {}
    virtual void setWhiteBalance(int) {}
    // The same question IExposureControl::exposureTracksAuto() asks, about the
    // other loop: whether getWhiteBalance() follows the camera while automatic
    // white balance is on, or returns only the last value a caller set.
    //
    // UVC defines white_balance_temperature as the manual setting, exactly as
    // it defines exposure_time_absolute, and a driver reports it "inactive"
    // while the automatic control is on. True by default, for the same reason.
    virtual bool whiteBalanceTracksAuto() { return true; }
};

// The hardware post-process block of a camera that computes depth on the chip.
//
// A stream starts with it on: an eSP876 is set up with the product's
// depth-quality settings once depth is flowing, which leave it off, and it is
// enabled again on top of them (applyVendorDepthSettings in cnd_usb_adapter.cpp). A value set here
// replaces that, now and again whenever the stream restarts, until it is set
// otherwise.
class IHardwarePostProcessControl {
public:
    static constexpr std::string_view kId = "cndcam.HardwarePostProcessControl";
    virtual ~IHardwarePostProcessControl() = default;
    virtual bool getHardwarePostProcess(bool&) { return false; }
    virtual void setHardwarePostProcess(bool) {}
};

// The chip's sparse depth mode. Off (dense), every pixel carries a depth, and
// where matching found too little to go on -- a plain wall, a reflection -- that
// depth is filled in rather than measured. On, a pixel that fails the chip's
// confidence checks is left empty (0), so what remains can be trusted; how
// strict the checks are is set by the parameters below.
//
// Volatile, like the post-process: a stream start resets the chip, and the
// camera applies the mode again, with the values set here, on every start
// until it is turned off. Off puts back what the chip ran with before it was
// turned on. Values set while off are kept for the next time it is turned on.
enum class SparseParam : int {
    kLrCheckDiff = 0,        // DEPTH_LRCHECK_DIFF   0-7
    kSadThreshold,           // SGBM_SAD_THD         0-15
    kSadRatio,               // SGBM_SAD_RATIO       0-15
    kTextureLimit,           // TEXT_LMT             0-127
    kTexturePositiveGain,    // TEXT_PGAIN           0-7
    kTextureNegativeGain,    // TEXT_NGAIN           0-7
    kSparseThreshold,        // SPARSE_THD           0-31
};
constexpr int kSparseParamCount = 7;

struct SparseParamInfo {
    SparseParam id = SparseParam::kLrCheckDiff;
    const char* name = "";   // the name above, as the chip vendor's tools show it
    int min = 0;
    int max = 0;
    int def = 0;             // the chip vendor's default
};

class ISparseModeControl {
public:
    static constexpr std::string_view kId = "cndcam.SparseModeControl";
    virtual ~ISparseModeControl() = default;
    // Every parameter, in SparseParam order.
    virtual bool listSparseParams(std::vector<SparseParamInfo>& out) = 0;
    virtual bool getSparseMode(bool& enabled) = 0;
    // False when the chip did not take it; the mode is then left as it was.
    virtual bool setSparseMode(bool enabled) = 0;
    virtual bool getSparseParam(SparseParam id, int& value) = 0;
    // False for a value outside the parameter's range, or when the chip did
    // not take it.
    virtual bool setSparseParam(SparseParam id, int value) = 0;
    // Factory Reset: not just these parameters back to their defaults, but
    // the chip's own route there -- the depth-quality block (every tuning
    // register, post-process included, back to the product's shipped
    // defaults) with post-process then put back on, the same as a stream
    // start already does (IHardwarePostProcessControl above) -- followed by
    // writing these parameters' defaults on top. `values` comes back with
    // them, in SparseParam order. False, leaving the chip as it was found,
    // when a capability without that block cannot offer the distinction.
    virtual bool resetSparseDefaults(std::vector<int>& /*values*/) { return false; }
};

// The rectification a camera that rectifies on the chip runs, for
// recalibration: the running mode's calibration slot as the chip applies it,
// and a way to turn the right eye.
//
// Volatile. The chip reloads the slot at every stream start -- a mode change,
// a reopen -- and drops whatever was set; the next chipRectifyParams() then
// describes the slot again. Nothing is written to flash.
//
// Only the right eye's rotation can be changed, which is what a recalibration
// (cndcam/rectify_correction.hpp: R2' = M * R2) changes. Its projection stays
// the slot's.
class IChipRectification {
public:
    static constexpr std::string_view kId = "cndcam.ChipRectification";
    virtual ~IChipRectification() = default;
    // R1, R2, P1, P2 and the per-eye output size of the running mode's slot, as
    // stored (including a correction IChipCorrectionStore folded into it).
    // False when the running mode is not rectified on the chip, or when this
    // module's slot is not one the chip's registers can be derived from (then
    // nothing would be safe to write).
    virtual bool chipRectifyParams(StereoRectifyParams& /*out*/) { return false; }
    // Rectify the right eye with `R2` from now on. The slot's own R2 restores
    // it. False, leaving the chip as it was, when it cannot be applied or the
    // registers do not read back as written. (Should the previous value not
    // read back either, the slot's own R2 is what is left; the log says so.)
    virtual bool setChipRightRotation(const double /*R2*/[9]) { return false; }
};

// A recalibration of a camera that rectifies on the chip, folded into the
// module's own calibration: R2' = M * R2 in the running mode's slot (its
// Factory log), and the right eye's homography that R2' gives in its Rectify
// table, which the firmware loads at every stream start -- so it applies on
// any host and with any tool. The chip reads no correction block, so a fold is
// the only way a correction is stored. The correction is relative to the slot
// as calibrated, which is what RecalibrationStatus::absolute is.
class IChipCorrectionStore {
public:
    static constexpr std::string_view kId = "cndcam.ChipCorrectionStore";
    virtual ~IChipCorrectionStore() = default;
    // Fold `c` into the running mode's slot. The slot's two files are saved
    // first into `backup_dir`, created if need be, as cndcam_esp876_xu_probe
    // --fs-scan names them (log_f<N>.bin, rectify_f<N>.bin), so --slot-write
    // puts them back. PERSISTENT: the slot as calibrated comes back only from
    // that backup or the vendor's calibration tool. False when nothing was
    // written, or the write failed and was rolled back (`why` says which; also
    // when the rollback failed). Larger than drift (3 degrees, 5 % of scale)
    // is refused.
    virtual bool writeChipCorrectionToModule(const CalibrationCorrection& /*c*/, const std::string& /*backup_dir*/,
                                             std::string* /*why*/) {
        return false;
    }
};

// What the device says about itself. Plain buffers, as across the rest of the
// ABI: `size` includes the terminator, and false leaves `buf` untouched.
class IDeviceInfo {
public:
    static constexpr std::string_view kId = "cndcam.DeviceInfo";
    virtual ~IDeviceInfo() = default;
    // The firmware build the device runs, as its vendor's tools report it.
    virtual bool getFirmwareVersion(char* /*buf*/, std::size_t /*size*/) { return false; }
    // The serial of the device this object has open, as the device reports it
    // (a USB camera: its USB serial). Tells apart two cameras of one model.
    virtual bool getSerialNumber(char* /*buf*/, std::size_t /*size*/) { return false; }
};

// The temperature a device measures on its own board, for a caller watching
// for heat: depth and calibration drift as the module warms.
//
// Offered by a CND camera opened over its XU transport. The module's sensor
// reads in 0.125 degC steps and is reachable whenever the device is open,
// streaming or not. Each read is one short exchange over the control channel;
// calls may come from different threads, but not while the device closes or
// changes mode.
class IDeviceTemperature {
public:
    static constexpr std::string_view kId = "cndcam.DeviceTemperature";
    virtual ~IDeviceTemperature() = default;
    // Degrees Celsius. False when the device is not open or the sensor did not
    // answer.
    virtual bool readTemperature(double& /*celsius*/) { return false; }
};

/// Physical housing configuration of a camera unit for thermal compensation.
/// Cased production units and bare (open-frame / caseless) modules exhibit
/// distinct thermal dissipation and mechanical drift characteristics.
enum class ThermalEnclosure : int {
    Cased = 0,       // Standard housing (production enclosed unit)
    BareModule = 1,  // Caseless / open-frame module without housing
};

/// The 8 distinct hardware thermal profiles (4 camera models x 2 enclosures).
/// Each profile maintains independent empirical thermal parameters.
enum class ThermalHardwareProfile : int {
    Unknown = -1,
    CND100_Cased = 0,
    CND100_BareModule = 1,
    CND110_Cased = 2,
    CND110_BareModule = 3,
    CNS100_Cased = 4,
    CNS100_BareModule = 5,
    CNS101_Cased = 6,
    CNS101_BareModule = 7,
};

inline constexpr std::size_t kThermalHardwareProfileCount = 8;

inline std::string_view toString(ThermalEnclosure enclosure) {
    switch (enclosure) {
    case ThermalEnclosure::Cased: return "cased";
    case ThermalEnclosure::BareModule: return "bare_module";
    }
    return "unknown";
}

inline std::string_view toString(ThermalHardwareProfile profile) {
    switch (profile) {
    case ThermalHardwareProfile::CND100_Cased: return "CND100_Cased";
    case ThermalHardwareProfile::CND100_BareModule: return "CND100_BareModule";
    case ThermalHardwareProfile::CND110_Cased: return "CND110_Cased";
    case ThermalHardwareProfile::CND110_BareModule: return "CND110_BareModule";
    case ThermalHardwareProfile::CNS100_Cased: return "CNS100_Cased";
    case ThermalHardwareProfile::CNS100_BareModule: return "CNS100_BareModule";
    case ThermalHardwareProfile::CNS101_Cased: return "CNS101_Cased";
    case ThermalHardwareProfile::CNS101_BareModule: return "CNS101_BareModule";
    case ThermalHardwareProfile::Unknown: break;
    }
    return "Unknown";
}

inline ThermalHardwareProfile resolveThermalHardwareProfile(DeviceModel model,
                                                            ThermalEnclosure enclosure) {
    const int idx = static_cast<int>(model) * 2 + static_cast<int>(enclosure);
    if (idx < 0 || idx >= static_cast<int>(kThermalHardwareProfileCount))
        return ThermalHardwareProfile::Unknown;
    return static_cast<ThermalHardwareProfile>(idx);
}

/// Parameters for runtime temperature- and disparity-domain depth compensation.
/// Default-constructed values are neutral/disabled; calibrated parameters are
/// supplied per hardware configuration via getThermalHardwareProfileSpec().
struct ThermalDepthConfig {
    ThermalHardwareProfile profile = ThermalHardwareProfile::Unknown;
    bool enabled = false;
    double t_cal_c = 0.0;                 // Nominal factory calibration temperature (degC)
    double t_knee_c = 0.0;                // Vergence drift onset knee temperature P1 (degC)
    double t_mid_c = 0.0;                 // Optional 2-segment breakpoint inside (P1, P2) (degC; 0 = 1-segment)
    double t_upper_c = 0.0;               // Vergence drift saturation temperature P2 (degC; must be > t_knee_c)
    double alpha_f_per_c = 0.0;           // Relative focal expansion (1/degC)
    double dd_slope1_px_per_c = 0.0;      // Linear vergence slope in [P1, t_mid] (or [P1, P2] if 1-seg) (px/degC)
    double dd_slope2_px_per_c = 0.0;      // Optional 2nd-segment vergence slope in [t_mid, P2] (px/degC)
    double dd_static_1280_px = 0.0;       // Per-unit / per-slot static disparity offset at ref width (px)
    double reference_fx_px = 0.0;         // Reference fx used to scale disparity shifts
    double t_min_clamp_c = 15.0;          // Safety temperature floor (degC)
    double t_max_clamp_c = 65.0;          // Safety temperature ceiling (degC)
    double lut_hysteresis_c = 0.25;       // Minimum |dT| before rebuilding lookup tables
    int poll_interval_ms = 1000;          // Module temperature poll period (ms)
    // Optional post-disparity piecewise-linear mapping {(measured_m, corrected_m)}.
    std::vector<std::pair<double, double>> distance_lut;
    double ema_alpha = 0.3;               // Temperature EMA smoothing factor in (0, 1]; 1.0 = raw
};

struct ThermalHardwareProfileSpec {
    ThermalHardwareProfile profile = ThermalHardwareProfile::Unknown;
    DeviceModel model = DeviceModel::CND100;
    ThermalEnclosure enclosure = ThermalEnclosure::Cased;
    bool calibrated = false;              // True only once empirical thermal characterisation exists
    ThermalDepthConfig defaults{};
};

inline ThermalHardwareProfileSpec makeCnd100CasedProfileSpec() {
    ThermalHardwareProfileSpec s;
    s.profile = ThermalHardwareProfile::CND100_Cased;
    s.model = DeviceModel::CND100;
    s.enclosure = ThermalEnclosure::Cased;
    s.calibrated = true;
    s.defaults.profile = ThermalHardwareProfile::CND100_Cased;
    // Disabled by default: compensation is activated only when valid module flash
    // calibration (CNDTHRM1 v1 2-point) or env override is present.
    s.defaults.enabled = false;
    s.defaults.t_cal_c = 36.5;
    s.defaults.t_knee_c = 31.0;
    s.defaults.t_upper_c = 0.0;
    s.defaults.alpha_f_per_c = 2.15e-4;       // +215 ppm/degC (reference when active)
    s.defaults.dd_slope1_px_per_c = 0.0;
    s.defaults.dd_static_1280_px = 0.0;
    s.defaults.reference_fx_px = 556.3;
    return s;
}

inline ThermalHardwareProfileSpec makeCns101CasedProfileSpec() {
    ThermalHardwareProfileSpec s;
    s.profile = ThermalHardwareProfile::CNS101_Cased;
    s.model = DeviceModel::CNS101;
    s.enclosure = ThermalEnclosure::Cased;
    s.calibrated = true;
    s.defaults.profile = ThermalHardwareProfile::CNS101_Cased;
    // Disabled by default: activated when EEPROM calibration carries valid t_cal_c
    // and bounded [t_knee_c, t_upper_c] curve or when env/API overrides apply.
    s.defaults.enabled = false;
    s.defaults.t_cal_c = 28.0;
    s.defaults.t_knee_c = 28.0;
    s.defaults.t_upper_c = 40.5;
    s.defaults.alpha_f_per_c = 2.19e-4;       // +219 ppm/degC (CSCNS20F2P2001 empirical fit)
    s.defaults.dd_slope1_px_per_c = -0.0428;  // -0.0428 px/degC in [28.0, 40.5] degC @ fx=780px
    s.defaults.dd_static_1280_px = 0.0;
    s.defaults.reference_fx_px = 780.0;
    return s;
}

inline ThermalHardwareProfileSpec makeUncalibratedProfileSpec(ThermalHardwareProfile profile,
                                                              DeviceModel model,
                                                              ThermalEnclosure enclosure) {
    ThermalHardwareProfileSpec s;
    s.profile = profile;
    s.model = model;
    s.enclosure = enclosure;
    s.calibrated = false;
    s.defaults.profile = profile;
    s.defaults.enabled = false;
    return s;
}

/// Returns the registered configuration specification for any of the 8 hardware
/// configurations (CND100/CND110/CNS100/CNS101 x Cased/BareModule).
/// Currently CND100_Cased and CNS101_Cased carry empirical characterisations.
inline ThermalHardwareProfileSpec getThermalHardwareProfileSpec(ThermalHardwareProfile profile) {
    switch (profile) {
    case ThermalHardwareProfile::CND100_Cased:
        return makeCnd100CasedProfileSpec();
    case ThermalHardwareProfile::CND100_BareModule:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CND100, ThermalEnclosure::BareModule);
    case ThermalHardwareProfile::CND110_Cased:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CND110, ThermalEnclosure::Cased);
    case ThermalHardwareProfile::CND110_BareModule:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CND110, ThermalEnclosure::BareModule);
    case ThermalHardwareProfile::CNS100_Cased:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CNS100, ThermalEnclosure::Cased);
    case ThermalHardwareProfile::CNS100_BareModule:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CNS100, ThermalEnclosure::BareModule);
    case ThermalHardwareProfile::CNS101_Cased:
        return makeCns101CasedProfileSpec();
    case ThermalHardwareProfile::CNS101_BareModule:
        return makeUncalibratedProfileSpec(profile, DeviceModel::CNS101, ThermalEnclosure::BareModule);
    case ThermalHardwareProfile::Unknown:
        break;
    }
    return ThermalHardwareProfileSpec{};
}

struct ThermalCalibrationPoint {
    bool valid = false;
    double temperature_c = 0.0;           // Module temperature when sampled (degC)
    double ground_truth_m = 0.0;          // Known target distance (m)
    double measured_m = 0.0;              // Observed depth reading at that temperature (m)
    double disparity_req_1280_px = 0.0;   // Target disparity offset referenced to 1280px (px)
};

struct ThermalDepthStatus {
    ThermalHardwareProfile hardware_profile = ThermalHardwareProfile::Unknown;
    bool profile_calibrated = false;      // True when the active hardware profile has empirical coefficients
    bool flash_calibrated = false;        // True when active parameters were loaded/saved from module flash
    bool supported = false;               // True when profile is calibrated, flash model & temp sensor ready
    bool active = false;                  // True when LUT compensation is currently applied to frames
    bool temperature_valid = false;       // True once a temperature sample succeeded
    double temperature_c = 0.0;           // Latest module temperature (degC)
    double lut_temperature_c = 0.0;       // Temperature used to build the active LUT
    double focal_scale = 1.0;             // Current fx(T)/fx0 multiplier applied to intrinsics
    double disparity_shift_px = 0.0;      // Current disparity shift subtracted from raw disparity (px)
    double base_fx_px = 0.0;              // Uncompensated flash focal length fx0 (px)
    double effective_fx_px = 0.0;         // Temperature-adjusted focal length fx(T) (px)
    double baseline_m = 0.0;              // Stereo baseline (m)
    std::size_t lut_rebuilds = 0;         // Number of LUT rebuilds since open / mode switch
    std::uint32_t temp_poll_failures = 0; // Consecutive temperature poll failures
    double last_temp_age_ms = 0.0;        // Age of latest valid temperature sample (ms)
    std::string source = "none";          // Active calibration source: "none", "flash", "env", "api"
};

// Runtime temperature- and disparity-domain Z accuracy compensation offered for
// empirically characterised hardware configurations (currently CND100_Cased).
// Scales disparity LUTs and published Frame::intrinsics::fx/fy continuously
// as module temperature drifts.
class IThermalDepthCompensation {
public:
    static constexpr std::string_view kId = "cndcam.ThermalDepthCompensation";
    virtual ~IThermalDepthCompensation() = default;
    virtual ThermalDepthConfig getThermalCompensationConfig() const = 0;
    virtual void setThermalCompensationConfig(const ThermalDepthConfig& cfg) = 0;
    virtual ThermalDepthStatus getThermalCompensationStatus() const = 0;
    // One-point distance calibration at the active mode and current temperature:
    // adjusts dd_static_1280_px so a live measurement of `measured_m` at a
    // known true distance `ground_truth_m` maps to `ground_truth_m`.
    virtual bool calibrateThermalStaticOffset(double ground_truth_m, double measured_m,
                                              double* out_dd_static_px = nullptr) = 0;
    // Two-point per-unit calibration (solves both dd_static_1280_px and
    // dd_slope1_px_per_c across two distinct active temperatures).
    virtual bool recordThermalCalibrationPoint(double ground_truth_m, double measured_m,
                                               ThermalCalibrationPoint& out_pt) = 0;
    virtual bool applyThermalTwoPointCalibration(const ThermalCalibrationPoint& p1,
                                                 const ThermalCalibrationPoint& p2,
                                                 std::string* why = nullptr) = 0;
    virtual bool calibrateThermalTwoPoint(double t1_c, double gt1_m, double meas1_m,
                                          double t2_c, double gt2_m, double meas2_m,
                                          std::string* why = nullptr) = 0;
    // Persist / clear the per-unit thermal parameters in module flash
    // (protected tail of the active Factory calibration slot, or slot 0,
    // verified with CRC-32 and FlashReader read-back check; saves optional
    // log_f<slot>.bin backup first).
    virtual bool saveThermalCompensationToFlash(const std::string& backup_dir = "",
                                                std::string* why = nullptr) = 0;
    virtual bool eraseThermalCompensationFromFlash(const std::string& backup_dir = "",
                                                 std::string* why = nullptr) = 0;
};

// Depth-sensor-specific option control.
class IDepthDeviceControl {
public:
    static constexpr std::string_view kId = "cndcam.DepthDeviceControl";
    virtual ~IDepthDeviceControl() = default;
    virtual bool getPowerLineFrequency(int&) { return false; }
    virtual void setPowerLineFrequency(int) {}
};

} // namespace cndcam
