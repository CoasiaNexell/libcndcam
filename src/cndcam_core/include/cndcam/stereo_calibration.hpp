// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// The stereo camera model, as every backend in this SDK reports it.
//
// Here rather than beside the rectifier because three different things produce
// one: a YAML file, a GMSL module's EEPROM, and an eSP876 module's flash. The
// first two go through cndcam_rectify, which is an optional build; the third is
// in cndcam_depthcam, which does not depend on it. Putting the type in core is
// what lets all three fill the same struct instead of each having its own.
//
// Reading and writing the file form stays in cndcam/rectify_params.hpp -- that
// needs OpenCV, and this does not.
//
// Lengths are metres throughout, including the two that hide inside matrices:
// P2[3] is fx * T[0] and Q[3][2] is 1/baseline_m. See CALIBRATION_FORMAT.md.

#include "cndcam/types.hpp"

#include <string>
#include <utility>
#include <vector>

namespace cndcam {

// Runtime-only camera model consumed by undistortion/rectification.
struct CameraIntrinsics {
    int width = 0, height = 0;
    double fx = 0, fy = 0, cx = 0, cy = 0;
    double dist[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    int num_dist = 5;
};

// Who a calibration belongs to and how it was obtained. Carried with the
// numbers rather than tracked beside them: the same fx means different things
// depending on where it came from, and a file on its own cannot be asked.
struct CalibrationIdentity {
    int         format_version = 0;      // 0 when the source predates versioning
    std::string serial_num;              // module serial
    std::string stereo_model;            // free-text model id
    std::string calibrated_at;           // ISO 8601 UTC, empty when unstated
    CalibrationSource source = CalibrationSource::Unknown;
};

// Not measured. A producer writes it rather than omitting the key for a value
// it could not take, and a reader must treat it as absent: -1 sorts as the
// best possible z_log_ks and the worst possible z_band_min, so it must never
// reach a comparison. CALIBRATION_FORMAT.md section 4.
constexpr double kQualityNotMeasured = -1.0;

inline bool isQualityMeasured(double v) { return v >= 0.0; }

// About the solve itself: values that do not depend on the output resolution,
// or that only exist for the solve. What a particular mode looks like after
// rectification is in CalibrationModeQc instead.
struct CalibrationQuality {
    int    num_views = 0;
    // The solver's own residual against the views it consumed. Says the model
    // fits its input, not that it rectifies; never compare it across units.
    double rms_stereo = kQualityNotMeasured;

    // Board-centre distance span. Outside [z_min_m, z_max_m] is extrapolation.
    double z_min_m = kQualityNotMeasured, z_max_m = kQualityNotMeasured;
    double dist_ratio_z = kQualityNotMeasured;
    // Span and shape are separate questions. z_log_ks is the KS distance of
    // log Z from uniform (0 is perfectly log-uniform); z_band_min the smallest
    // population among five equal-ratio bands, so 0 means an empty band.
    double z_log_ks = kQualityNotMeasured;
    double z_band_min = kQualityNotMeasured;
    std::vector<int> z_bands;              // near to far; empty when not written

    bool present = false;
};

// What the QC measured for one mode, on images cut to that mode's window and
// rectified with that mode's frame. Modes from one solve do not share a
// verdict: the largest window shows the distortion model's edge, the smallest
// loses board corners off-screen. Pairs are [left, right], [median, p95] or
// [rms, max] as named.
struct CalibrationModeQc {
    bool present = false;
    bool pass = false;
    std::vector<std::string> failed;       // checks that did not pass
    int    views = -1;
    double rms[2] = {kQualityNotMeasured, kQualityNotMeasured};
    double epipolar_dy[2] = {kQualityNotMeasured, kQualityNotMeasured};
    double epipolar_edge[2] = {kQualityNotMeasured, kQualityNotMeasured};
    double depth_error_max_pct = kQualityNotMeasured;
    double coverage[2] = {kQualityNotMeasured, kQualityNotMeasured};
    double pose_diversity_deg = kQualityNotMeasured;
    double src_lost_pct[2] = {kQualityNotMeasured, kQualityNotMeasured};
};

// One output resolution. Only what differs between resolutions is here; the
// geometry they share is in StereoCalibration.
struct CalibrationMode {
    int sensor_mode = -1;                  // driver's mode number; -1 when unknown
    int read[4] = {0, 0, 0, 0};            // window the sensor delivers, x y w h, sensor pixels
    int rect_width = 0, rect_height = 0;   // rectified output size
    double rect_f = 0.0, rect_cx = 0.0, rect_cy = 0.0;   // rectified frame, both eyes
    CalibrationModeQc qc;
};

// A small correction to the right eye's rectification, measured on the rig
// after it was calibrated -- what recalibration finds when the mechanics have
// moved. It is applied as R2' = M * R2 with
//
//   M = diag(1, 1 + vscale, 1) * Rz(roll_rad) * Rx(-pitch_rad)
//
// in the right eye's rectified frame, so it is free of resolution and the same
// three numbers serve every mode. To first order a rectified right-eye point
// (u, v), in units of the rectified focal length from the principal point,
// moves down by pitch * (1 + v^2) + roll * u + vscale * v -- the 1 + v^2 is
// what a tilt does to a wide lens, and why pitch is a rotation and not a shift.
// Horizontal misalignment (yaw) is not here: it does not show in the rows, only
// in the depth scale.
struct RectifyCorrection {
    double pitch_rad = 0.0;   // about the rectified x axis: a vertical shift
    double roll_rad = 0.0;    // about the optical axis
    double vscale = 0.0;      // right-eye vertical scale relative to the left, minus 1
    bool isIdentity() const { return pitch_rad == 0.0 && roll_rad == 0.0 && vscale == 0.0; }
};

// A correction stored with a calibration, and what measured it.
// CALIBRATION_FORMAT.md section 10. Present only in format_version 2.
struct CalibrationCorrection {
    bool present = false;
    RectifyCorrection value;
    std::string measured_at;              // ISO 8601 UTC
    std::string method;                   // free text: what measured it
    int    samples = -1;                  // matched points it was solved from
    double dy_rms_before = kQualityNotMeasured;   // row error, px, without it
    double dy_rms_after = kQualityNotMeasured;    // and with it
    // |row error| median and p95, px, without it and with it. Over scene
    // matches, not board corners: indicative, not modes[].qc's epipolar_dy.
    double dy_median_before = kQualityNotMeasured;
    double dy_median_after = kQualityNotMeasured;
    double dy_p95_before = kQualityNotMeasured;
    double dy_p95_after = kQualityNotMeasured;
};

// The whole calibration of one module: the file, and what an EEPROM holds.
// One solve and the modes derived from it. CALIBRATION_FORMAT.md.
// Sentinel value indicating a temperature field in CalibrationThermal has not been measured.
inline constexpr double kUnsetThermalTempC = -1000.0;

inline bool isThermalTempSet(double temp_c) {
    return temp_c > -273.15 && temp_c == temp_c;
}

// Calibration temperature & empirical thermal drift metadata carried inside
// calibration YAML and GMSL EEPROM (`thermal:` mapping, optional in v1/v2).
struct CalibrationThermal {
    bool present = false;
    std::string model_profile;         // e.g. "cns101", "cnd100"
    double t_cal_c = kUnsetThermalTempC;  // Representative temp across kept views (degC)
    double t_min_c = kUnsetThermalTempC;  // Min temp across kept views (degC)
    double t_max_c = kUnsetThermalTempC;  // Max temp across kept views (degC)
    int samples = -1;                  // Count of kept views with valid temp (<0 = unknown)
    double t_knee_c = kUnsetThermalTempC; // Disparity/vergence drift onset P1 (degC)
    double t_mid_c = kUnsetThermalTempC;  // Optional piecewise segment midpoint (degC)
    double t_upper_c = kUnsetThermalTempC; // Disparity/vergence saturation P2 (degC; > t_knee_c)
    double alpha_f_per_c = 0.0;        // Relative focal expansion (1/degC)
    double dd_slope1_px_per_c = 0.0;   // Linear disparity shift slope in [P1, P2] or [P1, t_mid] (px/degC @ ref_fx)
    double dd_slope2_px_per_c = 0.0;   // Optional 2nd segment slope in [t_mid, P2] (px/degC @ ref_fx)
    double dd_static_px = 0.0;         // Static disparity offset at reference_fx_px (px)
    double reference_fx_px = 0.0;      // Reference fx for dd_slope* / dd_static_px (px)
    double dy_slope_px_per_c = 0.0;    // Rectified epipolar |dy| thermal slope (px/degC)
    std::string measured_at;           // ISO-8601 UTC timestamp
    std::string method;                // Provenance string (e.g. "capture_qc_log+thermal_drift")
};

struct StereoCalibration {
    CalibrationIdentity identity;
    DistortionModel distortion_model = DistortionModel::None;

    int sensor_width = 0, sensor_height = 0;   // the frame all windows are in

    // The solve. K is relative to solve_window; left/right width and height
    // equal its size.
    int solve_window[4] = {0, 0, 0, 0};
    CameraIntrinsics left, right;
    double R[9] = {0}, T[3] = {0};          // right relative to left; T in metres
    double baseline_m = 0.0;
    double R1[9] = {0}, R2[9] = {0};       // rectifying rotations; resolution-free
    CalibrationQuality quality;

    std::string qc_at;                     // when the per-mode QC was taken
    std::string qc_tool;                   // which tool judged it -- verdicts follow its thresholds

    std::vector<CalibrationMode> modes;
    // Applied by expandCalibrationMode() on top of R2. The solve above is left
    // as it was measured, so removing this restores it exactly.
    CalibrationCorrection correction;
    CalibrationThermal thermal;
};

// Precomputed runtime parameters for ONE resolution, as the rectifier and the
// depth pipeline consume them. Produced from a StereoCalibration by
// expandCalibrationMode, or directly by a device that stores this form (eSP876
// flash). The SDK loads and applies these values; it never estimates them.
struct StereoRectifyParams {
    CameraIntrinsics left, right;          // input: the window the sensor delivers
    double baseline_m = 0.0;
    double R[9] = {0}, T[3] = {0};     // right relative to left; T in metres
    double R1[9] = {0}, R2[9] = {0};
    double P1[12] = {0}, P2[12] = {0};
    double Q[16] = {0};

    // Rectified output size. 0 means the same as the input -- every mode except
    // a wide read, which reads a larger window than it puts out.
    int rect_width = 0, rect_height = 0;

    DistortionModel     distortion_model = DistortionModel::None;
    CalibrationIdentity identity;
    CalibrationQuality  quality;           // about the solve
    CalibrationModeQc   qc;                // about this mode
    int sensor_mode = -1;
    int read[4] = {0, 0, 0, 0};
    // The correction R2 already carries -- expandCalibrationMode() or
    // applyRectifyCorrection() put it there. For reporting; never apply again.
    RectifyCorrection correction;
    CalibrationThermal thermal;

    int outputWidth()  const { return rect_width  > 0 ? rect_width  : left.width; }
    int outputHeight() const { return rect_height > 0 ? rect_height : left.height; }
};

} // namespace cndcam
