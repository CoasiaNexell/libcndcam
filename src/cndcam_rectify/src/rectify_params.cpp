// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/rectify_params.hpp"
#include "cndcam/rectify_correction.hpp"

#include <opencv2/core.hpp>

#include <algorithm>
#include <cmath>
#include <sstream>

namespace cndcam {
namespace {

// 1 is the schema; 2 is the same plus a `correction` block (section 10). A file
// without a correction is always written as 1, so a reader that knows only 1
// keeps reading every file that does not need more.
constexpr int kFormatVersion = 1;
constexpr int kFormatVersionCorrection = 2;
// A correction larger than this is not mechanical drift but a different rig;
// recalibrate it with a target instead. 3 degrees, 5 percent.
constexpr double kCorrectionMaxAngleRad = 0.0524;
constexpr double kCorrectionMaxScale = 0.05;

void copyMat(const cv::Mat& src, double* dst, int count) {
    cv::Mat value;
    src.convertTo(value, CV_64F);
    int index = 0;
    for (int row = 0; row < value.rows && index < count; ++row)
        for (int col = 0; col < value.cols && index < count; ++col)
            dst[index++] = value.at<double>(row, col);
    for (; index < count; ++index) dst[index] = 0.0;
}

cv::Mat toMat(const double* src, int rows, int cols) {
    cv::Mat m(rows, cols, CV_64F);
    std::copy(src, src + rows * cols, m.ptr<double>());
    return m;
}

cv::Mat toK(const CameraIntrinsics& c) {
    cv::Mat m = cv::Mat::zeros(3, 3, CV_64F);
    m.at<double>(0, 0) = c.fx; m.at<double>(0, 2) = c.cx;
    m.at<double>(1, 1) = c.fy; m.at<double>(1, 2) = c.cy;
    m.at<double>(2, 2) = 1.0;
    return m;
}

bool fail(std::string* why, const std::string& text) {
    if (why) *why = text;
    return false;
}

// Reads a scalar if the node exists, leaving the destination alone otherwise, so
// a default survives a key that is not there.
template <typename T>
bool readIf(const cv::FileNode& node, T& out) {
    if (node.empty()) return false;
    node >> out;
    return true;
}

// A flow sequence of numbers into a fixed array. False unless it holds exactly
// `count` entries -- a window with three numbers is a broken file, not a
// window with a default.
template <typename T>
bool readArray(const cv::FileNode& node, T* out, int count) {
    if (node.empty() || !node.isSeq() || static_cast<int>(node.size()) != count) return false;
    int i = 0;
    for (cv::FileNodeIterator it = node.begin(); it != node.end(); ++it)
        out[i++] = static_cast<T>(static_cast<double>(*it));
    return true;
}

// How many distortion coefficients a model carries. Three numbers, not two:
// collapsing this to "8 if rational, else 5" once turned a four-coefficient
// equidistant model into five, and cv::fisheye asserts on that.
int distCount(DistortionModel model) {
    switch (model) {
    case DistortionModel::Equidistant:        return 4;
    case DistortionModel::RationalPolynomial: return 8;
    case DistortionModel::PlumbBob:           return 5;
    case DistortionModel::None:               break;
    }
    return 0;
}

bool readIntrinsics(const cv::FileNode& solve, const char* side, int w, int h,
                    CameraIntrinsics& out, std::string* why) {
    cv::Mat K, D;
    solve[std::string(side) + "_K"] >> K;
    solve[std::string(side) + "_D"] >> D;
    if (K.rows != 3 || K.cols != 3) return fail(why, std::string("solve.") + side + "_K is not 3x3");
    cv::Mat K64, D64;
    K.convertTo(K64, CV_64F);
    out.width = w; out.height = h;
    out.fx = K64.at<double>(0, 0); out.fy = K64.at<double>(1, 1);
    out.cx = K64.at<double>(0, 2); out.cy = K64.at<double>(1, 2);
    if (!D.empty()) D.convertTo(D64, CV_64F);
    const int n = static_cast<int>(D64.total());
    if (n > 8) return fail(why, std::string("solve.") + side + "_D has more than 8 terms");
    out.num_dist = n;
    for (int i = 0; i < 8; ++i) out.dist[i] = i < n ? D64.at<double>(i) : 0.0;
    return true;
}

bool readMat(const cv::FileNode& node, const char* key, int rows, int cols, double* dst,
             std::string* why) {
    cv::Mat m;
    node[key] >> m;
    if (m.rows != rows || m.cols != cols)
        return fail(why, std::string("solve.") + key + " is not " + std::to_string(rows) + "x" +
                             std::to_string(cols));
    copyMat(m, dst, rows * cols);
    return true;
}

void readQuality(const cv::FileNode& node, CalibrationQuality& q) {
    if (node.empty() || !node.isMap()) return;
    bool any = false;
    any |= readIf(node["num_views"], q.num_views);
    any |= readIf(node["rms_stereo"], q.rms_stereo);
    any |= readIf(node["z_min_m"], q.z_min_m);
    any |= readIf(node["z_max_m"], q.z_max_m);
    any |= readIf(node["dist_ratio_z"], q.dist_ratio_z);
    any |= readIf(node["z_log_ks"], q.z_log_ks);
    any |= readIf(node["z_band_min"], q.z_band_min);
    const cv::FileNode bands = node["z_bands"];
    if (!bands.empty() && bands.isSeq()) {
        q.z_bands.clear();
        for (cv::FileNodeIterator it = bands.begin(); it != bands.end(); ++it)
            q.z_bands.push_back(static_cast<int>(*it));
        any = any || !q.z_bands.empty();
    }
    q.present = any;
}

void readModeQc(const cv::FileNode& node, CalibrationModeQc& q) {
    if (node.empty() || !node.isMap()) return;
    std::string verdict;
    readIf(node["verdict"], verdict);
    q.pass = verdict == "pass";
    const cv::FileNode failed = node["failed"];
    if (!failed.empty() && failed.isSeq())
        for (cv::FileNodeIterator it = failed.begin(); it != failed.end(); ++it)
            q.failed.push_back(static_cast<std::string>(*it));
    readIf(node["views"], q.views);
    readArray(node["rms"], q.rms, 2);
    readArray(node["epipolar_dy"], q.epipolar_dy, 2);
    readArray(node["epipolar_edge"], q.epipolar_edge, 2);
    readIf(node["depth_error_max_pct"], q.depth_error_max_pct);
    readArray(node["coverage"], q.coverage, 2);
    readIf(node["pose_diversity_deg"], q.pose_diversity_deg);
    readArray(node["src_lost_pct"], q.src_lost_pct, 2);
    q.present = !verdict.empty();
}

void readThermal(const cv::FileNode& node, CalibrationThermal& t) {
    if (node.empty() || !node.isMap()) return;
    bool any = false;
    any |= readIf(node["model_profile"], t.model_profile);
    any |= readIf(node["t_cal_c"], t.t_cal_c);
    any |= readIf(node["t_min_c"], t.t_min_c);
    any |= readIf(node["t_max_c"], t.t_max_c);
    any |= readIf(node["samples"], t.samples);
    any |= readIf(node["t_knee_c"], t.t_knee_c);
    any |= readIf(node["t_mid_c"], t.t_mid_c);
    any |= readIf(node["t_upper_c"], t.t_upper_c);
    any |= readIf(node["alpha_f_per_c"], t.alpha_f_per_c);
    any |= readIf(node["dd_slope1_px_per_c"], t.dd_slope1_px_per_c);
    any |= readIf(node["dd_slope2_px_per_c"], t.dd_slope2_px_per_c);
    any |= readIf(node["dd_static_px"], t.dd_static_px);
    any |= readIf(node["reference_fx_px"], t.reference_fx_px);
    any |= readIf(node["dy_slope_px_per_c"], t.dy_slope_px_per_c);
    any |= readIf(node["measured_at"], t.measured_at);
    any |= readIf(node["method"], t.method);
    t.present = any;
}

bool readMode(const cv::FileNode& node, std::size_t index, CalibrationMode& m, std::string* why) {
    const std::string where = "modes[" + std::to_string(index) + "]";
    if (!node.isMap()) return fail(why, where + " is not a map");
    readIf(node["sensor_mode"], m.sensor_mode);
    if (!readArray(node["read"], m.read, 4)) return fail(why, where + ".read needs [x, y, w, h]");
    double rect[5] = {0, 0, 0, 0, 0};
    if (!readArray(node["rect"], rect, 5)) return fail(why, where + ".rect needs [w, h, f, cx, cy]");
    m.rect_width = static_cast<int>(rect[0]); m.rect_height = static_cast<int>(rect[1]);
    m.rect_f = rect[2]; m.rect_cx = rect[3]; m.rect_cy = rect[4];
    readModeQc(node["qc"], m.qc);
    return true;
}

bool readIdentity(const cv::FileStorage& fs, CalibrationIdentity& id, std::string* why) {
    if (!readIf(fs["format_version"], id.format_version))
        return fail(why, "format_version is missing");
    readIf(fs["serial_num"], id.serial_num);
    readIf(fs["stereo_model"], id.stereo_model);
    readIf(fs["calibrated_at"], id.calibrated_at);
    std::string source;
    if (readIf(fs["calibration_source"], source)) {
        if (source == "host_target")        id.source = CalibrationSource::HostFile;
        else if (source == "device_flash")  id.source = CalibrationSource::DeviceFlash;
        else if (source == "device_eeprom") id.source = CalibrationSource::DeviceEeprom;
        else if (source == "estimated")     id.source = CalibrationSource::Estimated;
        else return fail(why, "calibration_source '" + source + "' is not a known value");
    }
    return true;
}

bool parseInto(const cv::FileStorage& fs, StereoCalibration& out, std::string* why) {
    if (!fs.isOpened()) return fail(why, "not a readable document");
    StereoCalibration cal;
    if (!readIdentity(fs, cal.identity, why)) return false;

    std::string model;
    if (!readIf(fs["distortion_model"], model)) return fail(why, "distortion_model is missing");
    if (!parseDistortionModel(model, cal.distortion_model))
        return fail(why, "distortion_model '" + model + "' is not a known value");

    int sensor[2] = {0, 0};
    if (!readArray(fs["sensor"], sensor, 2)) return fail(why, "sensor needs [w, h]");
    cal.sensor_width = sensor[0]; cal.sensor_height = sensor[1];

    const cv::FileNode solve = fs["solve"];
    if (solve.empty() || !solve.isMap()) return fail(why, "solve is missing");
    if (!readArray(solve["window"], cal.solve_window, 4))
        return fail(why, "solve.window needs [x, y, w, h]");
    const int w = cal.solve_window[2], h = cal.solve_window[3];
    if (!readIntrinsics(solve, "left", w, h, cal.left, why)) return false;
    if (!readIntrinsics(solve, "right", w, h, cal.right, why)) return false;
    if (!readMat(solve, "R", 3, 3, cal.R, why)) return false;
    if (!readMat(solve, "T", 3, 1, cal.T, why)) return false;
    if (!readMat(solve, "R1", 3, 3, cal.R1, why)) return false;
    if (!readMat(solve, "R2", 3, 3, cal.R2, why)) return false;
    if (!readIf(solve["baseline_m"], cal.baseline_m)) return fail(why, "solve.baseline_m is missing");
    readQuality(solve["quality"], cal.quality);

    readIf(fs["qc_at"], cal.qc_at);
    readIf(fs["qc_tool"], cal.qc_tool);
    readThermal(fs["thermal"], cal.thermal);

    const cv::FileNode modes = fs["modes"];
    if (modes.empty() || !modes.isSeq()) return fail(why, "modes is missing");
    std::size_t index = 0;
    for (cv::FileNodeIterator it = modes.begin(); it != modes.end(); ++it, ++index) {
        CalibrationMode m;
        if (!readMode(*it, index, m, why)) return false;
        cal.modes.push_back(m);
    }

    if (cal.identity.format_version >= kFormatVersionCorrection) {
        const cv::FileNode node = fs["correction"];
        if (node.empty() || !node.isMap())
            return fail(why, "format_version 2 needs a correction block");
        CalibrationCorrection& k = cal.correction;
        if (!readIf(node["pitch_rad"], k.value.pitch_rad) || !readIf(node["roll_rad"], k.value.roll_rad) ||
            !readIf(node["vscale"], k.value.vscale))
            return fail(why, "correction needs pitch_rad, roll_rad and vscale");
        readIf(node["measured_at"], k.measured_at);
        readIf(node["method"], k.method);
        readIf(node["samples"], k.samples);
        readIf(node["dy_rms_before"], k.dy_rms_before);
        readIf(node["dy_rms_after"], k.dy_rms_after);
        readIf(node["dy_median_before"], k.dy_median_before);
        readIf(node["dy_median_after"], k.dy_median_after);
        readIf(node["dy_p95_before"], k.dy_p95_before);
        readIf(node["dy_p95_after"], k.dy_p95_after);
        k.present = true;
    }

    if (!validateStereoCalibration(cal, why)) return false;
    out = std::move(cal);
    return true;
}

// (R2 * T).x: the baseline along the rectified x axis, with its sign. P2[0][3]
// is f times this, Q[3][2] is minus its inverse.
double rectifiedBaseline(const StereoCalibration& c) {
    return c.R2[0] * c.T[0] + c.R2[1] * c.T[1] + c.R2[2] * c.T[2];
}

bool inside(const int* win, int x, int y, int w, int h) {
    return win[0] >= x && win[1] >= y && win[2] > 0 && win[3] > 0 &&
           win[0] + win[2] <= x + w && win[1] + win[3] <= y + h;
}

std::string windowText(const int* r) {
    std::ostringstream s;
    s << r[0] << "," << r[1] << " " << r[2] << "x" << r[3];
    return s.str();
}

void writeIdentity(cv::FileStorage& fs, const CalibrationIdentity& id, bool corrected) {
    fs << "format_version" << (corrected ? kFormatVersionCorrection : kFormatVersion);
    fs << "serial_num" << id.serial_num;
    if (!id.stereo_model.empty())  fs << "stereo_model" << id.stereo_model;
    if (!id.calibrated_at.empty()) fs << "calibrated_at" << id.calibrated_at;
    const char* src = nullptr;
    switch (id.source) {
        case CalibrationSource::HostFile:     src = "host_target"; break;
        case CalibrationSource::DeviceFlash:  src = "device_flash"; break;
        case CalibrationSource::DeviceEeprom: src = "device_eeprom"; break;
        case CalibrationSource::Estimated:    src = "estimated"; break;
        case CalibrationSource::Unknown:      break;
    }
    if (src) fs << "calibration_source" << src;
}

template <typename T>
void writeArray(cv::FileStorage& fs, const char* key, const T* v, int n) {
    fs << key << "[:";
    for (int i = 0; i < n; ++i) fs << v[i];
    fs << "]";
}

// Only measured values are written; an absent key cannot be mistaken for a
// reading. CALIBRATION_FORMAT.md section 4.
void writeQuality(cv::FileStorage& fs, const CalibrationQuality& q) {
    fs << "quality" << "{";
    fs << "num_views" << q.num_views;
    if (isQualityMeasured(q.rms_stereo))   fs << "rms_stereo" << q.rms_stereo;
    if (isQualityMeasured(q.z_min_m))      fs << "z_min_m" << q.z_min_m;
    if (isQualityMeasured(q.z_max_m))      fs << "z_max_m" << q.z_max_m;
    if (isQualityMeasured(q.dist_ratio_z)) fs << "dist_ratio_z" << q.dist_ratio_z;
    if (isQualityMeasured(q.z_log_ks))     fs << "z_log_ks" << q.z_log_ks;
    if (isQualityMeasured(q.z_band_min))   fs << "z_band_min" << q.z_band_min;
    if (!q.z_bands.empty()) writeArray(fs, "z_bands", q.z_bands.data(), static_cast<int>(q.z_bands.size()));
    fs << "}";
}

void writePair(cv::FileStorage& fs, const char* key, const double* v) {
    if (isQualityMeasured(v[0]) || isQualityMeasured(v[1])) writeArray(fs, key, v, 2);
}

void writeModeQc(cv::FileStorage& fs, const CalibrationModeQc& q) {
    fs << "qc" << "{";
    fs << "verdict" << (q.pass ? "pass" : "fail");
    fs << "failed" << "[:";
    for (const std::string& f : q.failed) fs << f;
    fs << "]";
    if (q.views >= 0) fs << "views" << q.views;
    writePair(fs, "rms", q.rms);
    writePair(fs, "epipolar_dy", q.epipolar_dy);
    writePair(fs, "epipolar_edge", q.epipolar_edge);
    if (isQualityMeasured(q.depth_error_max_pct)) fs << "depth_error_max_pct" << q.depth_error_max_pct;
    writePair(fs, "coverage", q.coverage);
    if (isQualityMeasured(q.pose_diversity_deg)) fs << "pose_diversity_deg" << q.pose_diversity_deg;
    writePair(fs, "src_lost_pct", q.src_lost_pct);
    fs << "}";
}

void writeBody(cv::FileStorage& fs, const StereoCalibration& c) {
    writeIdentity(fs, c.identity, c.correction.present);
    fs << "distortion_model" << toString(c.distortion_model);
    const int sensor[2] = {c.sensor_width, c.sensor_height};
    writeArray(fs, "sensor", sensor, 2);

    fs << "solve" << "{";
    writeArray(fs, "window", c.solve_window, 4);
    fs << "left_K" << toK(c.left);
    fs << "left_D" << toMat(c.left.dist, 1, c.left.num_dist);
    fs << "right_K" << toK(c.right);
    fs << "right_D" << toMat(c.right.dist, 1, c.right.num_dist);
    fs << "R" << toMat(c.R, 3, 3);
    fs << "T" << toMat(c.T, 3, 1);
    fs << "baseline_m" << c.baseline_m;
    fs << "R1" << toMat(c.R1, 3, 3);
    fs << "R2" << toMat(c.R2, 3, 3);
    if (c.quality.present) writeQuality(fs, c.quality);
    fs << "}";

    if (!c.qc_at.empty())   fs << "qc_at" << c.qc_at;
    if (!c.qc_tool.empty()) fs << "qc_tool" << c.qc_tool;

    if (c.thermal.present) {
        const CalibrationThermal& th = c.thermal;
        fs << "thermal" << "{";
        if (!th.model_profile.empty()) fs << "model_profile" << th.model_profile;
        if (isThermalTempSet(th.t_cal_c)) fs << "t_cal_c" << th.t_cal_c;
        if (isThermalTempSet(th.t_min_c)) fs << "t_min_c" << th.t_min_c;
        if (isThermalTempSet(th.t_max_c)) fs << "t_max_c" << th.t_max_c;
        if (th.samples >= 0) fs << "samples" << th.samples;
        if (isThermalTempSet(th.t_knee_c)) fs << "t_knee_c" << th.t_knee_c;
        if (isThermalTempSet(th.t_mid_c)) fs << "t_mid_c" << th.t_mid_c;
        if (isThermalTempSet(th.t_upper_c)) fs << "t_upper_c" << th.t_upper_c;
        const bool has_curve =
            th.reference_fx_px > 0.0 || th.alpha_f_per_c != 0.0 ||
            th.dd_slope1_px_per_c != 0.0 || th.dd_slope2_px_per_c != 0.0 ||
            th.dd_static_px != 0.0 || th.dy_slope_px_per_c != 0.0;
        if (has_curve) {
            fs << "alpha_f_per_c" << th.alpha_f_per_c;
            fs << "dd_slope1_px_per_c" << th.dd_slope1_px_per_c;
            if (isThermalTempSet(th.t_mid_c) || th.dd_slope2_px_per_c != 0.0)
                fs << "dd_slope2_px_per_c" << th.dd_slope2_px_per_c;
            fs << "dd_static_px" << th.dd_static_px;
            fs << "reference_fx_px" << th.reference_fx_px;
            fs << "dy_slope_px_per_c" << th.dy_slope_px_per_c;
        }
        if (!th.measured_at.empty()) fs << "measured_at" << th.measured_at;
        if (!th.method.empty())      fs << "method" << th.method;
        fs << "}";
    }

    if (c.correction.present) {
        const CalibrationCorrection& k = c.correction;
        fs << "correction" << "{";
        fs << "pitch_rad" << k.value.pitch_rad;
        fs << "roll_rad" << k.value.roll_rad;
        fs << "vscale" << k.value.vscale;
        if (!k.measured_at.empty()) fs << "measured_at" << k.measured_at;
        if (!k.method.empty())      fs << "method" << k.method;
        if (k.samples >= 0)         fs << "samples" << k.samples;
        if (isQualityMeasured(k.dy_rms_before)) fs << "dy_rms_before" << k.dy_rms_before;
        if (isQualityMeasured(k.dy_rms_after))  fs << "dy_rms_after" << k.dy_rms_after;
        if (isQualityMeasured(k.dy_median_before)) fs << "dy_median_before" << k.dy_median_before;
        if (isQualityMeasured(k.dy_median_after))  fs << "dy_median_after" << k.dy_median_after;
        if (isQualityMeasured(k.dy_p95_before)) fs << "dy_p95_before" << k.dy_p95_before;
        if (isQualityMeasured(k.dy_p95_after))  fs << "dy_p95_after" << k.dy_p95_after;
        fs << "}";
    }

    fs << "modes" << "[";
    for (const CalibrationMode& m : c.modes) {
        fs << "{";
        fs << "sensor_mode" << m.sensor_mode;
        writeArray(fs, "read", m.read, 4);
        fs << "rect" << "[:" << m.rect_width << m.rect_height << m.rect_f << m.rect_cx << m.rect_cy << "]";
        if (m.qc.present) writeModeQc(fs, m.qc);
        fs << "}";
    }
    fs << "]";
}

} // namespace

bool validateStereoCalibration(const StereoCalibration& c, std::string* why) {
    if (c.identity.format_version != 0 && c.identity.format_version != kFormatVersion &&
        c.identity.format_version != kFormatVersionCorrection)
        return fail(why, "format_version " + std::to_string(c.identity.format_version) +
                             " is not " + std::to_string(kFormatVersion) + " or " +
                             std::to_string(kFormatVersionCorrection));
    if (c.correction.present) {
        const RectifyCorrection& v = c.correction.value;
        if (!std::isfinite(v.pitch_rad) || !std::isfinite(v.roll_rad) || !std::isfinite(v.vscale))
            return fail(why, "correction is not finite");
        if (!rectifyCorrectionWithinLimits(v))
            return fail(why, "correction is too large to be drift (limit 3 deg, 5 %); recalibrate the rig");
    }
    if (c.identity.serial_num.empty()) return fail(why, "serial_num is empty");
    if (c.sensor_width <= 0 || c.sensor_height <= 0) return fail(why, "sensor size is not positive");
    if (!inside(c.solve_window, 0, 0, c.sensor_width, c.sensor_height))
        return fail(why, "solve.window " + windowText(c.solve_window) + " is outside the sensor");

    const int need = distCount(c.distortion_model);
    for (const CameraIntrinsics* cam : {&c.left, &c.right}) {
        if (!(cam->fx > 0.0) || !(cam->fy > 0.0)) return fail(why, "focal length is not positive");
        if (cam->width != c.solve_window[2] || cam->height != c.solve_window[3])
            return fail(why, "intrinsics size differs from solve.window");
        if (need > 0 && cam->num_dist != need)
            return fail(why, std::string("D has ") + std::to_string(cam->num_dist) + " terms but " +
                                 toString(c.distortion_model) + " needs " + std::to_string(need));
    }
    if (!(c.baseline_m > 0.0)) return fail(why, "baseline_m is not positive");
    const double tx = rectifiedBaseline(c);
    if (std::fabs(tx) < 1e-6) return fail(why, "R2*T has no x component; the rig has no baseline");
    // T and baseline_m are both metres, so they must agree. This is what used to
    // catch a millimetre file through P2; with P2 derived it is checked at source.
    const double tn = std::sqrt(c.T[0] * c.T[0] + c.T[1] * c.T[1] + c.T[2] * c.T[2]);
    if (std::fabs(tn - c.baseline_m) > 0.1 * c.baseline_m)
        return fail(why, "|T| is " + std::to_string(tn) + " but baseline_m is " +
                             std::to_string(c.baseline_m) +
                             (tn > 500.0 * c.baseline_m ? "; T looks like millimetres" : ""));

    if (c.modes.empty()) return fail(why, "no modes");
    for (std::size_t i = 0; i < c.modes.size(); ++i) {
        const CalibrationMode& m = c.modes[i];
        const std::string where = "modes[" + std::to_string(i) + "] (" + windowText(m.read) + ")";
        if (!inside(m.read, 0, 0, c.sensor_width, c.sensor_height))
            return fail(why, where + ": read window is outside the sensor");
        // The distortion model has seen nothing outside the solve's window, and
        // a polynomial extrapolated past its data is where it folds.
        if (!inside(m.read, c.solve_window[0], c.solve_window[1], c.solve_window[2], c.solve_window[3]))
            return fail(why, where + ": read window is outside solve.window " + windowText(c.solve_window));
        if (m.rect_width <= 0 || m.rect_height <= 0 || !(m.rect_f > 0.0))
            return fail(why, where + ": rect is not a valid frame");
        for (std::size_t j = 0; j < i; ++j) {
            const CalibrationMode& o = c.modes[j];
            if (std::equal(m.read, m.read + 4, o.read) && m.rect_width == o.rect_width &&
                m.rect_height == o.rect_height)
                return fail(why, where + ": same read window and output size as modes[" +
                                     std::to_string(j) + "]");
        }
    }
    return true;
}

int findCalibrationMode(const StereoCalibration& c, const CalibrationModeQuery& q) {
    int found = kNoCalibrationMode;
    for (std::size_t i = 0; i < c.modes.size(); ++i) {
        const CalibrationMode& m = c.modes[i];
        if (q.sensor_mode >= 0 && m.sensor_mode != q.sensor_mode) continue;
        if (q.read_x >= 0 && m.read[0] != q.read_x) continue;
        if (q.read_y >= 0 && m.read[1] != q.read_y) continue;
        if (q.read_w > 0 && m.read[2] != q.read_w) continue;
        if (q.read_h > 0 && m.read[3] != q.read_h) continue;
        if (q.out_w > 0 && m.rect_width != q.out_w) continue;
        if (q.out_h > 0 && m.rect_height != q.out_h) continue;
        if (found != kNoCalibrationMode) return kAmbiguousCalibrationMode;
        found = static_cast<int>(i);
    }
    return found;
}

bool expandCalibrationMode(const StereoCalibration& c, std::size_t index, StereoRectifyParams& out) {
    if (index >= c.modes.size()) return false;
    const CalibrationMode& m = c.modes[index];
    const double dx = c.solve_window[0] - m.read[0];
    const double dy = c.solve_window[1] - m.read[1];

    StereoRectifyParams p;
    p.left = c.left;
    p.right = c.right;
    for (CameraIntrinsics* cam : {&p.left, &p.right}) {
        cam->cx += dx; cam->cy += dy;
        cam->width = m.read[2]; cam->height = m.read[3];
    }
    std::copy(c.R, c.R + 9, p.R);
    std::copy(c.T, c.T + 3, p.T);
    std::copy(c.R1, c.R1 + 9, p.R1);
    std::copy(c.R2, c.R2 + 9, p.R2);
    p.baseline_m = c.baseline_m;

    const double f = m.rect_f, cx = m.rect_cx, cy = m.rect_cy;
    // From the solve's own R2: a correction re-aims the right eye's rows, and
    // the baseline the depth scale rests on stays the one that was measured.
    const double tx = rectifiedBaseline(c);
    const double P[12] = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    std::copy(P, P + 12, p.P1);
    std::copy(P, P + 12, p.P2);
    p.P2[3] = f * tx;
    const double Q[16] = {1, 0, 0, -cx, 0, 1, 0, -cy, 0, 0, 0, f, 0, 0, -1.0 / tx, 0};
    std::copy(Q, Q + 16, p.Q);

    p.rect_width = m.rect_width;
    p.rect_height = m.rect_height;
    p.distortion_model = c.distortion_model;
    p.identity = c.identity;
    p.quality = c.quality;
    p.qc = m.qc;
    p.sensor_mode = m.sensor_mode;
    std::copy(m.read, m.read + 4, p.read);
    p.thermal = c.thermal;
    if (c.correction.present) p = applyRectifyCorrection(p, c.correction.value);
    out = p;
    return true;
}

std::string describeCalibrationModes(const StereoCalibration& c) {
    std::ostringstream s;
    for (std::size_t i = 0; i < c.modes.size(); ++i) {
        const CalibrationMode& m = c.modes[i];
        if (i) s << "; ";
        s << m.rect_width << "x" << m.rect_height << " [mode " << m.sensor_mode << ", read "
          << windowText(m.read) << ", qc " << (!m.qc.present ? "none" : m.qc.pass ? "pass" : "fail")
          << "]";
    }
    return s.str();
}

bool selectStereoRectifyParams(const StereoCalibration& c, const CalibrationModeQuery& q,
                               StereoRectifyParams& out, std::string* why) {
    const int index = findCalibrationMode(c, q);
    if (index == kAmbiguousCalibrationMode)
        return fail(why, "more than one mode matches; the file carries: " + describeCalibrationModes(c));
    if (index == kNoCalibrationMode)
        return fail(why, "no mode matches; the file carries: " + describeCalibrationModes(c));
    return expandCalibrationMode(c, static_cast<std::size_t>(index), out);
}

const char* toString(DistortionModel model) {
    switch (model) {
        case DistortionModel::PlumbBob:           return "plumb_bob";
        case DistortionModel::RationalPolynomial: return "rational_polynomial";
        case DistortionModel::Equidistant:        return "equidistant";
        case DistortionModel::None:               break;
    }
    return "none";
}

bool parseDistortionModel(const std::string& name, DistortionModel& out) {
    if (name == "none")                { out = DistortionModel::None; return true; }
    if (name == "plumb_bob")           { out = DistortionModel::PlumbBob; return true; }
    if (name == "rational_polynomial") { out = DistortionModel::RationalPolynomial; return true; }
    if (name == "equidistant")         { out = DistortionModel::Equidistant; return true; }
    return false;
}

// FileStorage throws on a document that is not in its format, and these return
// bool -- a caller testing whether something is a calibration should get false,
// not a terminate(). It matters most on the path that decides whether something
// may be written to a module's EEPROM.
bool loadStereoCalibrationYaml(const std::string& path, StereoCalibration& out, std::string* why) {
    try {
        cv::FileStorage fs(path, cv::FileStorage::READ);
        return parseInto(fs, out, why);
    } catch (const cv::Exception& e) {
        return fail(why, std::string("not a readable document (") + e.msg + ")");
    }
}

bool parseStereoCalibrationYaml(const std::string& text, StereoCalibration& out, std::string* why) {
    try {
        cv::FileStorage fs(text, cv::FileStorage::READ | cv::FileStorage::MEMORY);
        return parseInto(fs, out, why);
    } catch (const cv::Exception& e) {
        return fail(why, std::string("not a readable document (") + e.msg + ")");
    }
}

bool saveStereoCalibrationYaml(const std::string& path, const StereoCalibration& cal, std::string* why) {
    if (!validateStereoCalibration(cal, why)) return false;
    try {
        cv::FileStorage fs(path, cv::FileStorage::WRITE);
        if (!fs.isOpened()) return fail(why, "cannot open " + path + " for writing");
        writeBody(fs, cal);
        fs.release();
        return true;
    } catch (const cv::Exception& e) {
        return fail(why, e.msg);
    }
}

std::string emitStereoCalibrationYaml(const StereoCalibration& cal, std::string* why) {
    if (!validateStereoCalibration(cal, why)) return {};
    try {
        cv::FileStorage fs(".yaml", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
        if (!fs.isOpened()) return {};
        writeBody(fs, cal);
        return fs.releaseAndGetString();
    } catch (const cv::Exception& e) {
        fail(why, e.msg);
        return {};
    }
}

int findCalibrationModeOf(const StereoCalibration& cal, const StereoRectifyParams& params) {
    // Relative to the size of what is compared: the two may have been through
    // text and back once more than each other.
    const auto close = [](const double* a, const double* b, int n) {
        for (int i = 0; i < n; ++i)
            if (std::fabs(a[i] - b[i]) > 1e-7 * std::max(1.0, std::fabs(a[i]))) return false;
        return true;
    };
    for (std::size_t i = 0; i < cal.modes.size(); ++i) {
        StereoRectifyParams p;
        if (!expandCalibrationMode(cal, i, p)) continue;
        if (p.left.width != params.left.width || p.left.height != params.left.height ||
            p.outputWidth() != params.outputWidth() || p.outputHeight() != params.outputHeight())
            continue;
        if (close(p.R1, params.R1, 9) && close(p.R2, params.R2, 9) && close(p.P1, params.P1, 12) &&
            close(p.P2, params.P2, 12))
            return static_cast<int>(i);
    }
    return kNoCalibrationMode;
}

bool rectifyCorrectionWithinLimits(const RectifyCorrection& v) {
    return std::fabs(v.pitch_rad) <= kCorrectionMaxAngleRad && std::fabs(v.roll_rad) <= kCorrectionMaxAngleRad &&
           std::fabs(v.vscale) <= kCorrectionMaxScale;
}

} // namespace cndcam
