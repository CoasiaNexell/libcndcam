// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/depth_capabilities.hpp"
#include "cndcam/thermal_model.hpp"
#include "esp876_depth.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <utility>
#include <vector>

namespace cndcam {
namespace esp876 {

inline constexpr std::size_t kZ14LutEntries = 16384;   // 14-bit [0, 16383] mm

// Reserved unused tail inside eSP876 Factory slot-0 calibration log (4096 B).
// Vendor CalibLog occupies bytes [0..~1301]; [3840..4095] stays 0x00 across
// factory provisioning and eSPCalibrator runs.
inline constexpr std::uint32_t kFlashThermalRecordOffset = 3840;
inline constexpr std::size_t   kFlashThermalRecordSize = 64;
inline constexpr std::size_t   kFlashThermalRecordV2Size = 80;
inline constexpr std::size_t   kFlashThermalRecordMaxSize = kFlashThermalRecordV2Size;
inline constexpr char          kFlashThermalMagic[8] = {'C', 'N', 'D', 'T', 'H', 'R', 'M', '1'};
inline constexpr std::uint16_t kFlashThermalVersion = 1;
inline constexpr std::uint16_t kFlashThermalVersion2 = 2;

using cndcam::thermal::ThermalRuntimeState;
using cndcam::thermal::clampTemperature;
using cndcam::thermal::updateEmaTemperature;
using cndcam::thermal::rawThermalFocalScale;
using cndcam::thermal::thermalFocalScale;
using cndcam::thermal::thermalResolutionScale;
using cndcam::thermal::hasSecondThermalSegment;
using cndcam::thermal::thermalDisparityShift1280Px;
using cndcam::thermal::thermalDisparityShiftPx;

inline double applyDistanceLutMm(double z_mm,
                                 const std::vector<std::pair<double, double>>& lut) {
    if (lut.empty() || !std::isfinite(z_mm) || z_mm <= 0.0) return z_mm;
    const double z_m = z_mm * 0.001;
    if (z_m <= lut.front().first) {
        if (lut.front().first > 0.0 && lut.front().second > 0.0)
            return z_mm * (lut.front().second / lut.front().first);
        return z_mm;
    }
    for (std::size_t i = 1; i < lut.size(); ++i) {
        const auto& a = lut[i - 1];
        const auto& b = lut[i];
        if (z_m <= b.first && b.first > a.first) {
            const double alpha = (z_m - a.first) / (b.first - a.first);
            return (a.second + alpha * (b.second - a.second)) * 1000.0;
        }
    }
    const auto& last = lut.back();
    if (last.first > 0.0 && last.second > 0.0)
        return z_mm * (last.second / last.first);
    return z_mm;
}

/// Core scalar conversion with explicit focal_scale and disparity shift (px).
inline std::uint16_t compensateFromDisparityExplicitPx(double raw_disparity_px,
                                                       double fx0_px,
                                                       double baseline_m,
                                                       double focal_scale,
                                                       double dd_px,
                                                       const ThermalDepthConfig& m) {
    if (!(raw_disparity_px > 0.0) || !(fx0_px > 0.0) || !(baseline_m > 0.0)) return 0;
    const double d_true = raw_disparity_px - dd_px;
    if (!(d_true > 0.0)) return 0;

    double z_mm = (fx0_px * focal_scale * baseline_m * 1000.0) / d_true;
    if (m.enabled && !m.distance_lut.empty())
        z_mm = applyDistanceLutMm(z_mm, m.distance_lut);
    if (!std::isfinite(z_mm) || z_mm < 1.0 || z_mm >= 16383.0) return 0;
    return static_cast<std::uint16_t>(z_mm + 0.5);
}

/// Core scalar conversion shared by both D11/D8 zd_table and Z14 lookup tables.
/// Returns compensated depth in millimetres clamped to [1, 16382], or 0 when
/// invalid/out-of-range.
inline std::uint16_t compensateFromDisparityPx(double raw_disparity_px,
                                               double fx0_px,
                                               double baseline_m,
                                               double temp_c,
                                               const ThermalDepthConfig& m) {
    const double focal_scale = thermalFocalScale(temp_c, m);
    const double dd_px = thermalDisparityShiftPx(fx0_px, temp_c, m);
    return compensateFromDisparityExplicitPx(raw_disparity_px, fx0_px, baseline_m,
                                             focal_scale, dd_px, m);
}

inline void buildCompensatedZdTableWithParams(double fx0_px,
                                              double baseline_m,
                                              double focal_scale,
                                              double dd_1280_px,
                                              const ThermalDepthConfig& m,
                                              std::vector<std::uint8_t>& out) {
    out.assign(kZdTableBytes, 0);
    if (!(fx0_px > 0.0) || !(baseline_m > 0.0)) return;
    const double dd_px = m.enabled ? (thermalResolutionScale(fx0_px, m) * dd_1280_px) : 0.0;
    const double fscale = m.enabled ? std::clamp(focal_scale, 0.5, 2.0) : 1.0;
    for (std::size_t code = 2; code < kZdTableEntries; ++code) {
        const double d_raw = static_cast<double>(code - 1) / 8.0;
        const std::uint16_t v = compensateFromDisparityExplicitPx(
            d_raw, fx0_px, baseline_m, fscale, dd_px, m);
        out[code * 2] = static_cast<std::uint8_t>(v >> 8);
        out[code * 2 + 1] = static_cast<std::uint8_t>(v & 0xFF);
    }
}

/// Builds a 2048-entry, 14-bit BIG-endian eSP876 ZD lookup table with thermal
/// and disparity compensation baked in (zero per-pixel runtime overhead for
/// D11/D8 disparity modes).
inline void buildCompensatedZdTable(double fx0_px,
                                    double baseline_m,
                                    double temp_c,
                                    const ThermalDepthConfig& m,
                                    std::vector<std::uint8_t>& out) {
    buildCompensatedZdTableWithParams(fx0_px, baseline_m, thermalFocalScale(temp_c, m),
                                      thermalDisparityShift1280Px(temp_c, m), m, out);
}

inline void buildZ14CompLutWithParams(double fx0_px,
                                      double baseline_m,
                                      double focal_scale,
                                      double dd_1280_px,
                                      const ThermalDepthConfig& m,
                                      std::vector<std::uint16_t>& out) {
    out.assign(kZ14LutEntries, 0);
    const bool identity = !m.enabled || !(fx0_px > 0.0) || !(baseline_m > 0.0);
    if (identity) {
        for (std::size_t z = 1; z < kZ14LutEntries; ++z)
            out[z] = static_cast<std::uint16_t>(z);
        return;
    }
    const double dd_px = thermalResolutionScale(fx0_px, m) * dd_1280_px;
    const double fscale = std::clamp(focal_scale, 0.5, 2.0);
    const double numerator_mm = fx0_px * baseline_m * 1000.0;
    for (std::size_t z = 1; z < kZ14LutEntries; ++z) {
        const double d_raw = numerator_mm / static_cast<double>(z);
        out[z] = compensateFromDisparityExplicitPx(d_raw, fx0_px, baseline_m, fscale, dd_px, m);
    }
}

/// Builds a 16384-entry LUT mapping raw hardware Z14 millimetres [0, 16383]
/// to temperature- and disparity-compensated millimetres.
inline void buildZ14CompLut(double fx0_px,
                            double baseline_m,
                            double temp_c,
                            const ThermalDepthConfig& m,
                            std::vector<std::uint16_t>& out) {
    buildZ14CompLutWithParams(fx0_px, baseline_m, thermalFocalScale(temp_c, m),
                              thermalDisparityShift1280Px(temp_c, m), m, out);
}

/// In-place remapping of a Z16 frame decoded from hardware Z14 millimetres.
inline void applyZ14CompLut(std::uint16_t* depth_mm,
                            std::size_t pixel_count,
                            const std::vector<std::uint16_t>& lut) {
    if (!depth_mm || lut.size() < kZ14LutEntries) return;
    for (std::size_t i = 0; i < pixel_count; ++i) {
        const std::uint16_t v = depth_mm[i];
        depth_mm[i] = (v < kZ14LutEntries) ? lut[v] : 0;
    }
}

/// Updates dd_static_1280_px (1-point zeroing) so an observed `measured_m`
/// at `temp_c` maps to `ground_truth_m`.
inline bool solveStaticDisparityOffsetPx(double ground_truth_m,
                                         double measured_m,
                                         double fx0_px,
                                         double baseline_m,
                                         double temp_c,
                                         const ThermalDepthConfig& m,
                                         double& out_dd_static_px) {
    if (!(ground_truth_m > 0.0) || !(measured_m > 0.0) ||
        !(fx0_px > 0.0) || !(baseline_m > 0.0)) {
        return false;
    }
    const double eff_fx = fx0_px * thermalFocalScale(temp_c, m);
    const double res_scale = thermalResolutionScale(fx0_px, m);
    if (!(res_scale > 0.0)) return false;

    const double d_meas = (eff_fx * baseline_m) / measured_m;
    const double d_gt = (eff_fx * baseline_m) / ground_truth_m;
    out_dd_static_px = m.dd_static_1280_px + (d_meas - d_gt) / res_scale;
    return std::isfinite(out_dd_static_px);
}

/// Records one calibration observation (`ground_truth_m`, `measured_m` observed
/// under `active_cfg` at `temp_c`), solving for the total 1280px disparity shift
/// relative to uncompensated hardware output so two points at different
/// temperatures can later be fit together cleanly.
inline bool captureThermalCalibrationPoint(double ground_truth_m,
                                           double measured_m,
                                           double fx0_px,
                                           double baseline_m,
                                           double temp_c,
                                           const ThermalDepthConfig& active_cfg,
                                           ThermalCalibrationPoint& out_pt) {
    out_pt = ThermalCalibrationPoint{};
    if (!(ground_truth_m > 0.0) || !(measured_m > 0.0) ||
        !(fx0_px > 0.0) || !(baseline_m > 0.0) || !std::isfinite(temp_c)) {
        return false;
    }
    const double res_scale = thermalResolutionScale(fx0_px, active_cfg);
    if (!(res_scale > 0.0)) return false;

    const double cur_fscale = thermalFocalScale(temp_c, active_cfg);
    const double cur_dd_px = thermalDisparityShiftPx(fx0_px, temp_c, active_cfg);
    const double d_raw = (fx0_px * cur_fscale * baseline_m) / measured_m + cur_dd_px;

    const double target_fscale = rawThermalFocalScale(temp_c, active_cfg);
    const double d_target = (fx0_px * target_fscale * baseline_m) / ground_truth_m;

    const double req_dd_1280 = (d_raw - d_target) / res_scale;
    if (!std::isfinite(req_dd_1280)) return false;

    out_pt.valid = true;
    out_pt.temperature_c = temp_c;
    out_pt.ground_truth_m = ground_truth_m;
    out_pt.measured_m = measured_m;
    out_pt.disparity_req_1280_px = req_dd_1280;
    return true;
}

/// Solves per-unit two-point P1/P2 bounded linear parameters (`t_knee_c = P1`,
/// `t_upper_c = P2`, `dd_slope1_px_per_c`, `dd_static_1280_px`) from two
/// `ThermalCalibrationPoint`s separated by at least 3.0 degC.
inline bool solveThermalTwoPointCalibration(const ThermalCalibrationPoint& p1,
                                            const ThermalCalibrationPoint& p2,
                                            ThermalDepthConfig& in_out_cfg,
                                            std::string* why = nullptr) {
    auto fail = [&](const char* msg) {
        if (why) *why = msg;
        return false;
    };
    if (!p1.valid || !p2.valid || !std::isfinite(p1.temperature_c) ||
        !std::isfinite(p2.temperature_c) || !std::isfinite(p1.disparity_req_1280_px) ||
        !std::isfinite(p2.disparity_req_1280_px)) {
        return fail("invalid thermal calibration point(s)");
    }
    const double t1 = clampTemperature(p1.temperature_c, in_out_cfg);
    const double t2 = clampTemperature(p2.temperature_c, in_out_cfg);
    if (std::abs(t2 - t1) < 3.0)
        return fail("temperature separation |T2 - T1| must be at least 3.0 degC");

    const bool p1_first = (t1 < t2);
    const double lo_t = p1_first ? t1 : t2;
    const double hi_t = p1_first ? t2 : t1;
    const double lo_dd = p1_first ? p1.disparity_req_1280_px : p2.disparity_req_1280_px;
    const double hi_dd = p1_first ? p2.disparity_req_1280_px : p1.disparity_req_1280_px;

    const double s1 = (hi_dd - lo_dd) / (hi_t - lo_t);
    if (!std::isfinite(s1) || std::abs(s1) > 0.5)
        return fail("solved thermal slope outside plausible physical range");

    in_out_cfg.enabled = true;
    in_out_cfg.t_knee_c = lo_t;
    in_out_cfg.t_upper_c = hi_t;
    in_out_cfg.dd_slope1_px_per_c = s1;
    // Zero static offset at t_cal so capture setup distance error does not bias dd_static_1280_px.
    in_out_cfg.dd_static_1280_px = 0.0;
    return true;
}

// --- Flash record encoding ("CNDTHRM1" 64 B v1 @ 3840) ---------------------

namespace detail {

inline std::uint32_t crc32Ieee(const std::uint8_t* data, std::size_t len) {
    std::uint32_t crc = 0xFFFFFFFFu;
    for (std::size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
    }
    return ~crc;
}

inline void putLe16(std::uint8_t* p, std::uint16_t v) {
    p[0] = static_cast<std::uint8_t>(v & 0xFFu);
    p[1] = static_cast<std::uint8_t>((v >> 8) & 0xFFu);
}

inline void putLe32(std::uint8_t* p, std::uint32_t v) {
    for (int k = 0; k < 4; ++k) p[k] = static_cast<std::uint8_t>((v >> (8 * k)) & 0xFFu);
}

inline void putLeF32(std::uint8_t* p, float f) {
    std::uint32_t u = 0;
    std::memcpy(&u, &f, sizeof(u));
    putLe32(p, u);
}

inline void putLeF64(std::uint8_t* p, double d) {
    std::uint64_t u = 0;
    std::memcpy(&u, &d, sizeof(u));
    for (int k = 0; k < 8; ++k) p[k] = static_cast<std::uint8_t>((u >> (8 * k)) & 0xFFu);
}

inline std::uint16_t getLe16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
}

inline std::uint32_t getLe32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) | (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) | (static_cast<std::uint32_t>(p[3]) << 24);
}

inline float getLeF32(const std::uint8_t* p) {
    const std::uint32_t u = getLe32(p);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

inline double getLeF64(const std::uint8_t* p) {
    std::uint64_t u = 0;
    for (int k = 0; k < 8; ++k) u |= (static_cast<std::uint64_t>(p[k]) << (8 * k));
    double d = 0.0;
    std::memcpy(&d, &u, sizeof(d));
    return d;
}

inline bool isErasedOrBlank(const std::uint8_t* data, std::size_t len) {
    for (std::size_t i = 0; i < len; ++i)
        if (data[i] != 0x00 && data[i] != 0xFF) return false;
    return true;
}

} // namespace detail

inline void encodeThermalFlashRecordV1(const ThermalDepthConfig& cfg,
                                       std::uint8_t out[kFlashThermalRecordSize]) {
    std::memset(out, 0, kFlashThermalRecordSize);
    std::memcpy(out, kFlashThermalMagic, sizeof(kFlashThermalMagic));
    detail::putLe16(out + 8, kFlashThermalVersion);
    detail::putLe16(out + 10, cfg.enabled ? 1u : 0u);
    detail::putLe32(out + 12, static_cast<std::uint32_t>(cfg.profile));
    detail::putLeF64(out + 16, cfg.t_cal_c);
    detail::putLeF64(out + 24, cfg.t_knee_c);
    detail::putLeF64(out + 32, cfg.alpha_f_per_c);
    detail::putLeF64(out + 40, cfg.dd_slope1_px_per_c);
    detail::putLeF64(out + 48, cfg.dd_static_1280_px);
    detail::putLeF32(out + 56, static_cast<float>(cfg.t_upper_c));
    detail::putLe32(out + 60, detail::crc32Ieee(out, 60));
}

inline void encodeThermalFlashRecord(const ThermalDepthConfig& cfg,
                                     std::uint8_t out[kFlashThermalRecordSize]) {
    encodeThermalFlashRecordV1(cfg, out);
}

inline void encodeThermalFlashRecordBlob(const ThermalDepthConfig& cfg,
                                         std::vector<std::uint8_t>& out) {
    if (!hasSecondThermalSegment(cfg)) {
        out.resize(kFlashThermalRecordSize);
        encodeThermalFlashRecordV1(cfg, out.data());
        return;
    }
    out.assign(kFlashThermalRecordV2Size, 0);
    std::memcpy(out.data(), kFlashThermalMagic, sizeof(kFlashThermalMagic));
    detail::putLe16(out.data() + 8, kFlashThermalVersion2);
    detail::putLe16(out.data() + 10, cfg.enabled ? 1u : 0u);
    detail::putLe32(out.data() + 12, static_cast<std::uint32_t>(cfg.profile));
    detail::putLeF64(out.data() + 16, cfg.t_cal_c);
    detail::putLeF64(out.data() + 24, cfg.t_knee_c);
    detail::putLeF64(out.data() + 32, cfg.alpha_f_per_c);
    detail::putLeF64(out.data() + 40, cfg.dd_slope1_px_per_c);
    detail::putLeF64(out.data() + 48, cfg.dd_static_1280_px);
    detail::putLeF32(out.data() + 56, static_cast<float>(cfg.t_upper_c));
    detail::putLeF32(out.data() + 60, static_cast<float>(cfg.t_mid_c));
    detail::putLeF64(out.data() + 64, cfg.dd_slope2_px_per_c);
    detail::putLe32(out.data() + 72, 0u);
    detail::putLe32(out.data() + 76, detail::crc32Ieee(out.data(), 76));
}

inline bool decodeThermalFlashRecord(const std::uint8_t* data,
                                     std::size_t len,
                                     ThermalDepthConfig& in_out_cfg) {
    if (!data || len < kFlashThermalRecordSize) return false;
    if (std::memcmp(data, kFlashThermalMagic, sizeof(kFlashThermalMagic)) != 0) return false;
    const std::uint16_t ver = detail::getLe16(data + 8);
    if (ver == kFlashThermalVersion) {
        if (detail::getLe32(data + 60) != detail::crc32Ieee(data, 60)) return false;
    } else if (ver == kFlashThermalVersion2) {
        if (len < kFlashThermalRecordV2Size) return false;
        if (detail::getLe32(data + 76) != detail::crc32Ieee(data, 76)) return false;
    } else {
        return false;
    }

    const std::uint16_t flags = detail::getLe16(data + 10);
    const double t_cal = detail::getLeF64(data + 16);
    const double t_knee = detail::getLeF64(data + 24);
    const double alpha_f = detail::getLeF64(data + 32);
    const double dd_slope1 = detail::getLeF64(data + 40);
    const double dd_static = detail::getLeF64(data + 48);
    const double t_upper = static_cast<double>(detail::getLeF32(data + 56));
    const double t_mid = (ver == kFlashThermalVersion2) ? static_cast<double>(detail::getLeF32(data + 60)) : 0.0;
    const double dd_slope2 = (ver == kFlashThermalVersion2) ? detail::getLeF64(data + 64) : 0.0;
    if (!std::isfinite(t_cal) || !std::isfinite(t_knee) || !std::isfinite(t_upper) ||
        !std::isfinite(alpha_f) || !std::isfinite(dd_slope1) || !std::isfinite(dd_static) ||
        !std::isfinite(t_mid) || !std::isfinite(dd_slope2) ||
        t_cal < -20.0 || t_cal > 100.0 ||
        t_knee < -20.0 || t_knee > 100.0 ||
        t_upper < -20.0 || t_upper > 100.0 ||
        t_upper <= t_knee ||
        std::abs(alpha_f) > 0.01 ||
        std::abs(dd_slope1) > 0.5 ||
        std::abs(dd_slope2) > 0.5 ||
        std::abs(dd_static) > 10.0) {
        return false;
    }
    if (ver == kFlashThermalVersion2 && (t_mid <= t_knee || t_mid >= t_upper)) {
        return false;
    }

    in_out_cfg.enabled = (flags & 1u) != 0;
    in_out_cfg.t_cal_c = t_cal;
    in_out_cfg.t_knee_c = t_knee;
    in_out_cfg.t_mid_c = t_mid;
    in_out_cfg.t_upper_c = t_upper;
    in_out_cfg.alpha_f_per_c = alpha_f;
    in_out_cfg.dd_slope1_px_per_c = dd_slope1;
    in_out_cfg.dd_slope2_px_per_c = dd_slope2;
    in_out_cfg.dd_static_1280_px = dd_static;
    return true;
}

inline bool patchLogWithThermalRecord(std::vector<std::uint8_t>& log_blob,
                                        const ThermalDepthConfig& cfg,
                                        std::string* why = nullptr) {
    if (!std::isfinite(cfg.t_knee_c) || !std::isfinite(cfg.t_upper_c) ||
        cfg.t_upper_c <= cfg.t_knee_c) {
        if (why) *why = "thermal record requires t_upper_c > t_knee_c";
        return false;
    }
    std::vector<std::uint8_t> rec;
    encodeThermalFlashRecordBlob(cfg, rec);
    const std::size_t end = static_cast<std::size_t>(kFlashThermalRecordOffset) + rec.size();
    if (log_blob.size() < end) {
        if (why) *why = "calibration log file too small for thermal record";
        return false;
    }
    const std::uint8_t* dst = log_blob.data() + kFlashThermalRecordOffset;
    const bool has_magic =
        std::memcmp(dst, kFlashThermalMagic, sizeof(kFlashThermalMagic)) == 0;
    if (!has_magic && !detail::isErasedOrBlank(dst, rec.size())) {
        if (why) *why = "log tail holds unexpected non-zero vendor data; refusing to overwrite";
        return false;
    }
    const std::uint16_t cur_ver = has_magic ? detail::getLe16(dst + 8) : 0u;
    if (rec.size() > kFlashThermalRecordSize && cur_ver != kFlashThermalVersion2) {
        // Ensure extension bytes 64..79 are unused before upgrading a blank or v1 tail to v2.
        if (!detail::isErasedOrBlank(dst + kFlashThermalRecordSize,
                                     rec.size() - kFlashThermalRecordSize)) {
            if (why) *why = "log tail extension bytes hold unexpected data; refusing v2 upgrade";
            return false;
        }
    }
    if (cur_ver == kFlashThermalVersion2 && rec.size() == kFlashThermalRecordSize &&
        log_blob.size() >= static_cast<std::size_t>(kFlashThermalRecordOffset) + kFlashThermalRecordV2Size) {
        // Clear v2 extension tail when writing back a v1 record.
        std::memset(log_blob.data() + kFlashThermalRecordOffset + kFlashThermalRecordSize, 0,
                    kFlashThermalRecordV2Size - kFlashThermalRecordSize);
    }
    std::memcpy(log_blob.data() + kFlashThermalRecordOffset, rec.data(), rec.size());
    return true;
}

inline bool eraseThermalRecordFromLog(std::vector<std::uint8_t>& log_blob,
                                      std::string* why = nullptr) {
    const std::size_t end = static_cast<std::size_t>(kFlashThermalRecordOffset) +
                            kFlashThermalRecordSize;
    if (log_blob.size() < end) {
        if (why) *why = "calibration log file too small";
        return false;
    }
    std::uint8_t* dst = log_blob.data() + kFlashThermalRecordOffset;
    const bool has_magic =
        std::memcmp(dst, kFlashThermalMagic, sizeof(kFlashThermalMagic)) == 0;
    const std::uint16_t cur_ver = has_magic ? detail::getLe16(dst + 8) : 0u;
    const std::size_t clear_len =
        (cur_ver == kFlashThermalVersion2 &&
         log_blob.size() >= static_cast<std::size_t>(kFlashThermalRecordOffset) + kFlashThermalRecordV2Size)
            ? kFlashThermalRecordV2Size
            : kFlashThermalRecordSize;
    if (!has_magic && !detail::isErasedOrBlank(dst, kFlashThermalRecordSize)) {
        if (why) *why = "log tail does not hold a CNDTHRM1 record";
        return false;
    }
    std::memset(dst, 0, clear_len);
    return true;
}

inline std::string formatThermalConfigSummary(const ThermalDepthConfig* cfg) {
    if (!cfg) return "ERASED/BLANK";
    char buf[320];
    if (hasSecondThermalSegment(*cfg)) {
        std::snprintf(buf, sizeof(buf),
                      "enabled=%d slope1=%.6f slope2=%.6f dd_static=%.6f t_cal=%.2f t_knee=%.2f t_mid=%.2f t_upper=%.2f alpha_f=%.6e",
                      cfg->enabled ? 1 : 0,
                      cfg->dd_slope1_px_per_c, cfg->dd_slope2_px_per_c, cfg->dd_static_1280_px,
                      cfg->t_cal_c, cfg->t_knee_c, cfg->t_mid_c, cfg->t_upper_c, cfg->alpha_f_per_c);
    } else {
        std::snprintf(buf, sizeof(buf),
                      "enabled=%d slope1=%.6f dd_static=%.6f t_cal=%.2f t_knee=%.2f t_upper=%.2f alpha_f=%.6e",
                      cfg->enabled ? 1 : 0,
                      cfg->dd_slope1_px_per_c, cfg->dd_static_1280_px,
                      cfg->t_cal_c, cfg->t_knee_c, cfg->t_upper_c, cfg->alpha_f_per_c);
    }
    return std::string(buf);
}

inline std::string describeThermalLogTail(const std::vector<std::uint8_t>& log_blob) {
    if (log_blob.size() < static_cast<std::size_t>(kFlashThermalRecordOffset) + kFlashThermalRecordSize) {
        return "UNAVAILABLE(small)";
    }
    const std::uint8_t* tail = log_blob.data() + kFlashThermalRecordOffset;
    const std::size_t avail = std::min<std::size_t>(
        kFlashThermalRecordMaxSize, log_blob.size() - kFlashThermalRecordOffset);
    ThermalDepthConfig decoded{};
    if (decodeThermalFlashRecord(tail, avail, decoded)) {
        return formatThermalConfigSummary(&decoded);
    }
    if (detail::isErasedOrBlank(tail, kFlashThermalRecordSize)) {
        return "BLANK(no CNDTHRM1)";
    }
    return "NON_BLANK_UNKNOWN";
}

using cndcam::thermal::ThermalEnvOverrideResult;
using cndcam::thermal::applyThermalEnvOverridesWithLookup;
using cndcam::thermal::applyThermalEnvOverrides;

} // namespace esp876
} // namespace cndcam
