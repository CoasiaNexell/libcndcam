// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/depth_capabilities.hpp"
#include "esp876_depth.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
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
inline constexpr char          kFlashThermalMagic[8] = {'C', 'N', 'D', 'T', 'H', 'R', 'M', '1'};
inline constexpr std::uint16_t kFlashThermalVersion = 1;

inline double clampTemperature(double temp_c, const ThermalDepthConfig& m) {
    if (!std::isfinite(temp_c)) return m.t_cal_c;
    const double lo = std::min(m.t_min_clamp_c, m.t_max_clamp_c);
    const double hi = std::max(m.t_min_clamp_c, m.t_max_clamp_c);
    return std::clamp(temp_c, lo, hi);
}

inline double thermalFocalScale(double temp_c, const ThermalDepthConfig& m) {
    if (!m.enabled) return 1.0;
    const double t = clampTemperature(temp_c, m);
    const double s = 1.0 + m.alpha_f_per_c * (t - m.t_cal_c);
    return std::clamp(s, 0.5, 2.0);
}

inline double thermalResolutionScale(double fx0_px, const ThermalDepthConfig& m) {
    if (fx0_px <= 0.0 || m.reference_fx_px <= 0.0) return 1.0;
    return fx0_px / m.reference_fx_px;
}

/// Disparity shift (pixels at fx0_px resolution) to subtract from raw
/// hardware disparity so compensated depth tracks true object distance.
inline double thermalDisparityShiftPx(double fx0_px, double temp_c, const ThermalDepthConfig& m) {
    if (!m.enabled) return 0.0;
    const double t = clampTemperature(temp_c, m);
    const double dt_t = std::max(0.0, t - m.t_knee_c);
    const double dt_cal = std::max(0.0, m.t_cal_c - m.t_knee_c);
    const double dd_verg_1280 =
        m.dd_slope1_px_per_c * (dt_t - dt_cal) +
        m.dd_slope2_px_per_c2 * (dt_t * dt_t - dt_cal * dt_cal);
    return thermalResolutionScale(fx0_px, m) * (m.dd_static_1280_px + dd_verg_1280);
}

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

/// Core scalar conversion shared by both D11/D8 zd_table and Z14 lookup tables.
/// Returns compensated depth in millimetres clamped to [1, 16382], or 0 when
/// invalid/out-of-range.
inline std::uint16_t compensateFromDisparityPx(double raw_disparity_px,
                                               double fx0_px,
                                               double baseline_m,
                                               double temp_c,
                                               const ThermalDepthConfig& m) {
    if (!(raw_disparity_px > 0.0) || !(fx0_px > 0.0) || !(baseline_m > 0.0)) return 0;
    const double focal_scale = thermalFocalScale(temp_c, m);
    const double dd_px = thermalDisparityShiftPx(fx0_px, temp_c, m);
    const double d_true = raw_disparity_px - dd_px;
    if (!(d_true > 0.0)) return 0;

    double z_mm = (fx0_px * focal_scale * baseline_m * 1000.0) / d_true;
    if (m.enabled && !m.distance_lut.empty())
        z_mm = applyDistanceLutMm(z_mm, m.distance_lut);
    if (!std::isfinite(z_mm) || z_mm < 1.0 || z_mm >= 16383.0) return 0;
    return static_cast<std::uint16_t>(z_mm + 0.5);
}

/// Builds a 2048-entry, 14-bit BIG-endian eSP876 ZD lookup table with thermal
/// and disparity compensation baked in (zero per-pixel runtime overhead for
/// D11/D8 disparity modes).
inline void buildCompensatedZdTable(double fx0_px,
                                    double baseline_m,
                                    double temp_c,
                                    const ThermalDepthConfig& m,
                                    std::vector<std::uint8_t>& out) {
    out.assign(kZdTableBytes, 0);
    if (!(fx0_px > 0.0) || !(baseline_m > 0.0)) return;
    for (std::size_t code = 2; code < kZdTableEntries; ++code) {
        const double d_raw = static_cast<double>(code - 1) / 8.0;
        const std::uint16_t v = compensateFromDisparityPx(d_raw, fx0_px, baseline_m, temp_c, m);
        out[code * 2] = static_cast<std::uint8_t>(v >> 8);
        out[code * 2 + 1] = static_cast<std::uint8_t>(v & 0xFF);
    }
}

/// Builds a 16384-entry LUT mapping raw hardware Z14 millimetres [0, 16383]
/// to temperature- and disparity-compensated millimetres.
inline void buildZ14CompLut(double fx0_px,
                            double baseline_m,
                            double temp_c,
                            const ThermalDepthConfig& m,
                            std::vector<std::uint16_t>& out) {
    out.assign(kZ14LutEntries, 0);
    const bool identity = !m.enabled || !(fx0_px > 0.0) || !(baseline_m > 0.0);
    if (identity) {
        for (std::size_t z = 1; z < kZ14LutEntries; ++z)
            out[z] = static_cast<std::uint16_t>(z);
        return;
    }
    const double numerator_mm = fx0_px * baseline_m * 1000.0;
    for (std::size_t z = 1; z < kZ14LutEntries; ++z) {
        const double d_raw = numerator_mm / static_cast<double>(z);
        out[z] = compensateFromDisparityPx(d_raw, fx0_px, baseline_m, temp_c, m);
    }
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

    ThermalDepthConfig target_focal_cfg = active_cfg;
    target_focal_cfg.enabled = true;
    const double target_fscale = thermalFocalScale(temp_c, target_focal_cfg);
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

/// Solves per-unit `dd_slope1_px_per_c` and `dd_static_1280_px` from two
/// `ThermalCalibrationPoint`s taken at distinct active temperatures above `t_knee_c`.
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
    const double u_cal = std::max(0.0, in_out_cfg.t_cal_c - in_out_cfg.t_knee_c);
    const double t1 = clampTemperature(p1.temperature_c, in_out_cfg);
    const double t2 = clampTemperature(p2.temperature_c, in_out_cfg);
    const double u1 = std::max(0.0, t1 - in_out_cfg.t_knee_c) - u_cal;
    const double u2 = std::max(0.0, t2 - in_out_cfg.t_knee_c) - u_cal;
    const double du = u2 - u1;
    if (std::abs(du) < 1.5)
        return fail("active temperature separation above t_knee_c must be at least 1.5 degC");

    const double s1 = (p2.disparity_req_1280_px - p1.disparity_req_1280_px) / du;
    const double dd_st = p1.disparity_req_1280_px - s1 * u1;
    if (!std::isfinite(s1) || !std::isfinite(dd_st) || std::abs(s1) > 0.5 || std::abs(dd_st) > 5.0)
        return fail("solved thermal parameters outside plausible physical range");

    in_out_cfg.enabled = true;
    in_out_cfg.dd_slope1_px_per_c = s1;
    in_out_cfg.dd_slope2_px_per_c2 = 0.0;
    in_out_cfg.dd_static_1280_px = dd_st;
    return true;
}

// --- Flash record encoding ("CNDTHRM1", 64 bytes @ offset 3840 in log_f0) -----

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

inline void encodeThermalFlashRecord(const ThermalDepthConfig& cfg,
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
    detail::putLe32(out + 56, detail::crc32Ieee(out, 56));
}

inline bool decodeThermalFlashRecord(const std::uint8_t* data,
                                     std::size_t len,
                                     ThermalDepthConfig& in_out_cfg) {
    if (!data || len < kFlashThermalRecordSize) return false;
    if (std::memcmp(data, kFlashThermalMagic, sizeof(kFlashThermalMagic)) != 0) return false;
    if (detail::getLe16(data + 8) != kFlashThermalVersion) return false;
    if (detail::getLe32(data + 56) != detail::crc32Ieee(data, 56)) return false;

    const std::uint16_t flags = detail::getLe16(data + 10);
    const double t_cal = detail::getLeF64(data + 16);
    const double t_knee = detail::getLeF64(data + 24);
    const double alpha_f = detail::getLeF64(data + 32);
    const double dd_slope1 = detail::getLeF64(data + 40);
    const double dd_static = detail::getLeF64(data + 48);
    if (!std::isfinite(t_cal) || !std::isfinite(t_knee) || !std::isfinite(alpha_f) ||
        !std::isfinite(dd_slope1) || !std::isfinite(dd_static)) {
        return false;
    }

    in_out_cfg.enabled = (flags & 1u) != 0;
    in_out_cfg.t_cal_c = t_cal;
    in_out_cfg.t_knee_c = t_knee;
    in_out_cfg.alpha_f_per_c = alpha_f;
    in_out_cfg.dd_slope1_px_per_c = dd_slope1;
    in_out_cfg.dd_static_1280_px = dd_static;
    return true;
}

inline bool patchLogWithThermalRecord(std::vector<std::uint8_t>& log_blob,
                                        const ThermalDepthConfig& cfg,
                                        std::string* why = nullptr) {
    const std::size_t end = static_cast<std::size_t>(kFlashThermalRecordOffset) +
                            kFlashThermalRecordSize;
    if (log_blob.size() < end) {
        if (why) *why = "calibration log file too small for thermal record";
        return false;
    }
    const std::uint8_t* dst = log_blob.data() + kFlashThermalRecordOffset;
    const bool has_magic =
        std::memcmp(dst, kFlashThermalMagic, sizeof(kFlashThermalMagic)) == 0;
    if (!has_magic && !detail::isErasedOrBlank(dst, kFlashThermalRecordSize)) {
        if (why) *why = "log tail holds unexpected non-zero vendor data; refusing to overwrite";
        return false;
    }
    std::uint8_t rec[kFlashThermalRecordSize];
    encodeThermalFlashRecord(cfg, rec);
    std::memcpy(log_blob.data() + kFlashThermalRecordOffset, rec, kFlashThermalRecordSize);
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
    if (!has_magic && !detail::isErasedOrBlank(dst, kFlashThermalRecordSize)) {
        if (why) *why = "log tail does not hold a CNDTHRM1 record";
        return false;
    }
    std::memset(dst, 0, kFlashThermalRecordSize);
    return true;
}

inline std::string formatThermalConfigSummary(const ThermalDepthConfig* cfg) {
    if (!cfg) return "ERASED/BLANK";
    char buf[256];
    std::snprintf(buf, sizeof(buf),
                  "enabled=%d slope1=%.6f dd_static=%.6f t_cal=%.2f t_knee=%.2f alpha_f=%.6e",
                  cfg->enabled ? 1 : 0, cfg->dd_slope1_px_per_c, cfg->dd_static_1280_px,
                  cfg->t_cal_c, cfg->t_knee_c, cfg->alpha_f_per_c);
    return std::string(buf);
}

inline std::string describeThermalLogTail(const std::vector<std::uint8_t>& log_blob) {
    if (log_blob.size() < static_cast<std::size_t>(kFlashThermalRecordOffset) + kFlashThermalRecordSize) {
        return "UNAVAILABLE(small)";
    }
    const std::uint8_t* tail = log_blob.data() + kFlashThermalRecordOffset;
    ThermalDepthConfig decoded{};
    if (decodeThermalFlashRecord(tail, kFlashThermalRecordSize, decoded)) {
        return formatThermalConfigSummary(&decoded);
    }
    if (detail::isErasedOrBlank(tail, kFlashThermalRecordSize)) {
        return "BLANK(no CNDTHRM1)";
    }
    return "NON_BLANK_UNKNOWN";
}

} // namespace esp876
} // namespace cndcam
