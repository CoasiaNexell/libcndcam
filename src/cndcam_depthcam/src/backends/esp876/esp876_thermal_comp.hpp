// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "esp876_depth.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace cndcam {
namespace esp876 {

inline constexpr std::size_t kZ14LutEntries = 16384;   // 14-bit [0, 16383] mm

/// Empirical disparity-domain thermal and static Z compensation model for
/// eSP876 stereo depth modules (CND100/CND110).
///
/// Physical forward model at module temperature T:
///   focal_scale(T) = 1 + alpha_f_per_c * (T - t_cal_c)
///   d_raw(T)       = f_x0 * focal_scale(T) * B / Z_true + dd_px(T)
/// where dd_px(T) scales by (fx0 / reference_fx_px) and combines:
///   - static per-unit / per-slot disparity offset dd_static_1280_px
///   - piecewise vergence onset above t_knee_c (~31 degC).
struct ThermalCompModel {
    bool enabled = true;
    double t_cal_c = 36.5;
    double t_knee_c = 31.0;
    double alpha_f_per_c = 2.15e-4;
    double dd_slope1_px_per_c = 0.056;
    double dd_slope2_px_per_c2 = 0.0;
    double dd_static_1280_px = 0.0;
    double reference_fx_px = 556.3;
    double t_min_clamp_c = 15.0;
    double t_max_clamp_c = 65.0;
    // Optional post-disparity piecewise-linear mapping {(measured_m, corrected_m)}.
    std::vector<std::pair<double, double>> distance_lut;
};

inline double clampTemperature(double temp_c, const ThermalCompModel& m) {
    if (!std::isfinite(temp_c)) return m.t_cal_c;
    const double lo = std::min(m.t_min_clamp_c, m.t_max_clamp_c);
    const double hi = std::max(m.t_min_clamp_c, m.t_max_clamp_c);
    return std::clamp(temp_c, lo, hi);
}

inline double thermalFocalScale(double temp_c, const ThermalCompModel& m) {
    if (!m.enabled) return 1.0;
    const double t = clampTemperature(temp_c, m);
    const double s = 1.0 + m.alpha_f_per_c * (t - m.t_cal_c);
    return std::clamp(s, 0.5, 2.0);
}

inline double thermalResolutionScale(double fx0_px, const ThermalCompModel& m) {
    if (fx0_px <= 0.0 || m.reference_fx_px <= 0.0) return 1.0;
    return fx0_px / m.reference_fx_px;
}

/// Disparity shift (pixels at fx0_px resolution) to subtract from raw
/// hardware disparity so compensated depth tracks true object distance.
inline double thermalDisparityShiftPx(double fx0_px, double temp_c, const ThermalCompModel& m) {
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
                                               const ThermalCompModel& m) {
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
                                    const ThermalCompModel& m,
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
                            const ThermalCompModel& m,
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
/// at `temp_c` maps to `ground_truth_m`. Works both when compensation is active
/// (incremental adjustment on top of current model) and when starting fresh.
inline bool solveStaticDisparityOffsetPx(double ground_truth_m,
                                         double measured_m,
                                         double fx0_px,
                                         double baseline_m,
                                         double temp_c,
                                         const ThermalCompModel& m,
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

} // namespace esp876
} // namespace cndcam
