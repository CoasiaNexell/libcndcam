// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/depth_capabilities.hpp"
#include "cndcam/detail/portable_crt.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <string>

namespace cndcam {
namespace thermal {

/// Runtime state for EMA temperature filtering.
struct ThermalRuntimeState {
    bool has_ema = false;
    double ema_temp_c = 0.0;
};

inline double clampTemperature(double temp_c, const ThermalDepthConfig& m) {
    if (!std::isfinite(temp_c)) return m.t_cal_c;
    const double lo = std::min(m.t_min_clamp_c, m.t_max_clamp_c);
    const double hi = std::max(m.t_min_clamp_c, m.t_max_clamp_c);
    return std::clamp(temp_c, lo, hi);
}

inline double updateEmaTemperature(ThermalRuntimeState& st,
                                   double raw_temp_c,
                                   const ThermalDepthConfig& m) {
    const double clamped = clampTemperature(raw_temp_c, m);
    if (!st.has_ema || !(m.ema_alpha > 0.0) || m.ema_alpha >= 1.0) {
        st.ema_temp_c = clamped;
        st.has_ema = true;
    } else {
        st.ema_temp_c = m.ema_alpha * clamped + (1.0 - m.ema_alpha) * st.ema_temp_c;
    }
    return st.ema_temp_c;
}

inline double rawThermalFocalScale(double temp_c, const ThermalDepthConfig& m) {
    const double t = clampTemperature(temp_c, m);
    const double s = 1.0 + m.alpha_f_per_c * (t - m.t_cal_c);
    return std::clamp(s, 0.5, 2.0);
}

inline double thermalFocalScale(double temp_c, const ThermalDepthConfig& m) {
    if (!m.enabled || !std::isfinite(m.t_upper_c) || !std::isfinite(m.t_knee_c) ||
        m.t_upper_c <= m.t_knee_c) {
        return 1.0;
    }
    return rawThermalFocalScale(temp_c, m);
}

inline double thermalResolutionScale(double fx0_px, const ThermalDepthConfig& m) {
    if (fx0_px <= 0.0 || m.reference_fx_px <= 0.0) return 1.0;
    return fx0_px / m.reference_fx_px;
}

inline bool hasSecondThermalSegment(const ThermalDepthConfig& m) {
    return std::isfinite(m.t_mid_c) && std::isfinite(m.dd_slope2_px_per_c) &&
           m.t_mid_c > m.t_knee_c && m.t_mid_c < m.t_upper_c;
}

inline double thermalDisparityShift1280Px(double temp_c, const ThermalDepthConfig& m) {
    if (!m.enabled || !std::isfinite(m.t_upper_c) || !std::isfinite(m.t_knee_c) ||
        m.t_upper_c <= m.t_knee_c) {
        return 0.0;
    }
    const bool two_seg = hasSecondThermalSegment(m);
    auto integralFromKnee = [&](double tx) {
        const double t = clampTemperature(tx, m);
        const double t_eff = std::clamp(t, m.t_knee_c, m.t_upper_c);
        if (!two_seg || t_eff <= m.t_mid_c) {
            return m.dd_slope1_px_per_c * (t_eff - m.t_knee_c);
        }
        return m.dd_slope1_px_per_c * (m.t_mid_c - m.t_knee_c) +
               m.dd_slope2_px_per_c * (t_eff - m.t_mid_c);
    };
    return m.dd_static_1280_px + (integralFromKnee(temp_c) - integralFromKnee(m.t_cal_c));
}

/// Disparity shift (pixels at fx0_px resolution) to subtract from raw disparity
/// so compensated depth tracks true object distance.
inline double thermalDisparityShiftPx(double fx0_px, double temp_c, const ThermalDepthConfig& m) {
    if (!m.enabled) return 0.0;
    return thermalResolutionScale(fx0_px, m) * thermalDisparityShift1280Px(temp_c, m);
}

struct ThermalEnvOverrideResult {
    bool any_applied = false;
    bool comp_overridden = false;
    bool tcal_overridden = false;
    bool tknee_overridden = false;
    bool tmid_overridden = false;
    bool tupper_overridden = false;
    bool slope1_overridden = false;
    bool slope2_overridden = false;
    bool static_dd_overridden = false;
    bool invalid_bounds = false;
};

namespace detail {

inline bool parseThermalEnvBool(const std::string& raw, bool& out) {
    if (raw.empty()) return false;
    std::string lower;
    lower.reserve(raw.size());
    for (unsigned char c : raw)
        lower.push_back(static_cast<char>(std::tolower(c)));
    if (lower == "0" || lower == "false" || lower == "off" || lower == "no" || lower == "disabled") {
        out = false;
        return true;
    }
    if (lower == "1" || lower == "true" || lower == "on" || lower == "yes" || lower == "enabled") {
        out = true;
        return true;
    }
    return false;
}

inline bool parseThermalEnvDouble(const std::string& raw, double& out) {
    if (raw.empty()) return false;
    char* end = nullptr;
    const double v = std::strtod(raw.c_str(), &end);
    if (end == raw.c_str() || !std::isfinite(v)) return false;
    out = v;
    return true;
}

inline ThermalHardwareProfile profileFromStrings(const std::string& model,
                                                 const std::string& serial) {
    auto lower = [](std::string s) {
        for (char& ch : s) ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
        return s;
    };
    const std::string m = lower(model);
    if (m == "cns101") return ThermalHardwareProfile::CNS101_Cased;
    if (m == "cns100") return ThermalHardwareProfile::CNS100_Cased;
    if (m == "cnd100") return ThermalHardwareProfile::CND100_Cased;
    if (m == "cnd110") return ThermalHardwareProfile::CND110_Cased;
    const std::string sn = lower(serial);
    if (sn.find("cns20") != std::string::npos) return ThermalHardwareProfile::CNS101_Cased;
    if (sn.find("cns60") != std::string::npos) return ThermalHardwareProfile::CNS100_Cased;
    if (sn.find("cnd60") != std::string::npos) return ThermalHardwareProfile::CND100_Cased;
    if (sn.find("cnd20") != std::string::npos) return ThermalHardwareProfile::CND110_Cased;
    return ThermalHardwareProfile::Unknown;
}

} // namespace detail

/// Applies CNDCAM_THERMAL_* environment overrides on top of defaults / flash / EEPROM.
/// - CNDCAM_THERMAL_SLOPE1 / CNDCAM_THERMAL_STATIC_DD enable compensation.
/// - CNDCAM_THERMAL_TCAL / CNDCAM_THERMAL_TKNEE / CNDCAM_THERMAL_TUPPER update anchors.
/// - CNDCAM_THERMAL_COMP=0/1 always takes final precedence.
template <typename LookupFn>
inline ThermalEnvOverrideResult applyThermalEnvOverridesWithLookup(ThermalDepthConfig& cfg,
                                                                   LookupFn&& lookup) {
    ThermalEnvOverrideResult res{};
    res.tcal_overridden = detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_TCAL"), cfg.t_cal_c);
    res.tknee_overridden = detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_TKNEE"), cfg.t_knee_c);
    res.tmid_overridden = detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_TMID"), cfg.t_mid_c);
    res.tupper_overridden = detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_TUPPER"), cfg.t_upper_c);
    res.slope1_overridden =
        detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_SLOPE1"), cfg.dd_slope1_px_per_c);
    res.slope2_overridden =
        detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_SLOPE2"), cfg.dd_slope2_px_per_c);
    res.static_dd_overridden =
        detail::parseThermalEnvDouble(lookup("CNDCAM_THERMAL_STATIC_DD"), cfg.dd_static_1280_px);

    if (res.slope1_overridden || res.slope2_overridden || res.static_dd_overridden) {
        cfg.enabled = true;
    }

    res.comp_overridden = detail::parseThermalEnvBool(lookup("CNDCAM_THERMAL_COMP"), cfg.enabled);
    if (cfg.enabled && (!std::isfinite(cfg.t_knee_c) || !std::isfinite(cfg.t_upper_c) ||
                        cfg.t_upper_c <= cfg.t_knee_c)) {
        cfg.enabled = false;
        res.invalid_bounds = true;
    }
    res.any_applied = res.comp_overridden || res.tcal_overridden || res.tknee_overridden ||
                      res.tmid_overridden || res.tupper_overridden ||
                      res.slope1_overridden || res.slope2_overridden ||
                      res.static_dd_overridden;
    return res;
}

inline ThermalEnvOverrideResult applyThermalEnvOverrides(ThermalDepthConfig& cfg) {
    return applyThermalEnvOverridesWithLookup(
        cfg, [](const char* name) { return ::cndcam::detail::environmentVariable(name); });
}

/// Builds initial ThermalDepthConfig from StereoRectifyParams (`identity` + `thermal` EEPROM block).
/// Compensation stays disabled unless both a valid calibration temperature (`t_cal_c`) and
/// bounded curve (`t_upper_c > t_knee_c`, `reference_fx_px > 0`) are present (or env overrides enable it).
inline ThermalDepthConfig thermalConfigFromCalibration(const StereoRectifyParams& params,
                                                       std::string* out_source = nullptr) {
    const std::string& model = !params.thermal.model_profile.empty()
                                   ? params.thermal.model_profile
                                   : params.identity.stereo_model;
    const ThermalHardwareProfile prof =
        detail::profileFromStrings(model, params.identity.serial_num);
    const ThermalHardwareProfileSpec spec = getThermalHardwareProfileSpec(prof);
    ThermalDepthConfig cfg = spec.defaults;
    cfg.profile = prof;
    cfg.enabled = false;
    if (out_source) *out_source = "none";

    const CalibrationThermal& th = params.thermal;
    if (th.present) {
        if (isThermalTempSet(th.t_knee_c)) cfg.t_knee_c = th.t_knee_c;
        if (isThermalTempSet(th.t_mid_c)) cfg.t_mid_c = th.t_mid_c;
        if (isThermalTempSet(th.t_upper_c)) cfg.t_upper_c = th.t_upper_c;
        if (th.reference_fx_px > 0.0) {
            cfg.alpha_f_per_c = th.alpha_f_per_c;
            cfg.dd_slope1_px_per_c = th.dd_slope1_px_per_c;
            cfg.dd_slope2_px_per_c = th.dd_slope2_px_per_c;
            cfg.dd_static_1280_px = th.dd_static_px;
            cfg.reference_fx_px = th.reference_fx_px;
        }
        if (isThermalTempSet(th.t_cal_c)) {
            cfg.t_cal_c = th.t_cal_c;
            if (std::isfinite(cfg.t_knee_c) && std::isfinite(cfg.t_upper_c) &&
                cfg.t_upper_c > cfg.t_knee_c && cfg.reference_fx_px > 0.0) {
                cfg.enabled = true;
                if (out_source) *out_source = "eeprom";
            }
        }
    }
    return cfg;
}

} // namespace thermal
} // namespace cndcam
