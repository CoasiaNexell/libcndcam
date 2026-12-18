// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Validates the 8 hardware thermal profiles (only CND100_Cased active initially),
// empirical disparity-domain thermal compensation math, lookup tables (Z14 and
// D11/D8 zd_table), resolution invariance, and 1-point static offset calibration.
#include "check.hpp"
#include "backends/esp876/esp876_thermal_comp.hpp"

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <string>
#include <vector>

using namespace cndcam;
using namespace cndcam::esp876;

namespace {

constexpr double kFx1280 = 556.3;
constexpr double kBaselineM = 0.060;

ThermalDepthConfig makeCnd100CasedDefaults() {
    return getThermalHardwareProfileSpec(ThermalHardwareProfile::CND100_Cased).defaults;
}

ThermalDepthConfig makeCnd100CasedTwoPointActive() {
    ThermalDepthConfig cfg = makeCnd100CasedDefaults();
    cfg.enabled = true;
    cfg.t_knee_c = 32.0;
    cfg.t_upper_c = 37.5;
    cfg.dd_slope1_px_per_c = (0.1198 - (-0.5392)) / (37.5 - 32.0);
    cfg.dd_static_1280_px = -0.5392 + cfg.dd_slope1_px_per_c * (cfg.t_cal_c - cfg.t_knee_c);
    return cfg;
}

double rawDisparityForward(double z_true_m, double fx0_px, double baseline_m,
                           double temp_c, const ThermalDepthConfig& m) {
    ThermalDepthConfig active = m;
    active.enabled = true;
    return (fx0_px * thermalFocalScale(temp_c, active) * baseline_m) / z_true_m +
           thermalDisparityShiftPx(fx0_px, temp_c, active);
}

void testEightHardwareProfilesOnlyCnd100CasedActive() {
    const DeviceModel models[] = {DeviceModel::CND100, DeviceModel::CND110,
                                  DeviceModel::CNS100, DeviceModel::CNS101};
    const ThermalEnclosure enclosures[] = {ThermalEnclosure::Cased, ThermalEnclosure::BareModule};

    std::set<int> ids;
    std::set<std::string> names;
    int calibrated_count = 0;
    for (DeviceModel dm : models) {
        for (ThermalEnclosure enc : enclosures) {
            const ThermalHardwareProfile p = resolveThermalHardwareProfile(dm, enc);
            CHECK(p != ThermalHardwareProfile::Unknown);
            const ThermalHardwareProfileSpec spec = getThermalHardwareProfileSpec(p);
            CHECK(spec.profile == p);
            CHECK(spec.model == dm);
            CHECK(spec.enclosure == enc);
            CHECK(spec.defaults.profile == p);
            ids.insert(static_cast<int>(p));
            names.insert(std::string(toString(p)));

            if (p == ThermalHardwareProfile::CND100_Cased) {
                CHECK(spec.calibrated);
                // Disabled by default when no flash calibration or env override is present.
                CHECK(!spec.defaults.enabled);
                CHECK(spec.defaults.alpha_f_per_c > 0.0);
                CHECK(spec.defaults.dd_slope1_px_per_c == 0.0);
                CHECK(spec.defaults.dd_static_1280_px == 0.0);
                // Uncompensated passthrough when no flash record is loaded.
                CHECK(thermalFocalScale(45.0, spec.defaults) == 1.0);
                CHECK(thermalDisparityShiftPx(kFx1280, 45.0, spec.defaults) == 0.0);
                ++calibrated_count;
            } else if (p == ThermalHardwareProfile::CNS101_Cased) {
                CHECK(spec.calibrated);
                CHECK(!spec.defaults.enabled);
                CHECK(spec.defaults.alpha_f_per_c > 0.0);
                CHECK(spec.defaults.t_upper_c > spec.defaults.t_knee_c);
                CHECK(spec.defaults.dd_slope1_px_per_c < 0.0);
                CHECK(thermalFocalScale(45.0, spec.defaults) == 1.0);
                CHECK(thermalDisparityShiftPx(780.0, 45.0, spec.defaults) == 0.0);
                ++calibrated_count;
            } else {
                // CND110, CNS100, and BareModule configurations remain disabled.
                CHECK(!spec.calibrated);
                CHECK(!spec.defaults.enabled);
                CHECK(spec.defaults.alpha_f_per_c == 0.0);
                CHECK(spec.defaults.dd_slope1_px_per_c == 0.0);
            }
        }
    }
    CHECK(ids.size() == kThermalHardwareProfileCount);
    CHECK(names.size() == kThermalHardwareProfileCount);
    CHECK(calibrated_count == 2);

    // Default-constructed config, status, and Unknown profile must stay neutral/disabled.
    ThermalDepthConfig def;
    CHECK(!def.enabled);
    CHECK(thermalFocalScale(50.0, def) == 1.0);
    CHECK(thermalDisparityShiftPx(kFx1280, 50.0, def) == 0.0);
    ThermalDepthStatus st;
    CHECK(!st.active);
    CHECK(!st.flash_calibrated);
    CHECK(st.source == "none");
    const ThermalHardwareProfileSpec unk = getThermalHardwareProfileSpec(ThermalHardwareProfile::Unknown);
    CHECK(!unk.calibrated);
    CHECK(!unk.defaults.enabled);
}

void testDisabledPassthrough() {
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    CHECK(!m.enabled);
    CHECK(thermalFocalScale(48.0, m) == 1.0);
    CHECK(thermalDisparityShiftPx(kFx1280, 48.0, m) == 0.0);

    std::vector<std::uint16_t> z14_lut;
    buildZ14CompLut(kFx1280, kBaselineM, 48.0, m, z14_lut);
    CHECK(z14_lut.size() == kZ14LutEntries);
    CHECK(z14_lut[0] == 0);
    CHECK(z14_lut[450] == 450);
    CHECK(z14_lut[2000] == 2000);
    CHECK(z14_lut[16383] == 16383);

    std::vector<std::uint8_t> zd;
    buildCompensatedZdTable(kFx1280, kBaselineM, 48.0, m, zd);
    CHECK(zd.size() == kZdTableBytes);
    // disparity 74.0 px -> code = 74*8 + 1 = 593
    const double expected_mm = (8.0 * kFx1280 * kBaselineM * 1000.0) / 592.0;
    CHECK(std::abs(static_cast<double>(zdLookup(zd.data(), 593)) - expected_mm) <= 1.0);
}

void testAtCalibrationTempIdentity() {
    ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
    m.dd_static_1280_px = 0.0;
    // At t_cal_c = 36.5 C, 2-point linear interpolation [32.0:-0.5392, 37.5:0.1198] is ~0.0 px.
    CHECK(std::abs(thermalFocalScale(m.t_cal_c, m) - 1.0) < 1e-12);
    CHECK(std::abs(thermalDisparityShiftPx(kFx1280, m.t_cal_c, m)) < 1e-3);

    ThermalDepthConfig bounded = makeCnd100CasedDefaults();
    bounded.enabled = true;
    bounded.t_knee_c = 31.0;
    bounded.t_upper_c = 40.0;
    bounded.dd_slope1_px_per_c = 0.056;
    bounded.dd_static_1280_px = 0.0;
    CHECK(std::abs(thermalDisparityShiftPx(kFx1280, bounded.t_cal_c, bounded)) < 1e-12);
    std::vector<std::uint16_t> z14_lut;
    buildZ14CompLut(kFx1280, kBaselineM, bounded.t_cal_c, bounded, z14_lut);
    CHECK(z14_lut[450] == 450);
    CHECK(z14_lut[1000] == 1000);
    CHECK(z14_lut[2000] == 2000);
}

void testFocalAndKneeBelow31C() {
    // 2-point config (P1=32.0 C, P2=37.5 C) clamps disparity below P1 and above P2
    // while focal length continues to scale linearly with temperature.
    ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
    const double dd_26 = thermalDisparityShiftPx(kFx1280, 26.0, m);
    const double dd_31 = thermalDisparityShiftPx(kFx1280, 31.0, m);
    const double dd_32 = thermalDisparityShiftPx(kFx1280, 32.0, m);
    CHECK(std::abs(dd_26 - dd_32) < 1e-12);
    CHECK(std::abs(dd_31 - dd_32) < 1e-12);
    CHECK(dd_26 < 0.0);

    const double dd_375 = thermalDisparityShiftPx(kFx1280, 37.5, m);
    const double dd_45 = thermalDisparityShiftPx(kFx1280, 45.0, m);
    CHECK(std::abs(dd_45 - dd_375) < 1e-12);

    // Midpoint (34.75 C) is exact average of P1 and P2.
    const double dd_mid = thermalDisparityShiftPx(kFx1280, 34.75, m);
    CHECK(std::abs(dd_mid - 0.5 * (dd_32 + dd_375)) < 1e-12);

    // Invalid bounds (t_upper <= t_knee) disables both disparity shift and focal scale.
    ThermalDepthConfig invalid_cfg = m;
    invalid_cfg.t_upper_c = invalid_cfg.t_knee_c;
    CHECK(thermalDisparityShiftPx(kFx1280, 40.0, invalid_cfg) == 0.0);
    CHECK(thermalFocalScale(40.0, invalid_cfg) == 1.0);

    const double fs_26 = thermalFocalScale(26.0, m);
    const double fs_30 = thermalFocalScale(30.0, m);
    CHECK(fs_26 < fs_30);
    CHECK(std::abs((fs_30 - fs_26) - 4.0 * m.alpha_f_per_c) < 1e-12);
}

void testHotDriftRecoveryAtNearAndFar() {
    ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
    const double hot_c = 46.5;   // +10 C above t_cal_c = 36.5 C

    std::vector<std::uint16_t> z14_lut;
    buildZ14CompLut(kFx1280, kBaselineM, hot_c, m, z14_lut);
    std::vector<std::uint8_t> zd;
    buildCompensatedZdTable(kFx1280, kBaselineM, hot_c, m, zd);

    for (const double z_true_m : {0.45, 2.00}) {
        const double d_raw = rawDisparityForward(z_true_m, kFx1280, kBaselineM, hot_c, m);
        const std::uint16_t z_raw_mm =
            static_cast<std::uint16_t>((kFx1280 * kBaselineM * 1000.0) / d_raw + 0.5);
        CHECK(static_cast<double>(z_raw_mm) <= z_true_m * 1000.0 - 0.5);

        std::uint16_t frame[2] = {0, z_raw_mm};
        applyZ14CompLut(frame, 2, z14_lut);
        CHECK(frame[0] == 0);
        CHECK(std::abs(static_cast<double>(frame[1]) - z_true_m * 1000.0) <= 2.5);

        // Evaluate zd_table at its quantized 1/8-px disparity code so 1/8-px bin
        // quantization at 2.0 m (~7.5 mm half-LSB) does not mask exact LUT accuracy.
        const std::uint16_t code = static_cast<std::uint16_t>(d_raw * 8.0 + 1.0 + 0.5);
        const double d_quant = static_cast<double>(code - 1) / 8.0;
        const double z_expected_quant_mm =
            (kFx1280 * thermalFocalScale(hot_c, m) * kBaselineM * 1000.0) /
            (d_quant - thermalDisparityShiftPx(kFx1280, hot_c, m));
        const std::uint16_t z_zd_mm = zdLookup(zd.data(), code);
        CHECK(std::abs(static_cast<double>(z_zd_mm) - z_expected_quant_mm) <= 1.0);
        const double quant_step_mm =
            (z_true_m * 1000.0) * (0.0625 / d_raw) + 2.0;
        CHECK(std::abs(static_cast<double>(frame[1]) - static_cast<double>(z_zd_mm)) <= quant_step_mm);
    }
}

void testResolutionScalingInvariant() {
    ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
    const double temp_c = 45.0;
    const double fx_640 = kFx1280 * 0.5;   // 640x480 binned from 1280x960

    const double dd_1280 = thermalDisparityShiftPx(kFx1280, temp_c, m);
    const double dd_640 = thermalDisparityShiftPx(fx_640, temp_c, m);
    CHECK(std::abs(dd_640 - 0.5 * dd_1280) < 1e-12);

    std::vector<std::uint16_t> lut_640;
    buildZ14CompLut(fx_640, kBaselineM, temp_c, m, lut_640);
    const double z_true_m = 1.20;
    const double d_raw_640 = rawDisparityForward(z_true_m, fx_640, kBaselineM, temp_c, m);
    const std::uint16_t z_raw_mm =
        static_cast<std::uint16_t>((fx_640 * kBaselineM * 1000.0) / d_raw_640 + 0.5);
    const std::uint16_t z_comp_mm = lut_640[z_raw_mm];
    CHECK(std::abs(static_cast<double>(z_comp_mm) - 1200.0) <= 2.5);
}

void testOnePointStaticOffsetCalibration() {
    // Reproduce unit 004 at 2.0 m (-1.8% static offset -> 1.964 m) and unit 007
    // (+5% -> 2.100 m) at nominal calibration temperature.
    for (const double measured_m : {1.964, 2.100}) {
        ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
        m.dd_slope1_px_per_c = 0.056;
        m.dd_static_1280_px = 0.0;
        double dd_static = 0.0;
        CHECK(solveStaticDisparityOffsetPx(2.000, measured_m, kFx1280, kBaselineM,
                                           m.t_cal_c, m, dd_static));
        m.dd_static_1280_px = dd_static;

        std::vector<std::uint16_t> lut;
        buildZ14CompLut(kFx1280, kBaselineM, m.t_cal_c, m, lut);
        const std::uint16_t meas_mm = static_cast<std::uint16_t>(measured_m * 1000.0 + 0.5);
        CHECK(std::abs(static_cast<double>(lut[meas_mm]) - 2000.0) <= 2.0);
    }
}

void testOptionalDistanceLut() {
    ThermalDepthConfig m = makeCnd100CasedTwoPointActive();
    m.dd_static_1280_px = 0.0;
    m.dd_slope1_px_per_c = 0.0;
    m.distance_lut = {{0.5, 0.505}, {2.0, 2.040}};
    std::vector<std::uint16_t> lut;
    buildZ14CompLut(kFx1280, kBaselineM, m.t_cal_c, m, lut);
    CHECK(lut[500] == 505);
    CHECK(lut[1250] == 1273);
    CHECK(lut[2000] == 2040);
}

void testTwoPointSolverOnActiveAndRawObservations() {
    struct UnitCase { double dd_st; double s1; };
    for (const UnitCase u : {UnitCase{-0.125, 0.1059}, UnitCase{0.218, 0.0270}}) {
        ThermalDepthConfig truth = makeCnd100CasedDefaults();
        truth.enabled = true;
        truth.t_knee_c = 31.0;
        truth.t_upper_c = 45.0;
        truth.dd_static_1280_px = u.dd_st;
        truth.dd_slope1_px_per_c = u.s1;

        // Forward hardware raw disparity at 2.000 m for T1=31.5 C and T2=39.5 C.
        const double t1 = 31.5, t2 = 39.5, gt_m = 2.000;
        const double d_raw1 = rawDisparityForward(gt_m, kFx1280, kBaselineM, t1, truth);
        const double d_raw2 = rawDisparityForward(gt_m, kFx1280, kBaselineM, t2, truth);

        // Solve starting from BOTH disabled (raw) and active default (0.056 px/C).
        for (const bool start_enabled : {false, true}) {
            ThermalDepthConfig active = makeCnd100CasedDefaults();
            active.enabled = start_enabled;
            if (start_enabled) {
                active.t_knee_c = 31.0;
                active.t_upper_c = 45.0;
                active.dd_slope1_px_per_c = 0.056;
            }
            auto simMeasM = [&](double d_raw, double temp_c) {
                const double fs = thermalFocalScale(temp_c, active);
                const double dd = thermalDisparityShiftPx(kFx1280, temp_c, active);
                return (kFx1280 * fs * kBaselineM) / (d_raw - dd);
            };
            ThermalCalibrationPoint p1, p2;
            CHECK(captureThermalCalibrationPoint(gt_m, simMeasM(d_raw1, t1), kFx1280, kBaselineM,
                                                 t1, active, p1));
            CHECK(captureThermalCalibrationPoint(gt_m, simMeasM(d_raw2, t2), kFx1280, kBaselineM,
                                                 t2, active, p2));

            ThermalDepthConfig solved = active;
            std::string why;
            CHECK(solveThermalTwoPointCalibration(p1, p2, solved, &why));
            CHECK(std::abs(solved.t_knee_c - t1) < 1e-9);
            CHECK(std::abs(solved.t_upper_c - t2) < 1e-9);
            CHECK(std::abs(solved.dd_slope1_px_per_c - u.s1) < 1e-4);
            // Method B: dd_static_1280_px is always 0 and dd(t_cal) == 0.
            CHECK(solved.dd_static_1280_px == 0.0);
            CHECK(std::abs(thermalDisparityShift1280Px(solved.t_cal_c, solved)) < 1e-12);

            // Verify solved slope matches truth delta from t_cal inside [t1, t2]
            // and clamps disparity shift below t1 and above t2.
            for (const double tc : {t1, 36.5, t2}) {
                const double dd_solved = thermalDisparityShift1280Px(tc, solved);
                const double dd_truth_rel =
                    thermalDisparityShift1280Px(tc, truth) - u.dd_st;
                CHECK(std::abs(dd_solved - dd_truth_rel) < 1e-3);
            }
            CHECK(std::abs(thermalDisparityShift1280Px(28.0, solved) -
                           thermalDisparityShift1280Px(t1, solved)) < 1e-12);
            CHECK(std::abs(thermalDisparityShift1280Px(43.0, solved) -
                           thermalDisparityShift1280Px(t2, solved)) < 1e-12);

            // When truth has zero static offset, solved compensates depth to <= 1 mm directly.
            ThermalDepthConfig zero_static_truth = truth;
            zero_static_truth.dd_static_1280_px = 0.0;
            for (const double tc : {t1, 36.5, t2}) {
                const double d_raw = rawDisparityForward(gt_m, kFx1280, kBaselineM, tc, zero_static_truth);
                const std::uint16_t z_mm =
                    compensateFromDisparityPx(d_raw, kFx1280, kBaselineM, tc, solved);
                CHECK(std::abs(static_cast<double>(z_mm) - 2000.0) <= 1.0);
            }
        }
    }

    // Reject insufficient temperature separation (|T2 - T1| < 3.0 C).
    ThermalDepthConfig cfg = makeCnd100CasedDefaults();
    ThermalCalibrationPoint a, b;
    CHECK(captureThermalCalibrationPoint(2.0, 2.04, kFx1280, kBaselineM, 32.0, cfg, a));
    CHECK(captureThermalCalibrationPoint(2.0, 2.04, kFx1280, kBaselineM, 34.5, cfg, b));
    std::string why;
    CHECK(!solveThermalTwoPointCalibration(a, b, cfg, &why));
    CHECK(!why.empty());
}

void testFlashRecordRoundtripCrcAndSafety() {
    std::vector<std::uint8_t> log_blob(4096, 0x00);
    // Simulate vendor calibration bytes in the leading 1301 bytes.
    for (std::size_t i = 0; i < 1301; ++i)
        log_blob[i] = static_cast<std::uint8_t>((i * 37 + 11) & 0xFF);

    ThermalDepthConfig in = makeCnd100CasedTwoPointActive();
    in.dd_slope1_px_per_c = 0.1059;
    in.dd_static_1280_px = -0.125;

    std::string why;
    CHECK(patchLogWithThermalRecord(log_blob, in, &why));

    // Leading vendor calibration region must stay byte-identical.
    for (std::size_t i = 0; i < 1301; ++i)
        CHECK(log_blob[i] == static_cast<std::uint8_t>((i * 37 + 11) & 0xFF));

    ThermalDepthConfig out = makeCnd100CasedDefaults();
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordSize, out));
    CHECK(out.enabled == in.enabled);
    CHECK(std::abs(out.t_cal_c - in.t_cal_c) < 1e-12);
    CHECK(std::abs(out.t_knee_c - in.t_knee_c) < 1e-12);
    CHECK(std::abs(out.alpha_f_per_c - in.alpha_f_per_c) < 1e-12);
    CHECK(std::abs(out.dd_slope1_px_per_c - in.dd_slope1_px_per_c) < 1e-12);
    CHECK(std::abs(out.dd_static_1280_px - in.dd_static_1280_px) < 1e-12);

    // Overwriting an existing CNDTHRM1 record with updated values must succeed.
    in.dd_slope1_px_per_c = 0.0270;
    in.dd_static_1280_px = 0.218;
    CHECK(patchLogWithThermalRecord(log_blob, in, &why));
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordSize, out));
    CHECK(std::abs(out.dd_slope1_px_per_c - 0.0270) < 1e-12);

    // Single-bit corruption must fail CRC-32 verification cleanly.
    std::vector<std::uint8_t> corrupt = log_blob;
    corrupt[kFlashThermalRecordOffset + 20] ^= 0x01;
    ThermalDepthConfig untouched = makeCnd100CasedDefaults();
    CHECK(!decodeThermalFlashRecord(corrupt.data() + kFlashThermalRecordOffset,
                                    kFlashThermalRecordSize, untouched));
    CHECK(untouched.dd_slope1_px_per_c == makeCnd100CasedDefaults().dd_slope1_px_per_c);

    // Erase must zero the record cleanly and keep vendor bytes untouched.
    CHECK(eraseThermalRecordFromLog(log_blob, &why));
    CHECK(!decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                    kFlashThermalRecordSize, untouched));
    for (std::size_t i = 0; i < 1301; ++i)
        CHECK(log_blob[i] == static_cast<std::uint8_t>((i * 37 + 11) & 0xFF));

    // Refuse overwriting unexpected non-zero bytes without CNDTHRM1 magic.
    std::vector<std::uint8_t> foreign = log_blob;
    foreign[kFlashThermalRecordOffset + 12] = 0x5A;
    CHECK(!patchLogWithThermalRecord(foreign, in, &why));
    CHECK(foreign[kFlashThermalRecordOffset + 12] == 0x5A);

    // Refuse writing when t_upper_c <= t_knee_c.
    ThermalDepthConfig bad_bounds = in;
    bad_bounds.t_upper_c = bad_bounds.t_knee_c;
    CHECK(!patchLogWithThermalRecord(log_blob, bad_bounds, &why));
}

void testLegacyLayoutRejectedAndRoundtrip() {
    std::vector<std::uint8_t> log_blob(4096, 0x00);
    std::string why;

    // Legacy handover layout (no t_upper, CRC at 56..59) must be rejected and leave disabled.
    {
        std::uint8_t legacy_rec[kFlashThermalRecordSize];
        std::memset(legacy_rec, 0, sizeof(legacy_rec));
        std::memcpy(legacy_rec, kFlashThermalMagic, sizeof(kFlashThermalMagic));
        esp876::detail::putLe16(legacy_rec + 8, 1);
        esp876::detail::putLe16(legacy_rec + 10, 1);
        esp876::detail::putLeF64(legacy_rec + 16, 36.5);
        esp876::detail::putLeF64(legacy_rec + 24, 31.0);
        esp876::detail::putLeF64(legacy_rec + 32, 2.15e-4);
        esp876::detail::putLeF64(legacy_rec + 40, 0.096);
        esp876::detail::putLeF64(legacy_rec + 48, -0.35);
        esp876::detail::putLe32(legacy_rec + 56, esp876::detail::crc32Ieee(legacy_rec, 56));
        ThermalDepthConfig out = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(legacy_rec, sizeof(legacy_rec), out));
        CHECK(!out.enabled);
    }

    // Encode/decode round-trip (CNDTHRM1 ver=1, 64 B, P1=32.0 C, P2=37.5 C) + CRC check.
    ThermalDepthConfig rec_in = makeCnd100CasedTwoPointActive();
    CHECK(patchLogWithThermalRecord(log_blob, rec_in, &why));
    CHECK(log_blob[kFlashThermalRecordOffset + 8] == 1);
    ThermalDepthConfig rec_out = makeCnd100CasedDefaults();
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordSize, rec_out));
    CHECK(rec_out.enabled == true);
    CHECK(std::abs(rec_out.t_knee_c - 32.0) < 1e-9);
    CHECK(std::abs(rec_out.t_upper_c - 37.5) < 1e-4);
    CHECK(std::abs(rec_out.dd_slope1_px_per_c - rec_in.dd_slope1_px_per_c) < 1e-12);
    CHECK(std::abs(rec_out.dd_static_1280_px - rec_in.dd_static_1280_px) < 1e-12);
    // Endpoint clamping on decoded record.
    CHECK(std::abs(thermalDisparityShift1280Px(25.0, rec_out) - (-0.5392)) < 1e-4);
    CHECK(std::abs(thermalDisparityShift1280Px(45.0, rec_out) - 0.1198) < 1e-4);

    // Corrupting the payload (including t_upper at offset 56) must fail CRC and leave disabled.
    for (const std::size_t off : {std::size_t{20}, std::size_t{56}}) {
        std::vector<std::uint8_t> corrupt = log_blob;
        corrupt[kFlashThermalRecordOffset + off] ^= 0x04;
        ThermalDepthConfig untouched = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(corrupt.data() + kFlashThermalRecordOffset,
                                        kFlashThermalRecordSize, untouched));
        CHECK(!untouched.enabled);
    }

    // Invalid CNDTHRM1 records (unsupported version, t_upper <= t_knee, NaN, out-of-range)
    // must fail validation and leave compensation disabled.
    {
        std::uint8_t bad[kFlashThermalRecordSize];
        encodeThermalFlashRecord(rec_in, bad);
        bad[8] = 3; // unsupported version
        const std::uint32_t crc = esp876::detail::crc32Ieee(bad, 60);
        bad[60] = static_cast<std::uint8_t>(crc & 0xFFu);
        bad[61] = static_cast<std::uint8_t>((crc >> 8) & 0xFFu);
        bad[62] = static_cast<std::uint8_t>((crc >> 16) & 0xFFu);
        bad[63] = static_cast<std::uint8_t>((crc >> 24) & 0xFFu);
        ThermalDepthConfig out = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(bad, sizeof(bad), out));
        CHECK(!out.enabled);
    }
    {
        // t_upper <= t_knee encoded directly.
        std::uint8_t bad[kFlashThermalRecordSize];
        encodeThermalFlashRecord(rec_in, bad);
        esp876::detail::putLeF32(bad + 56, 30.0f); // < t_knee (32.0)
        esp876::detail::putLe32(bad + 60, esp876::detail::crc32Ieee(bad, 60));
        ThermalDepthConfig out = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(bad, sizeof(bad), out));
        CHECK(!out.enabled);
    }
    {
        // NaN t_upper.
        std::uint8_t bad[kFlashThermalRecordSize];
        encodeThermalFlashRecord(rec_in, bad);
        esp876::detail::putLeF32(bad + 56, std::numeric_limits<float>::quiet_NaN());
        esp876::detail::putLe32(bad + 60, esp876::detail::crc32Ieee(bad, 60));
        ThermalDepthConfig out = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(bad, sizeof(bad), out));
        CHECK(!out.enabled);
    }
    {
        // Out-of-range t_upper (> 100 C) and excessive slope (> 0.5).
        std::uint8_t bad[kFlashThermalRecordSize];
        encodeThermalFlashRecord(rec_in, bad);
        esp876::detail::putLeF32(bad + 56, 120.0f);
        esp876::detail::putLe32(bad + 60, esp876::detail::crc32Ieee(bad, 60));
        ThermalDepthConfig out = makeCnd100CasedDefaults();
        CHECK(!decodeThermalFlashRecord(bad, sizeof(bad), out));
        CHECK(!out.enabled);

        ThermalDepthConfig bad_slope = rec_in;
        bad_slope.dd_slope1_px_per_c = 0.8;
        encodeThermalFlashRecord(bad_slope, bad);
        CHECK(!decodeThermalFlashRecord(bad, sizeof(bad), out));
        CHECK(!out.enabled);
    }
}

void testEmaTemperatureFilter() {
    ThermalDepthConfig cfg = makeCnd100CasedTwoPointActive();
    ThermalRuntimeState ema_rt{};
    cfg.ema_alpha = 0.3;
    CHECK(std::abs(updateEmaTemperature(ema_rt, 30.0, cfg) - 30.0) < 1e-9);
    CHECK(std::abs(updateEmaTemperature(ema_rt, 40.0, cfg) - 33.0) < 1e-9);
}

void testEnvOverridesForTwoPointAndInvalidBounds() {
    auto lookupFrom = [](const std::map<std::string, std::string>& env) {
        return [&env](const char* name) -> std::string {
            auto it = env.find(name);
            return (it != env.end()) ? it->second : std::string{};
        };
    };

    // 1. SLOPE1 + TKNEE + TUPPER + TCAL on default config enables bounded P1/P2 model.
    {
        ThermalDepthConfig cfg = makeCnd100CasedDefaults();
        const std::map<std::string, std::string> env = {
            {"CNDCAM_THERMAL_SLOPE1", "0.095"},
            {"CNDCAM_THERMAL_TKNEE", "32.0"},
            {"CNDCAM_THERMAL_TUPPER", "40.0"},
            {"CNDCAM_THERMAL_TCAL", "37.0"},
        };
        const ThermalEnvOverrideResult res =
            applyThermalEnvOverridesWithLookup(cfg, lookupFrom(env));
        CHECK(res.any_applied);
        CHECK(!res.invalid_bounds);
        CHECK(res.slope1_overridden);
        CHECK(res.tknee_overridden);
        CHECK(res.tupper_overridden);
        CHECK(res.tcal_overridden);
        CHECK(cfg.enabled);
        CHECK(std::abs(cfg.dd_slope1_px_per_c - 0.095) < 1e-12);
        CHECK(std::abs(cfg.t_knee_c - 32.0) < 1e-12);
        CHECK(std::abs(cfg.t_upper_c - 40.0) < 1e-12);
        CHECK(std::abs(cfg.t_cal_c - 37.0) < 1e-12);
        // At 42 C (>= t_upper=40): clamped to 40 -> dd = 0.095 * (40 - 37) = +0.285 px.
        CHECK(std::abs(thermalDisparityShift1280Px(42.0, cfg) - 0.285) < 1e-9);
        // Below t_knee (30 C): clamped to 32 -> dd = 0.095 * (32 - 37) = -0.475 px.
        CHECK(std::abs(thermalDisparityShift1280Px(30.0, cfg) - (-0.475)) < 1e-9);
    }

    // 2. SLOPE1 / STATIC_DD / COMP=1 with invalid bounds (t_upper <= t_knee) disables comp.
    {
        ThermalDepthConfig cfg = makeCnd100CasedDefaults();
        const std::map<std::string, std::string> env_no_upper = {
            {"CNDCAM_THERMAL_SLOPE1", "0.095"},
            {"CNDCAM_THERMAL_TKNEE", "32.0"},
        };
        const ThermalEnvOverrideResult res1 =
            applyThermalEnvOverridesWithLookup(cfg, lookupFrom(env_no_upper));
        CHECK(res1.invalid_bounds);
        CHECK(!cfg.enabled);
        CHECK(thermalDisparityShift1280Px(40.0, cfg) == 0.0);

        ThermalDepthConfig cfg2 = makeCnd100CasedDefaults();
        const std::map<std::string, std::string> env_inverted = {
            {"CNDCAM_THERMAL_COMP", "1"},
            {"CNDCAM_THERMAL_STATIC_DD", "-0.20"},
            {"CNDCAM_THERMAL_TKNEE", "38.0"},
            {"CNDCAM_THERMAL_TUPPER", "35.0"},
        };
        const ThermalEnvOverrideResult res2 =
            applyThermalEnvOverridesWithLookup(cfg2, lookupFrom(env_inverted));
        CHECK(res2.invalid_bounds);
        CHECK(!cfg2.enabled);
    }

    // 3. STATIC_DD + TUPPER on a flash-decoded record overrides static offset and upper knee.
    {
        ThermalDepthConfig flash_cfg = makeCnd100CasedTwoPointActive();
        std::uint8_t rec[kFlashThermalRecordSize];
        encodeThermalFlashRecord(flash_cfg, rec);
        ThermalDepthConfig loaded = makeCnd100CasedDefaults();
        CHECK(decodeThermalFlashRecord(rec, sizeof(rec), loaded));
        CHECK(loaded.enabled);

        const std::map<std::string, std::string> env = {
            {"CNDCAM_THERMAL_STATIC_DD", "-0.25"},
            {"CNDCAM_THERMAL_TUPPER", "38.0"},
        };
        const ThermalEnvOverrideResult res =
            applyThermalEnvOverridesWithLookup(loaded, lookupFrom(env));
        CHECK(res.any_applied);
        CHECK(!res.invalid_bounds);
        CHECK(res.static_dd_overridden);
        CHECK(res.tupper_overridden);
        CHECK(std::abs(loaded.dd_static_1280_px - (-0.25)) < 1e-12);
        CHECK(std::abs(loaded.t_upper_c - 38.0) < 1e-12);
        CHECK(std::abs(thermalDisparityShift1280Px(loaded.t_cal_c, loaded) - (-0.25)) < 1e-9);
        CHECK(std::abs(thermalDisparityShift1280Px(45.0, loaded) -
                       thermalDisparityShift1280Px(38.0, loaded)) < 1e-9);
    }

    // 4. CNDCAM_THERMAL_COMP=0 takes final precedence over SLOPE1/STATIC_DD.
    {
        ThermalDepthConfig cfg = makeCnd100CasedTwoPointActive();
        const std::map<std::string, std::string> env_off = {
            {"CNDCAM_THERMAL_STATIC_DD", "-0.10"},
            {"CNDCAM_THERMAL_COMP", "0"},
        };
        const ThermalEnvOverrideResult res =
            applyThermalEnvOverridesWithLookup(cfg, lookupFrom(env_off));
        CHECK(res.any_applied);
        CHECK(!res.invalid_bounds);
        CHECK(res.static_dd_overridden);
        CHECK(res.comp_overridden);
        CHECK(!cfg.enabled);
    }
}

void testCns101BoundedTwoPointMath() {
    ThermalDepthConfig cfg =
        getThermalHardwareProfileSpec(ThermalHardwareProfile::CNS101_Cased).defaults;
    CHECK(!cfg.enabled);
    cfg.enabled = true;
    cfg.t_cal_c = 28.0;

    // Below P1=28.0 degC -> clamped disparity shift is 0; at P2=40.5 -> bounded saturation.
    CHECK(std::abs(thermalDisparityShiftPx(780.0, 24.0, cfg)) < 1e-12);
    const double shift_405 = thermalDisparityShiftPx(780.0, 40.5, cfg);
    const double shift_450 = thermalDisparityShiftPx(780.0, 45.0, cfg);
    CHECK(std::abs(shift_405 - (-0.0428 * (40.5 - 28.0))) < 1e-9);
    CHECK(std::abs(shift_450 - shift_405) < 1e-12);

    // Focal expansion continues linearly via alpha_f_per_c * (T - t_cal_c).
    const double fscale_405 = thermalFocalScale(40.5, cfg);
    CHECK(std::abs(fscale_405 - (1.0 + 2.19e-4 * (40.5 - 28.0))) < 1e-12);
}

void testTwoSegmentPiecewiseMathEnvAndFlashV2() {
    // 1) Piecewise-linear continuity across t_mid_c and clamping at [t_knee_c, t_upper_c].
    ThermalDepthConfig cfg = makeCnd100CasedDefaults();
    cfg.enabled = true;
    cfg.t_cal_c = 31.37;
    cfg.t_knee_c = 31.0;
    cfg.t_mid_c = 36.0;
    cfg.t_upper_c = 41.6;
    cfg.dd_slope1_px_per_c = 0.045;
    cfg.dd_slope2_px_per_c = 0.122;
    cfg.dd_static_1280_px = 0.0;

    CHECK(hasSecondThermalSegment(cfg));
    CHECK(std::abs(thermalDisparityShift1280Px(31.37, cfg)) < 1e-12);
    CHECK(std::abs(thermalDisparityShift1280Px(29.0, cfg) - (0.045 * (31.0 - 31.37))) < 1e-12);
    const double dd_36 = thermalDisparityShift1280Px(36.0, cfg);
    CHECK(std::abs(dd_36 - (0.045 * (36.0 - 31.37))) < 1e-12);
    const double dd_39 = thermalDisparityShift1280Px(39.0, cfg);
    CHECK(std::abs(dd_39 - (dd_36 + 0.122 * (39.0 - 36.0))) < 1e-12);
    CHECK(std::abs(thermalDisparityShift1280Px(45.0, cfg) -
                   thermalDisparityShift1280Px(41.6, cfg)) < 1e-12);

    // Z14 LUT at 39.0 C must invert d_raw = d_true + dd_39 -> GT = 1.970 m.
    std::vector<std::uint16_t> lut;
    buildZ14CompLut(kFx1280, kBaselineM, 39.0, cfg, lut);
    const double fscale_39 = thermalFocalScale(39.0, cfg);
    const double d_true = (kFx1280 * fscale_39 * kBaselineM) / 1.970;
    const double d_raw = d_true + thermalResolutionScale(kFx1280, cfg) * dd_39;
    const std::uint16_t z_raw_mm = static_cast<std::uint16_t>(
        std::lround((kFx1280 * kBaselineM * 1000.0) / d_raw));
    CHECK(std::abs(static_cast<int>(lut[z_raw_mm]) - 1970) <= 2);

    // 2) Flash v2 encode/decode round-trip, CRC protection, and downgrade to v1.
    std::vector<std::uint8_t> log_blob(4096, 0x00);
    std::string why;
    CHECK(patchLogWithThermalRecord(log_blob, cfg, &why));
    CHECK(log_blob[kFlashThermalRecordOffset + 8] == kFlashThermalVersion2);
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordSize, cfg) == false); // requires 80 B for v2
    ThermalDepthConfig decoded = makeCnd100CasedDefaults();
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordV2Size, decoded));
    CHECK(hasSecondThermalSegment(decoded));
    CHECK(std::abs(decoded.t_mid_c - 36.0) < 1e-5);
    CHECK(std::abs(decoded.dd_slope1_px_per_c - 0.045) < 1e-12);
    CHECK(std::abs(decoded.dd_slope2_px_per_c - 0.122) < 1e-12);

    // Corrupt v2 extension byte -> CRC must reject.
    auto bad_v2 = log_blob;
    bad_v2[kFlashThermalRecordOffset + 66] ^= 0x08;
    ThermalDepthConfig untouched = makeCnd100CasedDefaults();
    CHECK(!decodeThermalFlashRecord(bad_v2.data() + kFlashThermalRecordOffset,
                                    kFlashThermalRecordV2Size, untouched));

    // Downgrade v2 -> v1 clears t_mid/slope2 and zeroes tail bytes 64..79.
    ThermalDepthConfig v1_cfg = cfg;
    v1_cfg.t_mid_c = 0.0;
    v1_cfg.dd_slope2_px_per_c = 0.0;
    CHECK(patchLogWithThermalRecord(log_blob, v1_cfg, &why));
    CHECK(log_blob[kFlashThermalRecordOffset + 8] == kFlashThermalVersion);
    CHECK(cndcam::esp876::detail::isErasedOrBlank(
        log_blob.data() + kFlashThermalRecordOffset + kFlashThermalRecordSize,
        kFlashThermalRecordV2Size - kFlashThermalRecordSize));
    ThermalDepthConfig decoded_v1 = cfg;
    CHECK(decodeThermalFlashRecord(log_blob.data() + kFlashThermalRecordOffset,
                                   kFlashThermalRecordV2Size, decoded_v1));
    CHECK(!hasSecondThermalSegment(decoded_v1));
    CHECK(decoded_v1.dd_slope2_px_per_c == 0.0);

    // 3) Env overrides for CNDCAM_THERMAL_TMID & CNDCAM_THERMAL_SLOPE2.
    ThermalDepthConfig env_cfg = makeCnd100CasedDefaults();
    const std::map<std::string, std::string> env_2seg = {
        {"CNDCAM_THERMAL_TKNEE", "31.0"},
        {"CNDCAM_THERMAL_TMID", "36.0"},
        {"CNDCAM_THERMAL_TUPPER", "41.6"},
        {"CNDCAM_THERMAL_SLOPE1", "0.045"},
        {"CNDCAM_THERMAL_SLOPE2", "0.122"},
    };
    auto env_lookup = [&](const char* k) -> std::string {
        auto it = env_2seg.find(k);
        return it == env_2seg.end() ? std::string{} : it->second;
    };
    const ThermalEnvOverrideResult res =
        applyThermalEnvOverridesWithLookup(env_cfg, env_lookup);
    CHECK(res.any_applied && res.tmid_overridden && res.slope2_overridden);
    CHECK(env_cfg.enabled);
    CHECK(hasSecondThermalSegment(env_cfg));
    CHECK(std::abs(env_cfg.t_mid_c - 36.0) < 1e-12);
    CHECK(std::abs(env_cfg.dd_slope2_px_per_c - 0.122) < 1e-12);
}

} // namespace

NXTEST_CASE(esp876_thermal_comp) {
    testEightHardwareProfilesOnlyCnd100CasedActive();
    testCns101BoundedTwoPointMath();
    testDisabledPassthrough();
    testAtCalibrationTempIdentity();
    testFocalAndKneeBelow31C();
    testHotDriftRecoveryAtNearAndFar();
    testResolutionScalingInvariant();
    testOnePointStaticOffsetCalibration();
    testOptionalDistanceLut();
    testTwoPointSolverOnActiveAndRawObservations();
    testFlashRecordRoundtripCrcAndSafety();
    testLegacyLayoutRejectedAndRoundtrip();
    testEmaTemperatureFilter();
    testEnvOverridesForTwoPointAndInvalidBounds();
    testTwoSegmentPiecewiseMathEnvAndFlashV2();
    return nxtest::report("esp876_thermal_comp");
}
