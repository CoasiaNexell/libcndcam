// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Validates the 8 hardware thermal profiles (only CND100_Cased active initially),
// empirical disparity-domain thermal compensation math, lookup tables (Z14 and
// D11/D8 zd_table), resolution invariance, and 1-point static offset calibration.
#include "check.hpp"
#include "backends/esp876/esp876_thermal_comp.hpp"

#include <cmath>
#include <cstdint>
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
                CHECK(spec.defaults.enabled);
                CHECK(spec.defaults.alpha_f_per_c > 0.0);
                CHECK(spec.defaults.dd_slope1_px_per_c > 0.0);
                ++calibrated_count;
            } else {
                // CND110, CNS100, CNS101, and BareModule configurations remain
                // disabled until unit-specific empirical measurements are added.
                CHECK(!spec.calibrated);
                CHECK(!spec.defaults.enabled);
                CHECK(spec.defaults.alpha_f_per_c == 0.0);
                CHECK(spec.defaults.dd_slope1_px_per_c == 0.0);
            }
        }
    }
    CHECK(ids.size() == kThermalHardwareProfileCount);
    CHECK(names.size() == kThermalHardwareProfileCount);
    CHECK(calibrated_count == 1);

    // Default-constructed config and Unknown profile must stay neutral/disabled.
    ThermalDepthConfig def;
    CHECK(!def.enabled);
    CHECK(thermalFocalScale(50.0, def) == 1.0);
    CHECK(thermalDisparityShiftPx(kFx1280, 50.0, def) == 0.0);
    const ThermalHardwareProfileSpec unk = getThermalHardwareProfileSpec(ThermalHardwareProfile::Unknown);
    CHECK(!unk.calibrated);
    CHECK(!unk.defaults.enabled);
}

void testDisabledPassthrough() {
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    m.enabled = false;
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
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    m.dd_static_1280_px = 0.0;
    CHECK(std::abs(thermalFocalScale(m.t_cal_c, m) - 1.0) < 1e-12);
    CHECK(std::abs(thermalDisparityShiftPx(kFx1280, m.t_cal_c, m)) < 1e-12);

    std::vector<std::uint16_t> z14_lut;
    buildZ14CompLut(kFx1280, kBaselineM, m.t_cal_c, m, z14_lut);
    CHECK(z14_lut[450] == 450);
    CHECK(z14_lut[1000] == 1000);
    CHECK(z14_lut[2000] == 2000);
}

void testFocalAndKneeBelow31C() {
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    // Below t_knee_c = 31.0 C, vergence stays flat while focal length continues
    // to shrink linearly with temperature.
    const double dd_26 = thermalDisparityShiftPx(kFx1280, 26.0, m);
    const double dd_30 = thermalDisparityShiftPx(kFx1280, 30.0, m);
    CHECK(std::abs(dd_26 - dd_30) < 1e-12);
    CHECK(dd_26 < 0.0);

    const double fs_26 = thermalFocalScale(26.0, m);
    const double fs_30 = thermalFocalScale(30.0, m);
    CHECK(fs_26 < fs_30);
    CHECK(std::abs((fs_30 - fs_26) - 4.0 * m.alpha_f_per_c) < 1e-12);
}

void testHotDriftRecoveryAtNearAndFar() {
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    const double hot_c = 46.5;   // +10 C above t_cal_c = 36.5 C

    std::vector<std::uint16_t> z14_lut;
    buildZ14CompLut(kFx1280, kBaselineM, hot_c, m, z14_lut);
    std::vector<std::uint8_t> zd;
    buildCompensatedZdTable(kFx1280, kBaselineM, hot_c, m, zd);

    for (const double z_true_m : {0.45, 2.00}) {
        const double d_raw = rawDisparityForward(z_true_m, kFx1280, kBaselineM, hot_c, m);
        const std::uint16_t z_raw_mm =
            static_cast<std::uint16_t>((kFx1280 * kBaselineM * 1000.0) / d_raw + 0.5);
        CHECK(static_cast<double>(z_raw_mm) <= z_true_m * 1000.0 - 3.5);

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
    ThermalDepthConfig m = makeCnd100CasedDefaults();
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
        ThermalDepthConfig m = makeCnd100CasedDefaults();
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
    ThermalDepthConfig m = makeCnd100CasedDefaults();
    m.distance_lut = {{0.5, 0.505}, {2.0, 2.040}};
    std::vector<std::uint16_t> lut;
    buildZ14CompLut(kFx1280, kBaselineM, m.t_cal_c, m, lut);
    CHECK(lut[500] == 505);
    CHECK(lut[1250] == 1273);
    CHECK(lut[2000] == 2040);
}

} // namespace

NXTEST_CASE(esp876_thermal_comp) {
    testEightHardwareProfilesOnlyCnd100CasedActive();
    testDisabledPassthrough();
    testAtCalibrationTempIdentity();
    testFocalAndKneeBelow31C();
    testHotDriftRecoveryAtNearAndFar();
    testResolutionScalingInvariant();
    testOnePointStaticOffsetCalibration();
    testOptionalDistanceLut();
    return nxtest::report("esp876_thermal_comp");
}
