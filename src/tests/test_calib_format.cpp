// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// The calibration file, as CALIBRATION_FORMAT.md defines it: one solve, and the
// modes derived from it.
//
// What has to hold for the format to be worth having. A document round-trips
// through emit and parse without drifting, because that is what a GMSL EEPROM
// does every time it is read back. Expanding a mode gives the same matrices
// OpenCV's stereoRectify would, so the rectifier sees exactly what the producer
// measured. And the files the rules exist for -- millimetres, a window the
// distortion model never saw, two modes claiming one window -- are refused
// rather than loaded into depth that is quietly wrong.
#include "check.hpp"
#include "cndcam/rectify_params.hpp"
#include "cndcam/types.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

using namespace cndcam;

namespace {

CameraIntrinsics eye(double fx, double cx, double cy) {
    CameraIntrinsics c;
    c.width = 2000; c.height = 1500;
    c.fx = fx; c.fy = fx + 0.3; c.cx = cx; c.cy = cy;
    const double d[8] = {0.12, -0.05, 0.0004, -0.0003, 0.002, 0.11, -0.04, 0.001};
    for (int i = 0; i < 8; ++i) c.dist[i] = d[i];
    c.num_dist = 8;
    return c;
}

cv::Mat K(const CameraIntrinsics& c) {
    return cv::Mat(cv::Matx33d(c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1));
}
cv::Mat D(const CameraIntrinsics& c) { return cv::Mat(1, 8, CV_64F, const_cast<double*>(c.dist)).clone(); }

// A solve at 2000x1500 with a small relative rotation, rectified by OpenCV, and
// the S5K3LU's modes: native 2000x1500, the 1920x1440 crop, and a wide read
// that puts 1920x1440 out of the full frame.
StereoCalibration makeCalibration(cv::Mat* P1out = nullptr, cv::Mat* P2out = nullptr,
                                  cv::Mat* Qout = nullptr) {
    StereoCalibration c;
    c.identity.serial_num = "L6-TEST";
    c.identity.stereo_model = "cns100";
    c.identity.calibrated_at = "2026-10-20T00:00:00Z";
    c.identity.source = CalibrationSource::HostFile;
    c.distortion_model = DistortionModel::RationalPolynomial;
    c.sensor_width = 2000; c.sensor_height = 1500;
    c.solve_window[0] = 0; c.solve_window[1] = 0; c.solve_window[2] = 2000; c.solve_window[3] = 1500;
    c.left = eye(793.2, 986.8, 747.5);
    c.right = eye(792.2, 986.0, 761.8);

    cv::Mat rvec = cv::Mat(cv::Vec3d(-0.0006, 0.0037, 0.0021));
    cv::Mat R;
    cv::Rodrigues(rvec, R);
    cv::Mat T = cv::Mat(cv::Vec3d(-0.0589, 0.0002, 0.0004));
    cv::Mat R1, R2, P1, P2, Q;
    cv::stereoRectify(K(c.left), D(c.left), K(c.right), D(c.right), cv::Size(2000, 1500), R, T,
                      R1, R2, P1, P2, Q, cv::CALIB_ZERO_DISPARITY, -1);
    std::copy(R.ptr<double>(), R.ptr<double>() + 9, c.R);
    std::copy(T.ptr<double>(), T.ptr<double>() + 3, c.T);
    std::copy(R1.ptr<double>(), R1.ptr<double>() + 9, c.R1);
    std::copy(R2.ptr<double>(), R2.ptr<double>() + 9, c.R2);
    c.baseline_m = cv::norm(T);

    c.quality.present = true;
    c.quality.num_views = 76;
    c.quality.rms_stereo = 0.2948;
    c.quality.z_min_m = 0.917; c.quality.z_max_m = 1.408;
    c.quality.dist_ratio_z = 1.535;
    c.quality.z_bands = {8, 13, 8, 32, 15};
    c.qc_at = "2026-10-20T01:00:00Z";
    c.qc_tool = "calib_studio test";

    CalibrationMode native;
    native.sensor_mode = 1;
    native.read[2] = 2000; native.read[3] = 1500;
    native.rect_width = 2000; native.rect_height = 1500;
    native.rect_f = P1.at<double>(0, 0);
    native.rect_cx = P1.at<double>(0, 2);
    native.rect_cy = P1.at<double>(1, 2);
    native.qc.present = true;
    native.qc.pass = false;
    native.qc.failed = {"dist_ratio_z"};
    native.qc.views = 76;
    native.qc.rms[0] = 0.2942; native.qc.rms[1] = 0.2954;
    native.qc.epipolar_dy[0] = 0.1229; native.qc.epipolar_dy[1] = 0.3544;
    native.qc.src_lost_pct[0] = 8.7; native.qc.src_lost_pct[1] = 8.8;
    c.modes.push_back(native);

    CalibrationMode crop;
    crop.sensor_mode = 2;
    crop.read[0] = 40; crop.read[1] = 30; crop.read[2] = 1920; crop.read[3] = 1440;
    crop.rect_width = 1920; crop.rect_height = 1440;
    crop.rect_f = 803.69; crop.rect_cx = 944.97; crop.rect_cy = 738.31;
    c.modes.push_back(crop);   // no qc: "not measured", which must stay that way

    CalibrationMode wide = native;
    wide.rect_width = 1920; wide.rect_height = 1440;
    wide.rect_f = 792.72; wide.rect_cx = 935.29; wide.rect_cy = 725.85;
    c.modes.push_back(wide);

    if (P1out) *P1out = P1;
    if (P2out) *P2out = P2;
    if (Qout) *Qout = Q;
    return c;
}

void testRoundTrip() {
    const StereoCalibration src = makeCalibration();
    std::string why;
    const std::string text = emitStereoCalibrationYaml(src, &why);
    CHECK(!text.empty());
    StereoCalibration got;
    CHECK(parseStereoCalibrationYaml(text, got, &why));
    // A second trip produces the same bytes: nothing drifts on an EEPROM read.
    CHECK(emitStereoCalibrationYaml(got) == text);

    CHECK(got.identity.format_version == 1);
    CHECK(got.identity.serial_num == "L6-TEST");
    CHECK(got.identity.source == CalibrationSource::HostFile);
    CHECK(got.distortion_model == DistortionModel::RationalPolynomial);
    CHECK(got.left.num_dist == 8);
    CHECK(got.left.fx == src.left.fx);          // exact: doubles are written in full
    CHECK(got.R2[4] == src.R2[4]);
    CHECK(got.modes.size() == 3);
    CHECK(got.modes[1].read[0] == 40 && got.modes[1].read[1] == 30);
    CHECK(got.modes[0].qc.present && !got.modes[0].qc.pass);
    CHECK(got.modes[0].qc.failed.size() == 1 && got.modes[0].qc.failed[0] == "dist_ratio_z");
    CHECK_NEAR(got.modes[0].qc.epipolar_dy[1], 0.3544, 1e-12);
    // Not written, not invented.
    CHECK(!isQualityMeasured(got.modes[0].qc.depth_error_max_pct));
    CHECK(!got.modes[1].qc.present);
    CHECK(got.quality.present && got.quality.num_views == 76);
    CHECK(got.quality.z_bands.size() == 5);
    CHECK(!isQualityMeasured(got.quality.z_log_ks));
    CHECK(got.qc_tool == "calib_studio test");
}

// The native mode expands to exactly what stereoRectify returned: the P2
// baseline term and Q come from R2*T, not from anything stored.
void testExpandMatchesStereoRectify() {
    cv::Mat P1, P2, Q;
    const StereoCalibration c = makeCalibration(&P1, &P2, &Q);
    StereoRectifyParams p;
    CHECK(expandCalibrationMode(c, 0, p));
    for (int i = 0; i < 12; ++i) {
        CHECK_NEAR(p.P1[i], P1.ptr<double>()[i], 1e-9);
        CHECK_NEAR(p.P2[i], P2.ptr<double>()[i], 1e-9);
    }
    for (int i = 0; i < 16; ++i) CHECK_NEAR(p.Q[i], Q.ptr<double>()[i], 1e-9);
    CHECK(p.outputWidth() == 2000 && p.outputHeight() == 1500);
    CHECK(p.qc.present && !p.qc.pass);
}

// A crop moves the principal point by the window origin and nothing else.
void testCropShiftsPrincipalPoint() {
    const StereoCalibration c = makeCalibration();
    StereoRectifyParams p;
    CHECK(expandCalibrationMode(c, 1, p));
    CHECK_NEAR(p.left.cx, c.left.cx - 40, 1e-12);
    CHECK_NEAR(p.left.cy, c.left.cy - 30, 1e-12);
    CHECK_NEAR(p.right.cx, c.right.cx - 40, 1e-12);
    CHECK(p.left.fx == c.left.fx && p.left.dist[5] == c.left.dist[5]);
    CHECK(p.left.width == 1920 && p.left.height == 1440);
    CHECK(p.R1[0] == c.R1[0] && p.R2[8] == c.R2[8]);
    CHECK_NEAR(p.P1[2], 944.97, 1e-12);
    CHECK(p.outputWidth() == 1920);
}

// A wide read keeps the full window as input and puts the smaller frame out.
void testWideReadOutputDiffersFromInput() {
    const StereoCalibration c = makeCalibration();
    StereoRectifyParams p;
    CHECK(expandCalibrationMode(c, 2, p));
    CHECK(p.left.width == 2000 && p.left.height == 1500);
    CHECK(p.outputWidth() == 1920 && p.outputHeight() == 1440);
    CHECK(p.left.cx == c.left.cx);
}

void testFindMode() {
    const StereoCalibration c = makeCalibration();
    CalibrationModeQuery q;
    q.sensor_mode = 2;
    CHECK(findCalibrationMode(c, q) == 1);

    // Mode 1 carries the native frame and a wide read: naming only the mode is
    // ambiguous, and must be reported as such rather than resolved by guess.
    q = CalibrationModeQuery{};
    q.sensor_mode = 1;
    CHECK(findCalibrationMode(c, q) == kAmbiguousCalibrationMode);
    q.out_w = 1920; q.out_h = 1440;
    CHECK(findCalibrationMode(c, q) == 2);
    q.out_w = 2000; q.out_h = 1500;
    CHECK(findCalibrationMode(c, q) == 0);

    // No nearest match.
    q = CalibrationModeQuery{};
    q.read_w = 1280; q.read_h = 720;
    CHECK(findCalibrationMode(c, q) == kNoCalibrationMode);
    StereoRectifyParams p;
    std::string why;
    CHECK(!selectStereoRectifyParams(c, q, p, &why));
    CHECK(why.find("1920x1440") != std::string::npos);   // says what the file does carry
}

// Each rule in CALIBRATION_FORMAT.md section 6, one broken file at a time.
void testRulesRefuse() {
    std::string why;
    {
        StereoCalibration c = makeCalibration();
        c.modes[1].read[0] = 100;   // 100 + 1920 > 2000
        CHECK(!validateStereoCalibration(c, &why));
        CHECK(emitStereoCalibrationYaml(c).empty());   // the writer refuses too
    }
    {
        // The window the distortion model never saw.
        StereoCalibration c = makeCalibration();
        c.solve_window[0] = 40; c.solve_window[1] = 14;
        c.solve_window[2] = 1920; c.solve_window[3] = 1440;
        c.left.width = c.right.width = 1920; c.left.height = c.right.height = 1440;
        CHECK(!validateStereoCalibration(c, &why));   // modes 0 and 2 read 2000x1500
        CHECK(why.find("outside solve.window") != std::string::npos);
    }
    {
        // T in millimetres -- the failure that is off by 1000 and looks fine.
        StereoCalibration c = makeCalibration();
        for (double& t : c.T) t *= 1000.0;
        CHECK(!validateStereoCalibration(c, &why));
        CHECK(why.find("millimetres") != std::string::npos);
    }
    {
        StereoCalibration c = makeCalibration();
        c.left.num_dist = 5;
        CHECK(!validateStereoCalibration(c, &why));
    }
    {
        StereoCalibration c = makeCalibration();
        c.modes.push_back(c.modes[1]);
        CHECK(!validateStereoCalibration(c, &why));
    }
    {
        StereoCalibration c = makeCalibration();
        c.identity.serial_num.clear();
        CHECK(!validateStereoCalibration(c, &why));
    }
    {
        StereoCalibration c = makeCalibration();
        c.modes.clear();
        CHECK(!validateStereoCalibration(c, &why));
    }
}

void testDocumentRules() {
    const std::string good = emitStereoCalibrationYaml(makeCalibration());
    StereoCalibration got;
    std::string why;

    std::string text = good;
    text.replace(text.find("format_version: 1"), 17, "format_version: 2");
    CHECK(!parseStereoCalibrationYaml(text, got, &why));

    text = good;
    text.erase(text.find("format_version: 1"), 17);
    CHECK(!parseStereoCalibrationYaml(text, got, &why));

    // The single-resolution layout this replaces is not a calibration any more.
    const std::string flat =
        "%YAML:1.0\n---\nformat_version: 1\nserial_num: X\ndistortion_model: plumb_bob\n"
        "left_width: 1280\nleft_height: 720\n";
    CHECK(!parseStereoCalibrationYaml(flat, got, &why));

    // Garbage is refused, not thrown.
    CHECK(!parseStereoCalibrationYaml("\x01\x02 not yaml {{{", got, &why));
    CHECK(!loadStereoCalibrationYaml("/nonexistent/calib.yaml", got, &why));
}

void testDistortionModelNames() {
    const DistortionModel all[] = {DistortionModel::None, DistortionModel::PlumbBob,
                                   DistortionModel::RationalPolynomial,
                                   DistortionModel::Equidistant};
    for (DistortionModel m : all) {
        DistortionModel back{};
        CHECK(parseDistortionModel(toString(m), back));
        CHECK(back == m);
    }
    DistortionModel ignored{};
    CHECK(!parseDistortionModel("no_such_model", ignored));
}

// Calibration provenance on Intrinsics.
//
// The point of the field is that two backends can report the same fx with very
// different standing behind it. A GMSL source with no calibration reports
// fx = width * 0.8, which is a plausible number and wrong; an eSP876 reports one
// decoded from its own flash. Downstream code decides whether to trust metric
// output by asking this, so the three things that must not drift are: the
// default is the untrustworthy one, isMeasured() agrees with that, and every
// enumerator has a name.
void testCalibrationSource() {
    // A freshly constructed model claims nothing. A backend that has not been
    // taught to say where its numbers came from must not be mistaken for one
    // that measured them.
    {
        Intrinsics i{};
        CHECK(i.calibration_source == CalibrationSource::Unknown);
        CHECK(!isMeasured(i.calibration_source));

        StereoIntrinsics s{};
        CHECK(s.calibration_source == CalibrationSource::Unknown);
        CHECK(s.left.calibration_source == CalibrationSource::Unknown);
        CHECK(s.right.calibration_source == CalibrationSource::Unknown);
    }

    // Measured means measured for this unit. An estimate derived from the frame
    // geometry is not, however reasonable it looks.
    CHECK(isMeasured(CalibrationSource::DeviceFlash));
    CHECK(isMeasured(CalibrationSource::HostFile));
    CHECK(isMeasured(CalibrationSource::DeviceEeprom));
    CHECK(!isMeasured(CalibrationSource::Estimated));
    CHECK(!isMeasured(CalibrationSource::Unknown));

    // Every enumerator has a distinct, non-empty name. Adding one without
    // teaching toString() about it would otherwise surface as a silent
    // "unknown" in a log, which is exactly the confusion this field exists to
    // remove.
    const CalibrationSource all[] = {
        CalibrationSource::Unknown,
        CalibrationSource::Estimated,
        CalibrationSource::HostFile,
        CalibrationSource::DeviceFlash,
        CalibrationSource::DeviceEeprom,
    };
    std::vector<std::string> names;
    for (CalibrationSource s : all) {
        const char* n = toString(s);
        CHECK(n != nullptr);
        CHECK(std::strlen(n) > 0);
        names.emplace_back(n);
    }
    for (std::size_t a = 0; a < names.size(); ++a)
        for (std::size_t b = a + 1; b < names.size(); ++b)
            CHECK(names[a] != names[b]);

    // The value travels with the data rather than being tracked alongside it:
    // copying a model carries its provenance.
    {
        Intrinsics src{};
        src.fx = 587.413;
        src.calibration_source = CalibrationSource::DeviceFlash;
        Intrinsics copy = src;
        CHECK(copy.calibration_source == CalibrationSource::DeviceFlash);
        CHECK(isMeasured(copy.calibration_source));
    }

}

void testThermalRoundTrip() {
    StereoCalibration src = makeCalibration();
    src.thermal.present = true;
    src.thermal.model_profile = "cns101";
    src.thermal.t_cal_c = 29.4375;
    src.thermal.t_min_c = 27.125;
    src.thermal.t_max_c = 32.875;
    src.thermal.samples = 45;
    src.thermal.t_knee_c = 28.0;
    src.thermal.t_upper_c = 40.5;
    src.thermal.alpha_f_per_c = 2.19e-4;
    src.thermal.dd_slope1_px_per_c = -0.0428;
    src.thermal.dd_static_px = 0.0;
    src.thermal.reference_fx_px = 780.0;
    src.thermal.dy_slope_px_per_c = 0.0220;
    src.thermal.measured_at = "2026-12-16T03:00:00Z";
    src.thermal.method = "capture_qc_log+thermal_drift";

    std::string why;
    const std::string text = emitStereoCalibrationYaml(src, &why);
    CHECK(!text.empty());
    StereoCalibration got;
    CHECK(parseStereoCalibrationYaml(text, got, &why));
    CHECK(emitStereoCalibrationYaml(got) == text);
    CHECK(got.thermal.present);
    CHECK(got.thermal.model_profile == "cns101");
    CHECK_NEAR(got.thermal.t_cal_c, 29.4375, 1e-12);
    CHECK_NEAR(got.thermal.t_min_c, 27.125, 1e-12);
    CHECK_NEAR(got.thermal.t_max_c, 32.875, 1e-12);
    CHECK(got.thermal.samples == 45);
    CHECK_NEAR(got.thermal.t_knee_c, 28.0, 1e-12);
    CHECK_NEAR(got.thermal.t_upper_c, 40.5, 1e-12);
    CHECK_NEAR(got.thermal.alpha_f_per_c, 2.19e-4, 1e-12);
    CHECK_NEAR(got.thermal.dd_slope1_px_per_c, -0.0428, 1e-12);
    CHECK_NEAR(got.thermal.reference_fx_px, 780.0, 1e-12);
    CHECK_NEAR(got.thermal.dy_slope_px_per_c, 0.0220, 1e-12);
    CHECK(got.thermal.measured_at == "2026-12-16T03:00:00Z");
    CHECK(got.thermal.method == "capture_qc_log+thermal_drift");

    StereoRectifyParams p;
    CHECK(expandCalibrationMode(got, 0, p));
    CHECK(p.thermal.present);
    CHECK_NEAR(p.thermal.t_cal_c, 29.4375, 1e-12);
    CHECK_NEAR(p.thermal.dd_slope1_px_per_c, -0.0428, 1e-12);

    // Partial thermal block (temperature only, no model curve yet).
    StereoCalibration tempOnly = makeCalibration();
    tempOnly.thermal.present = true;
    tempOnly.thermal.t_cal_c = 25.5;
    tempOnly.thermal.samples = 12;
    const std::string text2 = emitStereoCalibrationYaml(tempOnly, &why);
    CHECK(!text2.empty());
    StereoCalibration got2;
    CHECK(parseStereoCalibrationYaml(text2, got2, &why));
    CHECK(got2.thermal.present);
    CHECK_NEAR(got2.thermal.t_cal_c, 25.5, 1e-12);
    CHECK(got2.thermal.samples == 12);
    CHECK(!isThermalTempSet(got2.thermal.t_knee_c));
    CHECK(got2.thermal.reference_fx_px == 0.0);
}

} // namespace

NXTEST_CASE(calib_format) {
    testCalibrationSource();
    testRoundTrip();
    testThermalRoundTrip();
    testExpandMatchesStereoRectify();
    testCropShiftsPrincipalPoint();
    testWideReadOutputDiffersFromInput();
    testFindMode();
    testRulesRefuse();
    testDocumentRules();
    testDistortionModelNames();
    return nxtest::report("calib_format");
}
