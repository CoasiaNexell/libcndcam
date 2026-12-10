// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_stereo_recal -- measure how far a stereo calibration has drifted on saved raw
// pairs, and optionally store the correction.
//
//   cndcam_stereo_recal --calib calib.yaml --pairs <dir> [--max N] [--sensor-mode M]
//                [--out-size WxH] [--store block|fold --out out.yaml]
//
// <dir> holds left_*.png / right_*.png raw pairs as a capture saved them (the
// calibration tool's captured_calib_img/). The mode is the one whose read size
// matches the images and, when more than one does, whose output is --out-size
// (default: the read size, no wide read). Two passes: the first measures the row error under the
// calibration as it is and fits a correction; the second re-measures the same
// pairs with it applied, which is the check that it helped.
#include "cndcam/rectify_correction.hpp"
#include "cndcam/rectify_params.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <string>
#include <vector>

using namespace cndcam;
namespace fs = std::filesystem;

namespace {

ImageBuffer view(const cv::Mat& m) {
    ImageBuffer b;
    b.data = m.data; b.width = m.cols; b.height = m.rows;
    b.stride = static_cast<int>(m.step);
    b.format = m.channels() == 1 ? PixelFormat::GRAY8 : PixelFormat::BGR8;
    return b;
}

void print(const char* tag, const RecalibrationEstimate& e, double f) {
    if (!e.ok) {
        std::printf("  %-8s no answer: %s\n", tag, e.reason.c_str());
        return;
    }
    std::printf("  %-8s %d/%d matches  row error: median %+.3f, |dy| median %.3f p95 %.3f rms %.3f px"
                " -> fit leaves |dy| %.3f p95 %.3f rms %.3f px\n", tag, e.inliers, e.samples, e.dy_median_before,
                e.dy_abs_median_before, e.dy_abs_p95_before, e.dy_rms_before, e.dy_abs_median_after,
                e.dy_abs_p95_after, e.dy_rms_after);
    std::printf("  %-8s delta: pitch %+.3f px (%+.4f deg)  roll %+.4f deg%s  vscale %+.5f%s\n", "",
                e.delta.pitch_rad * f, e.delta.pitch_rad * 57.29578, e.delta.roll_rad * 57.29578,
                e.small_roll ? " (too small to apply)" : e.fitted_roll ? "" : " (not fitted)", e.delta.vscale,
                e.small_vscale ? " (too small to apply)" : e.fitted_vscale ? "" : " (not fitted)");
}

std::string utcNow() {
    char b[32];
    const std::time_t t = std::time(nullptr);
    std::tm utc{};
    if (!cndcam::detail::utcTime(t, utc)) return {};
    std::strftime(b, sizeof(b), "%Y-%m-%dT%H:%M:%SZ", &utc);
    return b;
}

}  // namespace

int main(int argc, char** argv) {
    std::string calib, pairs, store, out;
    int max_pairs = 20, sensor_mode = -1, out_w = 0, out_h = 0;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--calib" && i + 1 < argc) calib = argv[++i];
        else if (a == "--pairs" && i + 1 < argc) pairs = argv[++i];
        else if (a == "--max" && i + 1 < argc) max_pairs = std::atoi(argv[++i]);
        else if (a == "--sensor-mode" && i + 1 < argc) sensor_mode = std::atoi(argv[++i]);
        else if (a == "--out-size" && i + 1 < argc) {
#if defined(_MSC_VER)
            const int converted = ::sscanf_s(argv[++i], "%dx%d", &out_w, &out_h);
#else
            const int converted = std::sscanf(argv[++i], "%dx%d", &out_w, &out_h);
#endif
            if (converted != 2) { std::printf("--out-size wants WxH\n"); return 2; }
        }
        else if (a == "--store" && i + 1 < argc) store = argv[++i];
        else if (a == "--out" && i + 1 < argc) out = argv[++i];
        else { std::printf("see src/tools/stereo_recal/README.md for usage\n"); return 2; }
    }
    if (calib.empty() || pairs.empty() || (!store.empty() && (out.empty() || (store != "block" && store != "fold")))) {
        std::printf("usage: cndcam_stereo_recal --calib <yaml> --pairs <dir> [--max N] [--sensor-mode M]\n"
                    "                    [--out-size WxH] [--store block|fold --out <yaml>]\n");
        return 2;
    }

    StereoCalibration cal;
    std::string why;
    if (!loadStereoCalibrationYaml(calib, cal, &why)) {
        std::printf("%s: %s\n", calib.c_str(), why.c_str());
        return 1;
    }

    std::vector<std::pair<fs::path, fs::path>> list;
    for (const auto& e : fs::directory_iterator(pairs)) {
        const std::string n = e.path().filename().string();
        if (n.rfind("left_", 0) != 0 || e.path().extension() != ".png") continue;
        const fs::path r = e.path().parent_path() / ("right_" + n.substr(5));
        if (fs::exists(r)) list.emplace_back(e.path(), r);
    }
    std::sort(list.begin(), list.end());
    if (list.empty()) { std::printf("no left_*.png / right_*.png pairs in %s\n", pairs.c_str()); return 1; }
    // An even spread over the session rather than its first N.
    std::vector<std::pair<fs::path, fs::path>> use;
    const std::size_t n = std::min<std::size_t>(list.size(), static_cast<std::size_t>(std::max(1, max_pairs)));
    for (std::size_t i = 0; i < n; ++i) use.push_back(list[i * list.size() / n]);

    const cv::Mat probe = cv::imread(use[0].first.string(), cv::IMREAD_GRAYSCALE);
    CalibrationModeQuery q;
    q.sensor_mode = sensor_mode;
    q.read_w = probe.cols;
    q.read_h = probe.rows;
    q.out_w = out_w;
    q.out_h = out_h;
    if (findCalibrationMode(cal, q) == kAmbiguousCalibrationMode && out_w == 0) {
        q.out_w = probe.cols;   // the plain crop of this read
        q.out_h = probe.rows;
    }
    StereoRectifyParams params;
    if (!selectStereoRectifyParams(cal, q, params, &why)) {
        std::printf("%dx%d: %s\n", probe.cols, probe.rows, why.c_str());
        return 1;
    }
    const double f = params.P1[0];
    std::printf("calibration %s (%s, format %d%s), mode %dx%d read %d,%d, f %.2f\n", cal.identity.serial_num.c_str(),
                cal.identity.calibrated_at.c_str(), cal.identity.format_version,
                cal.correction.present ? ", carries a correction" : "", params.rect_width, params.rect_height,
                params.read[0], params.read[1], f);
    std::printf("pairs: %zu of %zu in %s\n", use.size(), list.size(), pairs.c_str());

    Recalibrator rc(params);
    auto pass = [&](const char* tag) {
        rc.clearSamples();
        for (const auto& p : use) {
            const cv::Mat l = cv::imread(p.first.string(), cv::IMREAD_GRAYSCALE);
            const cv::Mat r = cv::imread(p.second.string(), cv::IMREAD_GRAYSCALE);
            if (l.empty() || r.empty() || !rc.addRawPair(view(l), view(r)))
                std::printf("  %s: no matches in %s\n", tag, p.first.filename().string().c_str());
        }
        const RecalibrationEstimate e = rc.estimate();
        print(tag, e, f);
        return e;
    };
    const RecalibrationEstimate first = pass("as is");
    if (!first.ok) return 1;
    rc.setCorrection(first.total);
    const RecalibrationEstimate check = pass("corrected");
    if (!check.ok) return 1;
    const RectifyCorrection& a = check.absolute;
    std::printf("correction vs the solve: pitch %+.4f deg (%+.3f px here)  roll %+.4f deg  vscale %+.5f\n",
                a.pitch_rad * 57.29578, a.pitch_rad * f, a.roll_rad * 57.29578, a.vscale);
    std::printf("row error |dy| median %.3f -> %.3f px, p95 %.3f -> %.3f px, rms %.3f -> %.3f px\n",
                first.dy_abs_median_before, check.dy_abs_median_before, first.dy_abs_p95_before,
                check.dy_abs_p95_before, first.dy_rms_before, check.dy_rms_before);
    if (check.dy_abs_median_before >= first.dy_abs_median_before) {
        std::printf("the correction does not help these pairs; nothing to store\n");
        return store.empty() ? 0 : 1;
    }

    if (!store.empty()) {
        CalibrationCorrection meta;
        meta.measured_at = utcNow();
        meta.method = "stereo_recal, " + std::to_string(use.size()) + " pairs";
        meta.samples = check.samples;
        meta.dy_rms_before = first.dy_rms_before;
        meta.dy_rms_after = check.dy_rms_before;
        const CorrectionStorage how = store == "block" ? CorrectionStorage::Block : CorrectionStorage::FoldIntoSolve;
        if (!storeRectifyCorrection(cal, check.absolute, how, meta, &why) ||
            !saveStereoCalibrationYaml(out, cal, &why)) {
            std::printf("not stored: %s\n", why.c_str());
            return 1;
        }
        std::printf("stored as %s -> %s (format %d)\n", store == "block" ? "a correction block" : "R2", out.c_str(),
                    store == "block" ? 2 : 1);
    }
    return 0;
}
