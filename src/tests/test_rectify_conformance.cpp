// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// The rectified frame is the same on every platform the camera runs on.
//
// The reference is OpenCV's fixed-point path: a CV_16SC2 map (integer source
// coordinates plus a 1/32 px fraction) applied by cv::remap with 15-bit
// bilinear weights. It is integer arithmetic from the map on, so x86 and ARM
// give the same bytes, and the hash below pins them: a platform, compiler or
// OpenCV version that rectifies differently fails here rather than in the field.
//
// Three checks:
//   1. The reference, computed in this test, hashes to the golden value.
//   2. Rectifier gives the reference. A CPU build gives it byte for byte. A
//      device build samples the same points (its float maps are converted from
//      the fixed-point ones) but weighs them in float, so it is held to a
//      tolerance, and the numbers are printed either way.
//   3. RectifyDevice::Cpu gives the reference byte for byte on any build.
//
// Inputs are made here, from integer arithmetic only, so nothing about the
// platform reaches them. CNDCAM_TEST_DUMP_DIR=<dir> writes the images for a
// look when a check fails.
#include "cndcam/rectify.hpp"
#include "cndcam/detail/portable_crt.hpp"
#include "check.hpp"

#include <opencv2/calib3d.hpp>
#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace cndcam;

namespace {

// Edges at several scales, smooth gradients and pixel noise: what remap's
// rounding shows up on, all from integer math.
cv::Mat sceneImage(int width, int height, std::uint32_t seed) {
    cv::Mat m(height, width, CV_8UC3);
    for (int y = 0; y < height; ++y) {
        for (int x = 0; x < width; ++x) {
            std::uint32_t h = static_cast<std::uint32_t>(x) * 73856093u ^
                              static_cast<std::uint32_t>(y) * 19349663u ^ seed;
            h ^= h >> 13; h *= 0x5bd1e995u; h ^= h >> 15;
            const int checker = ((x / 16 + y / 16) & 1) ? 170 : 40;
            const int fine = ((x / 3 + y / 5) & 1) ? 30 : 0;
            const int noise = static_cast<int>(h & 31) - 16;
            const int b = checker + fine + noise;
            const int g = (x * 255) / (width - 1) / 2 + noise + ((y / 24) & 1) * 80;
            const int r = (y * 255) / (height - 1) / 2 + fine + ((x / 40) & 1) * 90;
            m.at<cv::Vec3b>(y, x) = cv::Vec3b(cv::saturate_cast<uchar>(b), cv::saturate_cast<uchar>(g),
                                              cv::saturate_cast<uchar>(r));
        }
    }
    return m;
}

ImageBuffer bgr(const cv::Mat& m) {
    return {m.data, m.cols, m.rows, static_cast<int>(m.step), PixelFormat::BGR8};
}

cv::Mat view(const ImageBuffer& b) {
    return cv::Mat(b.height, b.width, CV_8UC3, const_cast<std::uint8_t*>(b.data), b.stride);
}

std::uint64_t fnv1a(const cv::Mat& m) {
    std::uint64_t h = 1469598103934665603ull;
    const std::size_t row = static_cast<std::size_t>(m.cols) * m.elemSize();
    for (int y = 0; y < m.rows; ++y) {
        const std::uint8_t* p = m.ptr<std::uint8_t>(y);
        for (std::size_t i = 0; i < row; ++i) { h ^= p[i]; h *= 1099511628211ull; }
    }
    return h;
}

cv::Mat K(const CameraIntrinsics& c) {
    return cv::Mat(cv::Matx33d(c.fx, 0, c.cx, 0, c.fy, c.cy, 0, 0, 1));
}

// The reference, built independently of Rectifier from the same parameters.
cv::Mat referenceRectify(const StereoRectifyParams& p, bool left, const cv::Mat& image) {
    const CameraIntrinsics& c = left ? p.left : p.right;
    const cv::Mat R(3, 3, CV_64F, const_cast<double*>(left ? p.R1 : p.R2));
    const cv::Mat P(3, 4, CV_64F, const_cast<double*>(left ? p.P1 : p.P2));
    const cv::Size out(p.outputWidth(), p.outputHeight());
    cv::Mat m1, m2, result;
    if (p.distortion_model == DistortionModel::Equidistant) {
        const cv::Mat D(1, 4, CV_64F, const_cast<double*>(c.dist));
        cv::fisheye::initUndistortRectifyMap(K(c), D, R, P, out, CV_16SC2, m1, m2);
    } else {
        const cv::Mat D(1, c.num_dist, CV_64F, const_cast<double*>(c.dist));
        cv::initUndistortRectifyMap(K(c), D, R, P, out, CV_16SC2, m1, m2);
    }
    cv::remap(image, result, m1, m2, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar());
    return result;
}

void dump(const std::string& name, const cv::Mat& image) {
    const std::string dir = cndcam::detail::environmentVariable("CNDCAM_TEST_DUMP_DIR");
    if (!dir.empty()) cv::imwrite(dir + "/" + name + ".png", image);
}

struct Diff {
    int max = 0;
    double mean = 0.0;
    double differing_pct = 0.0;
};

Diff compare(const cv::Mat& got, const cv::Mat& want) {
    cv::Mat d;
    cv::absdiff(got, want, d);
    Diff out;
    double mx = 0.0;
    cv::minMaxLoc(d.reshape(1), nullptr, &mx);
    out.max = static_cast<int>(mx);
    const cv::Scalar s = cv::mean(d);
    out.mean = (s[0] + s[1] + s[2]) / 3.0;
    out.differing_pct = 100.0 * cv::countNonZero(d.reshape(1)) / static_cast<double>(d.total() * 3);
    return out;
}

// A wide-read pinhole rig like a CNS module: rotated rectification, a
// principal point off centre, five plumb_bob terms with a strong k1.
StereoRectifyParams pinholeRig() {
    StereoRectifyParams p;
    CameraIntrinsics l, r;
    l.width = r.width = 640; l.height = r.height = 480;
    l.fx = 521.37; l.fy = 520.91; l.cx = 318.62; l.cy = 243.18;
    r.fx = 519.84; r.fy = 519.52; r.cx = 322.07; r.cy = 238.45;
    const double dl[5] = {-0.3127, 0.1189, 0.00071, -0.00053, -0.0214};
    const double dr[5] = {-0.3081, 0.1142, -0.00044, 0.00068, -0.0198};
    for (int i = 0; i < 5; ++i) { l.dist[i] = dl[i]; r.dist[i] = dr[i]; }
    l.num_dist = r.num_dist = 5;
    p.left = l; p.right = r;
    const double R1[9] = {0.99977151144381238, -0.0041255930349996025, -0.020973897765185195,
                          0.0038736056557467872, 0.99992000400658643, -0.012040795932661719,
                          0.021021895361233351, 0.011956800139577447, 0.99970751464908159};
    const double R2[9] = {0.99982000689989414, -0.0060895365606327984, -0.017968621181722013,
                          0.0059095434605269705, 0.99993200260662674, -0.010053231280998222,
                          0.018028618881757292, 0.0099452354209347265, 0.999788008126542};
    std::copy(R1, R1 + 9, p.R1);
    std::copy(R2, R2 + 9, p.R2);
    const double f = 468.25, cx = 297.5, cy = 221.75;
    const double P[12] = {f, 0, cx, 0, 0, f, cy, 0, 0, 0, 1, 0};
    std::copy(P, P + 12, p.P1);
    std::copy(P, P + 12, p.P2);
    p.P2[3] = -f * 0.06;
    p.rect_width = 600;
    p.rect_height = 448;
    return p;
}

StereoRectifyParams fisheyeRig() {
    StereoRectifyParams p = pinholeRig();
    p.distortion_model = DistortionModel::Equidistant;
    const double dl[4] = {0.0712, -0.0231, 0.0094, -0.0037};
    const double dr[4] = {0.0689, -0.0207, 0.0081, -0.0031};
    for (int i = 0; i < 4; ++i) { p.left.dist[i] = dl[i]; p.right.dist[i] = dr[i]; }
    p.left.num_dist = p.right.num_dist = 4;
    return p;
}

// Golden hashes of the reference output, left then right. They change only
// when the inputs above or the definition of the reference do; a platform
// that disagrees rectifies differently from the one the calibration was
// checked on.
struct Case {
    const char* name;
    StereoRectifyParams params;
    std::uint64_t golden_left;
    std::uint64_t golden_right;
};

// Largest per-channel difference a device path may show against the reference.
// Same sample points, float weights instead of 15-bit fixed point: one level.
constexpr int kDeviceTolerance = 1;

void runCase(const Case& c) {
    const cv::Mat left = sceneImage(c.params.left.width, c.params.left.height, 0x9e3779b9u);
    const cv::Mat right = sceneImage(c.params.right.width, c.params.right.height, 0x7f4a7c15u);

    const cv::Mat want_l = referenceRectify(c.params, true, left);
    const cv::Mat want_r = referenceRectify(c.params, false, right);
    const std::uint64_t hl = fnv1a(want_l), hr = fnv1a(want_r);
    std::printf("  %s reference: left %016llx right %016llx\n", c.name,
                static_cast<unsigned long long>(hl), static_cast<unsigned long long>(hr));
    CHECK(hl == c.golden_left);
    CHECK(hr == c.golden_right);

    Rectifier rect(c.params);
    CHECK(rect.ready());
    if (!rect.ready()) return;
    CHECK(rect.rectify(bgr(left), bgr(right)));
    const cv::Mat got_l = view(rect.leftRect()).clone();
    const cv::Mat got_r = view(rect.rightRect()).clone();
    CHECK(got_l.size() == want_l.size() && got_r.size() == want_r.size());
    if (got_l.size() != want_l.size() || got_r.size() != want_r.size()) return;

    const bool device = rect.hasCudaOutput();
    const Diff dl = compare(got_l, want_l), dr = compare(got_r, want_r);
    std::printf("  %s %s vs reference: left max %d mean %.4f differ %.3f%%, "
                "right max %d mean %.4f differ %.3f%%\n",
                c.name, device ? "device" : "cpu", dl.max, dl.mean, dl.differing_pct, dr.max,
                dr.mean, dr.differing_pct);
    const int tolerance = device ? kDeviceTolerance : 0;
    CHECK(dl.max <= tolerance);
    CHECK(dr.max <= tolerance);

    // The reference path on request, whatever the build: byte-exact everywhere.
    Rectifier cpu(c.params, RectifyDevice::Cpu);
    CHECK(cpu.ready());
    CHECK(!cpu.hasCudaOutput());
    CHECK(cpu.rectify(bgr(left), bgr(right)));
    const Diff cl = compare(view(cpu.leftRect()), want_l), cr = compare(view(cpu.rightRect()), want_r);
    std::printf("  %s cpu (forced) vs reference: left max %d, right max %d\n", c.name, cl.max, cr.max);
    CHECK(cl.max == 0);
    CHECK(cr.max == 0);

    dump(std::string(c.name) + "_input_left", left);
    dump(std::string(c.name) + "_reference_left", want_l);
    dump(std::string(c.name) + "_rectifier_left", got_l);
}

} // namespace

NXTEST_CASE(rectify_conformance) {
    const Case cases[] = {
        {"pinhole", pinholeRig(), 0x07ea5e71c50a832cull, 0x95297097bfdab509ull},
        {"fisheye", fisheyeRig(), 0xb98820e647c77a79ull, 0x97b0e19baaf286bcull},
    };
    for (const Case& c : cases) runCase(c);
    return nxtest::report("rectify_conformance");
}
