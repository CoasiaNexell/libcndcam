// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/rectify.hpp"
#include "check.hpp"
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <cstdint>
#include <vector>

using namespace cndcam;

namespace {

CameraIntrinsics makeCamera(int width, int height) {
    CameraIntrinsics camera;
    camera.width = width; camera.height = height;
    camera.fx = 100.0; camera.fy = 100.0;
    camera.cx = (width - 1) / 2.0; camera.cy = (height - 1) / 2.0;
    return camera;
}

ImageBuffer makeGray(const std::vector<std::uint8_t>& pixels, int width, int height) {
    return {pixels.data(), width, height, width, PixelFormat::GRAY8};
}

StereoRectifyParams identityRig(const CameraIntrinsics& camera) {
    StereoRectifyParams p;
    p.left = camera; p.right = camera;
    p.R1[0] = p.R1[4] = p.R1[8] = 1.0;
    p.R2[0] = p.R2[4] = p.R2[8] = 1.0;
    p.P1[0] = p.P1[5] = p.P2[0] = p.P2[5] = camera.fx;
    p.P1[2] = p.P2[2] = camera.cx;
    p.P1[6] = p.P2[6] = camera.cy;
    p.P1[10] = p.P2[10] = 1.0;
    return p;
}

cv::Mat pattern(int width, int height) {
    cv::Mat m(height, width, CV_8UC3);
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width; ++x)
            m.at<cv::Vec3b>(y, x) = cv::Vec3b(static_cast<uchar>(x * 4), static_cast<uchar>(y * 5),
                                              static_cast<uchar>(((x / 8 + y / 8) % 2) * 255));
    return m;
}

ImageBuffer bgr(const cv::Mat& m) {
    return {m.data, m.cols, m.rows, static_cast<int>(m.step), PixelFormat::BGR8};
}

double meanAbsDiff(const ImageBuffer& out, const cv::Mat& want) {
    const cv::Mat got(out.height, out.width, CV_8UC3, const_cast<std::uint8_t*>(out.data), out.stride);
    cv::Mat d;
    cv::absdiff(got, want, d);
    const cv::Scalar m = cv::mean(d);
    return (m[0] + m[1] + m[2]) / 3.0;
}

// An equidistant calibration is mapped with cv::fisheye, as the calibration
// tool maps it -- not read as plumb_bob k1 k2 p1 p2, which is wrong everywhere.
void testFisheye() {
    constexpr int w = 64, h = 48;
    CameraIntrinsics cam;
    cam.width = w; cam.height = h; cam.fx = cam.fy = 40.0; cam.cx = 31.5; cam.cy = 23.5;
    cam.dist[0] = 0.08; cam.dist[1] = -0.02; cam.dist[2] = 0.01; cam.dist[3] = -0.005;
    cam.num_dist = 4;
    StereoRectifyParams p = identityRig(cam);
    p.distortion_model = DistortionModel::Equidistant;
    const cv::Mat img = pattern(w, h);

    Rectifier r(p);
    CHECK(r.ready());
    CHECK(r.rectify(bgr(img), bgr(img)));

    const cv::Mat K = cv::Mat(cv::Matx33d(cam.fx, 0, cam.cx, 0, cam.fy, cam.cy, 0, 0, 1));
    const cv::Mat D = cv::Mat(cv::Matx14d(cam.dist[0], cam.dist[1], cam.dist[2], cam.dist[3]));
    cv::Mat mx, my, want_fisheye, want_pinhole;
    cv::fisheye::initUndistortRectifyMap(K, D, cv::Mat::eye(3, 3, CV_64F), K, cv::Size(w, h),
                                         CV_32FC1, mx, my);
    cv::remap(img, want_fisheye, mx, my, cv::INTER_LINEAR);
    cv::initUndistortRectifyMap(K, D, cv::Mat::eye(3, 3, CV_64F), K, cv::Size(w, h), CV_32FC1,
                                mx, my);
    cv::remap(img, want_pinhole, mx, my, cv::INTER_LINEAR);

    // The fixed-point maps of a CPU build round to 1/32 px, so allow a level.
    CHECK(meanAbsDiff(r.leftRect(), want_fisheye) < 1.0);
    CHECK(meanAbsDiff(r.leftRect(), want_pinhole) > 3.0);
}

// A mode whose output exceeds what the window delivers gets no rectifier.
void testOutputLargerThanInput() {
    StereoRectifyParams p = identityRig(makeCamera(8, 6));
    p.rect_width = 10;
    p.rect_height = 6;
    Rectifier r(p);
    CHECK(!r.ready());
    p.rect_width = 6;   // a wide read: less out than in
    p.rect_height = 4;
    Rectifier wide(p);
    CHECK(wide.ready());
}

} // namespace

NXTEST_CASE(rectify) {
    testFisheye();
    testOutputLargerThanInput();
    constexpr int width = 8, height = 6;
    const CameraIntrinsics camera = makeCamera(width, height);
    std::vector<std::uint8_t> left(width * height, 100);
    std::vector<std::uint8_t> right(width * height, 150);

    Undistorter undistorter(camera);
    CHECK(undistorter.ready());
    CHECK(undistorter.undistort(makeGray(left, width, height)));
    CHECK(!undistorter.output().empty());

    StereoRectifyParams params;
    params.left = camera; params.right = camera;
    params.R1[0] = params.R1[4] = params.R1[8] = 1.0;
    params.R2[0] = params.R2[4] = params.R2[8] = 1.0;
    params.P1[0] = params.P1[5] = 100.0;
    params.P1[2] = params.P2[2] = camera.cx;
    params.P1[6] = params.P2[6] = camera.cy;
    params.P2[0] = params.P2[5] = 100.0;
    params.P2[3] = -10.0;

    Rectifier rectifier(params);
    CHECK(rectifier.ready());
    CHECK(rectifier.rectify(makeGray(left, width, height),
                            makeGray(right, width, height)));
    CHECK(!rectifier.leftRect().empty());
    CHECK(!rectifier.rightRect().empty());
    CHECK_NEAR(rectifier.baseline(), 0.1, 1e-12);
    return nxtest::report("rectify");
}
