// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// The public C++ API across the library boundary: dllimport on Windows. No camera opens.
#include "check.hpp"
#include "cndcam/live_rectification.hpp"
#include "cndcam/recalibration_session.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam/stereo_pipeline.hpp"

NXTEST_CASE(dll_interface) {
    using namespace cndcam;
    CameraIntrinsics camera;
    Undistorter undistorter(camera);
    CHECK(!undistorter.ready());
    StereoRectifyParams params;
    Rectifier rectifier(params, RectifyDevice::Cpu);
    CHECK(!rectifier.ready());
    CHECK(!rectifier.cudaOutputLease());
    Recalibrator recalibrator(params);
    CHECK(!recalibrator.ready());
    CHECK(recalibrator.sampleCount() == 0);
    RecalibrationSession session(params, [](const RectifyCorrection&) { return true; });
    (void)session.status();

    int writes = 0;
    LiveRectification::Hooks hooks;
    hooks.set_correction = [&](const RectifyCorrection&) { ++writes; return true; };
    hooks.correction = [] { return RectifyCorrection{}; };
    LiveRectification live(params, hooks);
    CHECK(live.attached());
    CHECK(live.setCorrection({}));
    CHECK(writes == 1);
    live.detach();
    CHECK(!live.attached());

    LiveRectification::Pair pair;
    pair.left = {1, 2}; pair.right = {3, 4};
    pair.width = 2; pair.height = 1; pair.stride = 2;
    pair.format = PixelFormat::GRAY8;
    CHECK(pair.leftView().data == pair.left.data());
    CHECK(pair.rightView().data == pair.right.data());
    auto copy = pair;
    CHECK(copy.left == pair.left && copy.left.data() != pair.left.data());
    CHECK(copy.leftView().data == copy.left.data());

    RectifiedFrame frame;
    frame.input_left = cv::Mat::zeros(1, 2, CV_8UC1);
    CHECK(frame.empty());
    StereoPipeline pipeline;
    CHECK(!pipeline.isOpen());
    CHECK(!pipeline.source());
    pipeline.close();

    return nxtest::report("dll_interface");
}
