// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// The eSP876 flash decode, where it can be exercised without the camera.
//
// The decode itself needs the layout module and a real block, so what is
// checked here is the boundary: a caller that hands over something that is not
// a calibration block must get false, not a plausible-looking model and not a
// crash. That boundary is what a backup-verification tool and the open path
// both sit behind.
#include "check.hpp"
#include "cndcam/device_calibration.hpp"

#include <vector>

using namespace cndcam;

namespace {

// The CND110's real numbers: calibrated 1920x1440, streams 1280x720. The chip
// scales by 2/3 to 1280x960 and centre-crops 120 rows off each edge.
void testScaleToStream() {
    Intrinsics i{};
    i.fx = 789.883545; i.fy = 789.883545;
    i.cx = 972.588135; i.cy = 713.823;
    i.width = 1920; i.height = 1440;

    CHECK(scaleIntrinsicsToStream(i, 1920, 1440, 1280, 720));
    CHECK_NEAR(i.fx, 526.589, 1e-3);
    CHECK_NEAR(i.fy, 526.589, 1e-3);
    CHECK_NEAR(i.cx, 648.392, 1e-3);
    CHECK_NEAR(i.cy, 355.882, 1e-3);
    CHECK(i.width == 1280);
    CHECK(i.height == 720);

    // Matching sizes change nothing, which is the G100+ case: calibrated and
    // streamed at 1280x720.
    Intrinsics same{};
    same.fx = 587.413; same.cx = 626.646; same.cy = 359.193;
    same.width = 1280; same.height = 720;
    const Intrinsics before = same;
    CHECK(scaleIntrinsicsToStream(same, 1280, 720, 1280, 720));
    CHECK_NEAR(same.fx, before.fx, 1e-12);
    CHECK_NEAR(same.cx, before.cx, 1e-12);

    // A uniform downscale with no crop.
    Intrinsics half{};
    half.fx = 800.0; half.fy = 800.0; half.cx = 960.0; half.cy = 540.0;
    CHECK(scaleIntrinsicsToStream(half, 1920, 1080, 960, 540));
    CHECK_NEAR(half.fx, 400.0, 1e-9);
    CHECK_NEAR(half.cx, 480.0, 1e-9);
    CHECK_NEAR(half.cy, 270.0, 1e-9);
}

// A principal point that lands far from the centre means the chip did something
// other than scale and centre-crop. Saying so beats reporting a focal length
// that still looks like one.
void testImplausibleIsRefused() {
    Intrinsics odd{};
    odd.fx = 800.0; odd.fy = 800.0;
    odd.cx = 50.0;  odd.cy = 40.0;      // nowhere near the centre of anything
    const Intrinsics before = odd;
    CHECK(!scaleIntrinsicsToStream(odd, 1920, 1440, 1280, 720));
    CHECK_NEAR(odd.fx, before.fx, 1e-12);
    CHECK_NEAR(odd.cx, before.cx, 1e-12);

    Intrinsics bad{};
    bad.fx = 800.0; bad.cx = 640.0; bad.cy = 360.0;
    CHECK(!scaleIntrinsicsToStream(bad, 0, 1440, 1280, 720));
    CHECK(!scaleIntrinsicsToStream(bad, 1920, 1440, 1280, 0));
}

} // namespace

NXTEST_CASE(device_calibration) {
    testScaleToStream();
    testImplausibleIsRefused();

    StereoRectifyParams out{};
    out.left.fx = 4321.0;   // sentinel: a declined decode must not touch it

    // Too short to hold the fields the layout names.
    CHECK(!decodeEsp876CalibrationBlock({}, out));
    CHECK(!decodeEsp876CalibrationBlock(std::vector<std::uint8_t>(16, 0), out));
    CHECK(!decodeEsp876CalibrationBlock(std::vector<std::uint8_t>(512, 0xFF), out));

    // Right size, wrong content. A blank part reads as 0xFF everywhere and an
    // erased one as zeros; neither is a calibration, and both have to be
    // refused rather than decoded into whatever those bytes happen to mean.
    CHECK(!decodeEsp876CalibrationBlock(std::vector<std::uint8_t>(4096, 0x00), out));
    CHECK(!decodeEsp876CalibrationBlock(std::vector<std::uint8_t>(4096, 0xFF), out));

    CHECK_NEAR(out.left.fx, 4321.0, 1e-12);

    // Reading from a device declines cleanly when there is none, whether or not
    // this build has a layout module. Both answers are legitimate; crashing is
    // not, and neither is reporting success.
    StereoRectifyParams from_device{};
    const bool read_ok = readEsp876Calibration("/dev/null", from_device);
    CHECK(!read_ok);
    if (!esp876CalibrationAvailable()) {
        CHECK(!decodeEsp876CalibrationBlock(std::vector<std::uint8_t>(4096, 0x5A), out));
    }
    return nxtest::report("device_calibration");
}
