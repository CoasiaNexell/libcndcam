// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/calc_depth_factory.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/live_rectification.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam/stereo_pipeline.hpp"
#include "cndcam/thermal_model.hpp"
#include "check.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <atomic>
#include <cmath>
#include <cstdio>
#include <chrono>
#include <filesystem>
#include <memory>
#include <thread>
#include <string>

using namespace cndcam;

namespace {

StereoRectifyParams makeRectifyParams(int width, int height) {
    StereoRectifyParams p{};
    p.left.width = width; p.left.height = height;
    p.left.fx = 500.0; p.left.fy = 500.0;
    p.left.cx = width / 2.0; p.left.cy = height / 2.0;
    p.right = p.left;
    p.baseline_m = 0.07;

    p.R1[0] = p.R1[4] = p.R1[8] = 1.0;
    p.R2[0] = p.R2[4] = p.R2[8] = 1.0;
    p.P1[0] = p.P1[5] = 500.0; p.P1[2] = width / 2.0; p.P1[6] = height / 2.0;
    p.P2[0] = p.P2[5] = 500.0; p.P2[2] = width / 2.0; p.P2[6] = height / 2.0;
    p.P2[3] = -500.0 * 0.07;
    p.P1[10] = p.P2[10] = 1.0;   // 3x4 projections: the homogeneous row
    p.Q[0] = 1.0; p.Q[3] = -width / 2.0;
    p.Q[5] = 1.0; p.Q[7] = -height / 2.0;
    p.Q[11] = 500.0; p.Q[14] = 1.0 / 0.07;
    return p;
}

StereoParams makeStereoParams(const StereoRectifyParams& rp, int num_disp = 128) {
    StereoParams p;
    p.width = rp.left.width;
    p.height = rp.left.height;
    p.baseline_m = rp.baseline_m;
    p.num_disparities = num_disp;
    p.left_intrinsics.width = rp.left.width;
    p.left_intrinsics.height = rp.left.height;
    p.left_intrinsics.fx = rp.P1[0];
    p.left_intrinsics.fy = rp.P1[5];
    p.left_intrinsics.cx = rp.P1[2];
    p.left_intrinsics.cy = rp.P1[6];
    return p;
}

void createSyntheticPair(int frame_idx, int width, int height, cv::Mat& left_img, cv::Mat& right_img) {
    left_img = cv::Mat(height, width, CV_8UC3, cv::Scalar(30, 30, 30));
    right_img = cv::Mat(height, width, CV_8UC3, cv::Scalar(30, 30, 30));

    for (int y = 0; y < height; y += 20) {
        for (int x = 0; x < width; x += 20) {
            int v = ((x / 20) + (y / 20)) % 2 == 0 ? 220 : 60;
            cv::rectangle(left_img, cv::Rect(x, y, 20, 20), cv::Scalar(v, v, v), -1);
            cv::rectangle(right_img, cv::Rect(x, y, 20, 20), cv::Scalar(v, v, v), -1);
        }
    }

    int cx = (width / 2) + static_cast<int>(60.0 * std::sin(frame_idx * 0.05));
    int cy = height / 2;
    const int shift = 28;
    cv::circle(left_img, cv::Point(cx, cy), 70, cv::Scalar(0, 165, 255), -1);
    cv::circle(right_img, cv::Point(cx - shift, cy), 70, cv::Scalar(0, 165, 255), -1);
}

std::string tempPath(const char* stem) {
    return (std::filesystem::temp_directory_path() / stem).string();
}

void checkFrame(const Frame& frame, int width, int height) {
    CHECK(!frame.color.empty());
    CHECK(!frame.depth.empty());
    CHECK(frame.color.width == width);
    CHECK(frame.color.height == height);
    CHECK(frame.depth.width == width);
    CHECK(frame.depth.height == height);
    CHECK(frame.depth.format == PixelFormat::Z16);
    CHECK(frame.intrinsics.width == width);
    CHECK(frame.intrinsics.height == height);
    CHECK(frame.timestamp_ns > 0);
}

// The SGBM engine publishes its disparity on the depth grid, in output
// pixels, with the baseline: Z = fx * B / d for every valid pixel (depth
// truncates to whole millimetres), and the two agree on validity.
void checkDisparityMatchesDepth(const Frame& frame, int width, int height) {
    CHECK(!frame.disparity.empty());
    CHECK(frame.disparity.format == PixelFormat::DISPARITY_F32);
    CHECK(frame.disparity.width == width && frame.disparity.height == height);
    CHECK(frame.disparity_baseline_m > 0.0);
    if (frame.disparity.empty() || frame.depth.empty()) return;
    const double fb_mm = frame.intrinsics.fx * frame.disparity_baseline_m * 1000.0;
    int valid = 0, mismatched = 0;
    for (int y = 0; y < height; ++y) {
        const auto* d = reinterpret_cast<const float*>(frame.disparity.data + y * frame.disparity.stride);
        const auto* z = reinterpret_cast<const uint16_t*>(frame.depth.data + y * frame.depth.stride);
        for (int x = 0; x < width; ++x) {
            if ((d[x] > 0.0f) != (z[x] > 0)) { ++mismatched; continue; }
            if (z[x] == 0) continue;
            ++valid;
            if (std::fabs(fb_mm / d[x] - z[x]) > 1.0) ++mismatched;
        }
    }
    CHECK(valid > 0);
    CHECK(mismatched == 0);
}

ImageBuffer view(const cv::Mat& m) {
    return ImageBuffer{m.data, m.cols, m.rows, static_cast<int>(m.step), PixelFormat::BGR8};
}

// The SGBM engine on its own, fed host images directly.
void testSgbmCalcDirect(int width, int height) {
    const auto rectify = makeRectifyParams(width, height);
    cv::Mat left, right;
    createSyntheticPair(0, width, height, left, right);

    auto engine = createCalcDepth("sgbm");
    CHECK(engine != nullptr);
    if (!engine) return;
    Frame out;
    CHECK(!engine->calc(view(left), view(right), out));          // Not open yet.
    CHECK(!engine->calcFrame(view(left), view(right), out).ok());

    CHECK(engine->openEngine(makeStereoParams(rectify, 96)).ok());
    CHECK(engine->calcFrame(view(left), view(right), out).ok());
    CHECK(out.depth.width == width && out.depth.height == height);
    CHECK(out.depth.format == PixelFormat::Z16);
    // An empty eye is refused with a reason.
    CHECK(!engine->calcFrame(ImageBuffer{}, view(right), out).ok());
    engine->close();
    CHECK(!engine->isOpen());
}

// rectifyStage() then depthStage() is process(), and depthStage() refuses an
// empty handle.
void testStagesMatchProcess(int width, int height) {
    const auto rectify = makeRectifyParams(width, height);
    const auto stereo = makeStereoParams(rectify, 96);
    cv::Mat left, right;
    createSyntheticPair(0, width, height, left, right);

    StereoPipeline whole, split;
    CHECK(whole.open(rectify, stereo));
    CHECK(split.open(rectify, stereo));
    Frame a, b;
    CHECK(whole.process(view(left), view(right), a));
    RectifiedFrame mid;
    CHECK(split.rectifyStage(view(left), view(right), mid));
    CHECK(split.depthStage(mid, b));
    cv::Mat da, db;
    CHECK(StereoPipeline::copyDepthToHost(a, da));
    CHECK(StereoPipeline::copyDepthToHost(b, db));
    CHECK(!da.empty() && da.size() == db.size());
    if (!da.empty() && da.size() == db.size()) CHECK(cv::norm(da, db, cv::NORM_INF) == 0.0);

    Frame c;
    CHECK(!split.depthStage(RectifiedFrame{}, c));
}

} // namespace

NXTEST_CASE(stereo_pipeline) {
    constexpr int width = 320;
    constexpr int height = 240;
    const auto rectify = makeRectifyParams(width, height);
    const auto stereo = makeStereoParams(rectify, 96);

    testSgbmCalcDirect(width, height);
    testStagesMatchProcess(width, height);

    // 1) Synthetic source -> StereoPipeline -> Frame smoke test.
    {
        auto src = createStereoRawSource("synthetic");
        CHECK(src != nullptr);
        StereoOpenParams open;
        open.model = DeviceModel::CNS100;
        open.width = width;
        open.height = height;
        CHECK(src->open(open));

        StereoPipeline pipeline;
        CHECK(pipeline.open(rectify, stereo));
        pipeline.setSource(src);

        Frame frame;
        CHECK(pipeline.grab(frame));
        checkFrame(frame, width, height);
        checkDisparityMatchesDepth(frame, width, height);
        CHECK(frame.seq == 0);

        Frame frame2;
        CHECK(pipeline.grab(frame2));
        checkFrame(frame2, width, height);
        CHECK(!frame2.disparity.empty());
        CHECK(frame2.seq == 1);
    }

    // 2) Image-pair source -> StereoPipeline -> Frame smoke test.
    {
        cv::Mat left;
        cv::Mat right;
        createSyntheticPair(0, width, height, left, right);
        const std::string left_path = tempPath("cndcam_stereo_left.png");
        const std::string right_path = tempPath("cndcam_stereo_right.png");
        CHECK(cv::imwrite(left_path, left));
        CHECK(cv::imwrite(right_path, right));

        auto src = createStereoRawSource("image_pair");
        CHECK(src != nullptr);
        StereoOpenParams open;
        open.model = DeviceModel::CNS100;
        open.width = width;
        open.height = height;
        open.left_serial = left_path;
        open.right_serial = right_path;
        CHECK(src->open(open));

        StereoPipeline pipeline;
        CHECK(pipeline.open(rectify, stereo));
        pipeline.setSource(src);

        Frame frame;
        CHECK(pipeline.grab(frame));
        checkFrame(frame, width, height);
        checkDisparityMatchesDepth(frame, width, height);

        // PNG replay for a direct baseline60 model input must
        // preserve model pixels, including after the source buffer is reused.
        StereoPipeline direct_pipeline;
        direct_pipeline.setSkipRectification(true);
        CHECK(direct_pipeline.open(rectify, stereo));
        ImageBuffer left_buffer{left.data, width, height,
                                static_cast<int>(left.step), PixelFormat::BGR8};
        ImageBuffer right_buffer{right.data, width, height,
                                 static_cast<int>(right.step), PixelFormat::BGR8};
        RectifiedFrame direct;
        CHECK(direct_pipeline.rectifyStage(left_buffer, right_buffer, direct));
        CHECK(!direct.cuda);
        CHECK(cv::norm(direct.input_left, left, cv::NORM_INF) == 0.0);
        CHECK(cv::norm(direct.input_right, right, cv::NORM_INF) == 0.0);
        left.setTo(cv::Scalar::all(0));
        CHECK(cv::norm(direct.input_left, left, cv::NORM_INF) > 0.0);

        std::remove(left_path.c_str());
        std::remove(right_path.c_str());
    }

    // 4) Runtime rectification correction: the right eye moves, the left does
    //    not, a frame handed out before the change keeps its pixels, and the
    //    identity restores the rectification as opened.
    {
        cv::Mat left, right;
        createSyntheticPair(0, width, height, left, right);
        // makeRectifyParams() leaves P's [2][2] at 0, which the cases above do
        // not mind but which makes every map the same whatever R2 says.
        StereoRectifyParams rp = rectify;
        rp.P1[10] = rp.P2[10] = 1.0;
        StereoPipeline pipeline;
        CHECK(pipeline.open(rp, stereo));
        const ImageBuffer lb{left.data, width, height, static_cast<int>(left.step), PixelFormat::BGR8};
        const ImageBuffer rb{right.data, width, height, static_cast<int>(right.step), PixelFormat::BGR8};
        RectifiedFrame before;
        CHECK(pipeline.rectifyStage(lb, rb, before));
        CHECK(!before.cuda);
        const cv::Mat l0(height, width, CV_8UC3, const_cast<uint8_t*>(before.left.data),
                         static_cast<size_t>(before.left.stride));
        const cv::Mat r0(height, width, CV_8UC3, const_cast<uint8_t*>(before.right.data),
                         static_cast<size_t>(before.right.stride));
        const cv::Mat left0 = l0.clone(), right0 = r0.clone();

        RectifyCorrection c;
        c.pitch_rad = 3.0 / 500.0;   // 3 px
        CHECK(pipeline.rectifyCorrection().isIdentity());
        CHECK(pipeline.setRectifyCorrection(c));
        CHECK(std::fabs(pipeline.rectifyCorrection().pitch_rad - c.pitch_rad) < 1e-15);
        RectifiedFrame after;
        CHECK(pipeline.rectifyStage(lb, rb, after));
        const cv::Mat l1(height, width, CV_8UC3, const_cast<uint8_t*>(after.left.data),
                         static_cast<size_t>(after.left.stride));
        const cv::Mat r1(height, width, CV_8UC3, const_cast<uint8_t*>(after.right.data),
                         static_cast<size_t>(after.right.stride));
        CHECK(cv::norm(l1, left0, cv::NORM_INF) == 0.0);
        CHECK(cv::norm(r1, right0, cv::NORM_INF) > 0.0);
        // The right image moved down by 3 rows in the middle of the frame.
        const cv::Rect mid(width / 4, height / 4, width / 2, height / 2);
        CHECK(cv::norm(r1(mid + cv::Point(0, 3)), right0(mid), cv::NORM_L1) <
              0.1 * cv::norm(r1(mid), right0(mid), cv::NORM_L1));
        // The handle from before the change still holds its own pixels.
        CHECK(cv::norm(r0, right0, cv::NORM_INF) == 0.0);

        CHECK(pipeline.setRectifyCorrection(RectifyCorrection{}));
        RectifiedFrame restored;
        CHECK(pipeline.rectifyStage(lb, rb, restored));
        const cv::Mat r2(height, width, CV_8UC3, const_cast<uint8_t*>(restored.right.data),
                         static_cast<size_t>(restored.right.stride));
        CHECK(cv::norm(r2, right0, cv::NORM_INF) == 0.0);

        pipeline.close();
        CHECK(pipeline.rectifyCorrection().isIdentity());
        CHECK(!pipeline.setRectifyCorrection(c));   // nothing open
    }

    // 5) The pipeline as a tool finds it (live_rectification.hpp): published
    //    while open, copies only when asked and tagged with the correction
    //    they were made with, a correction set through it reaching the
    //    pipeline, and gone once closed.
    {
        cv::Mat left, right;
        createSyntheticPair(0, width, height, left, right);
        StereoRectifyParams rp = rectify;
        rp.P1[10] = rp.P2[10] = 1.0;
        const ImageBuffer lb{left.data, width, height, static_cast<int>(left.step), PixelFormat::BGR8};
        const ImageBuffer rb{right.data, width, height, static_cast<int>(right.step), PixelFormat::BGR8};
        auto pipeline = std::make_unique<StereoPipeline>();
        CHECK(!currentLiveRectification());
        CHECK(pipeline->open(rp, stereo));
        const std::shared_ptr<LiveRectification> link = currentLiveRectification();
        CHECK(link != nullptr);
        if (link) {
            CHECK(link->baseParams().P1[0] == rp.P1[0]);
            RectifiedFrame f;
            LiveRectification::Pair pair;
            CHECK(pipeline->rectifyStage(lb, rb, f));
            CHECK(!link->takeFrame(pair));   // not asked for
            link->requestFrames(1000.0);
            CHECK(pipeline->rectifyStage(lb, rb, f));
            CHECK(link->takeFrame(pair));
            CHECK(pair.width == width && pair.height == height && pair.made_with.isIdentity());
            CHECK(!link->takeFrame(pair));   // nothing newer

            RectifyCorrection c;
            c.pitch_rad = 2.0 / 500.0;
            CHECK(link->setCorrection(c));
            CHECK(pipeline->rectifyCorrection().pitch_rad == c.pitch_rad);
            CHECK(link->correction().pitch_rad == c.pitch_rad);
            std::this_thread::sleep_for(std::chrono::milliseconds(2));
            CHECK(pipeline->rectifyStage(lb, rb, f));
            CHECK(link->takeFrame(pair));
            CHECK(pair.made_with.pitch_rad == c.pitch_rad);
            // The copy is the rectified right eye the stage handed out.
            const cv::Mat r(height, width, CV_8UC3, const_cast<uint8_t*>(f.right.data),
                            static_cast<size_t>(f.right.stride));
            const cv::Mat copied(height, width, CV_8UC3, pair.right.data(), static_cast<size_t>(pair.stride));
            CHECK(cv::norm(r, copied, cv::NORM_INF) == 0.0);

            pipeline->close();
            CHECK(!link->attached());
            CHECK(!link->setCorrection(c));
            CHECK(!currentLiveRectification());
            // Destroyed while a tool still holds the link: the link outlives it, detached.
            CHECK(pipeline->open(rp, stereo));
            const std::shared_ptr<LiveRectification> again = currentLiveRectification();
            CHECK(again != nullptr && again != link);
            pipeline.reset();
            CHECK(again && !again->attached() && !again->setCorrection(c));
        }
    }

    // 5) SGBM decides its device from the build: CUDA where sgbmCudaAvailable(),
    //    the CPU otherwise. Host input comes back on the host either way, through
    //    calc() and through StereoPipeline, so host callers do not change.
    {
        const DepthComputeDevice expected =
            sgbmCudaAvailable() ? DepthComputeDevice::Cuda : DepthComputeDevice::Cpu;
        auto engine = createCalcDepth("sgbm");
        CHECK(engine->open(stereo));
        CHECK(engine->supportsCudaInput() == sgbmCudaAvailable());
        CHECK(!engine->deviceOutputForHostInput());

        auto src = createStereoRawSource("synthetic");
        StereoOpenParams open;
        open.model = DeviceModel::CNS100;
        open.width = width;
        open.height = height;
        CHECK(src->open(open));
        StereoPipeline pipeline;
        CHECK(pipeline.open(rectify, stereo));
        pipeline.setSource(src);
        Frame frame;
        CHECK(pipeline.grab(frame));
        CHECK(frame.depth_compute == expected);
        CHECK(!frame.depth.empty() && !frame.color.empty() && !frame.disparity.empty());
        CHECK(frame.depth.width == frame.intrinsics.width);
        const cv::Mat d(frame.depth.height, frame.depth.width, CV_16UC1,
                        const_cast<uint8_t*>(frame.depth.data), static_cast<size_t>(frame.depth.stride));
        CHECK(cv::countNonZero(d) > 0);

        // calc() on a rectified host pair: host output on either device.
        StereoFrame pair;
        CHECK(src->grabFrame(pair).ok());
        Frame direct;
        CHECK(engine->calcFrame(pair.left, pair.right, direct).ok());
        CHECK(direct.depth_compute == expected);
        CHECK(!direct.depth.empty() && direct.cuda_depth.empty());
    }

    // 6) CNS101 EEPROM CalibrationThermal -> StereoPipeline live thermal compensation.
    {
        class TempMockSource final : public IStereoRawSource, public IStereoBoardTemperature {
        public:
            explicit TempMockSource(std::shared_ptr<IStereoRawSource> inner)
                : inner_(std::move(inner)) {}
            bool open(const StereoOpenParams& params = {}) override { return inner_->open(params); }
            void close() override { inner_->close(); }
            bool isOpen() const override { return inner_->isOpen(); }
            bool grab(StereoFrame& out) override { return inner_->grab(out); }
            Status grabFrame(StereoFrame& out) override { return inner_->grabFrame(out); }
            StereoIntrinsics intrinsics() const override { return inner_->intrinsics(); }
            void* queryCapability(std::string_view id) override {
                if (id == IStereoBoardTemperature::kId)
                    return static_cast<IStereoBoardTemperature*>(this);
                return inner_->queryCapability(id);
            }
            Result<double> boardTemperature() override {
                return temp_c.load(std::memory_order_relaxed);
            }
            std::atomic<double> temp_c{28.0};
        private:
            std::shared_ptr<IStereoRawSource> inner_;
        };

        auto base_src = createStereoRawSource("synthetic");
        auto src = std::make_shared<TempMockSource>(base_src);
        StereoOpenParams open;
        open.model = DeviceModel::CNS101;
        open.width = width;
        open.height = height;
        CHECK(src->open(open));

        StereoRectifyParams rp = rectify;
        rp.identity.serial_num = "CSCNS20F2P2001";
        rp.identity.stereo_model = "cns101";
        rp.baseline_m = 0.019933;
        rp.P1[0] = rp.left.fx;
        rp.thermal.present = true;
        rp.thermal.model_profile = "cns101";
        rp.thermal.t_cal_c = 28.0;
        rp.thermal.t_knee_c = 28.0;
        rp.thermal.t_upper_c = 40.5;
        rp.thermal.alpha_f_per_c = 2.19e-4;
        rp.thermal.dd_slope1_px_per_c = -0.0428;
        rp.thermal.dd_static_px = 0.0;
        rp.thermal.reference_fx_px = 780.0;

        StereoParams sp = makeStereoParams(rp, 96);
        StereoPipeline pipeline;
        CHECK(pipeline.open(rp, sp));
        pipeline.setSource(src);

        // Make updates immediate (no EMA lag) for deterministic unit testing.
        ThermalDepthConfig cfg = pipeline.thermalCompensationConfig();
        CHECK(cfg.enabled);
        cfg.ema_alpha = 1.0;
        pipeline.setThermalCompensationConfig(cfg);

        Frame cold_frame;
        CHECK(pipeline.grab(cold_frame));
        const ThermalDepthStatus st_cold = pipeline.thermalCompensationStatus();
        CHECK(st_cold.active);
        CHECK_NEAR(st_cold.focal_scale, 1.0, 1e-9);
        CHECK_NEAR(st_cold.disparity_shift_px, 0.0, 1e-9);
        CHECK_NEAR(cold_frame.intrinsics.fx, rp.left.fx, 1e-6);

        // Warm to 40.5 degC (plateau P2) and force immediate sample.
        src->temp_c.store(40.5, std::memory_order_relaxed);
        pipeline.setThermalCompensationConfig(cfg);
        Frame hot_frame;
        CHECK(pipeline.grab(hot_frame));
        const ThermalDepthStatus st_hot = pipeline.thermalCompensationStatus();
        const double expected_fscale = 1.0 + 2.19e-4 * (40.5 - 28.0);
        const double expected_dd = (-0.0428 * (40.5 - 28.0)) * (rp.left.fx / 780.0);
        CHECK(st_hot.active);
        CHECK_NEAR(st_hot.focal_scale, expected_fscale, 1e-9);
        CHECK_NEAR(st_hot.disparity_shift_px, expected_dd, 1e-9);
        CHECK_NEAR(hot_frame.intrinsics.fx, rp.left.fx * expected_fscale, 1e-4);
        CHECK_NEAR(hot_frame.intrinsics.fy, rp.left.fy * expected_fscale, 1e-4);
        // SGBM Frame::disparity holds d_true (raw - dd), so Z = fx_eff * B / Frame::disparity.
        checkDisparityMatchesDepth(hot_frame, width, height);
    }

    return nxtest::report("stereo_pipeline");
}
