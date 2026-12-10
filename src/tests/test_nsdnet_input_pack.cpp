// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Validates the NSDNet input tensor packing that NsdnetStereoBackend relies on:
// the three engine input layouts (channel-concat, side-by-side, split L/R),
// channel order, and normalization. Needs neither TensorRT nor an engine.
#include "check.hpp"
#include "backends/nsdnet_input_pack.hpp"
#include "backends/nsdnet_input_bin.hpp"
#include "frame_internal.hpp"

#include <opencv2/core.hpp>

#include <vector>
#include <filesystem>
#include <fstream>

using cndcam::nsdnet::InputLayout;
using cndcam::nsdnet::inputTensorCount;
using cndcam::nsdnet::ContentRect;
using cndcam::nsdnet::contentRect;
using cndcam::nsdnet::letterboxScale;
using cndcam::nsdnet::PackParams;
using cndcam::nsdnet::packStereoInput;
using cndcam::nsdnet::ResizeMode;
using cndcam::nsdnet::tensorElementCount;

namespace {

constexpr int kH = 4;
constexpr int kW = 6;

// Distinct constant colors so a channel or image mix-up is visible.
const cv::Vec3b kLeftBgr(10, 20, 30);   // B=10  G=20  R=30
const cv::Vec3b kRightBgr(40, 50, 60);  // B=40  G=50  R=60

cv::Mat solid(const cv::Vec3b& bgr, int w = kW, int h = kH) {
    return cv::Mat(h, w, CV_8UC3, cv::Scalar(bgr[0], bgr[1], bgr[2]));
}

float norm255(int v) { return static_cast<float>(v) / 255.0f; }

// Read one element of an NCHW tensor.
float at(const std::vector<float>& t, int c, int y, int x, int h, int w) {
    return t[static_cast<std::size_t>(c) * h * w + static_cast<std::size_t>(y) * w + x];
}

PackParams baseParams(InputLayout layout) {
    PackParams p;
    p.layout = layout;
    p.tensor_h = kH;
    p.tensor_w = (layout == InputLayout::SideBySide3) ? kW * 2 : kW;
    p.per_image_w = kW;
    p.input_rgb = true;
    p.mean_std_en = false;
    // The existing cases feed slot-sized images, so pin Stretch to keep the
    // expectations independent of the letterbox default.
    p.resize_mode = ResizeMode::Stretch;
    return p;
}

void testTensorCountAndSize() {
    CHECK(inputTensorCount(InputLayout::ChannelConcat6) == 1);
    CHECK(inputTensorCount(InputLayout::SideBySide3) == 1);
    CHECK(inputTensorCount(InputLayout::Split3) == 2);

    CHECK(tensorElementCount(baseParams(InputLayout::ChannelConcat6)) ==
          static_cast<std::size_t>(6 * kH * kW));
    CHECK(tensorElementCount(baseParams(InputLayout::SideBySide3)) ==
          static_cast<std::size_t>(3 * kH * kW * 2));
    CHECK(tensorElementCount(baseParams(InputLayout::Split3)) ==
          static_cast<std::size_t>(3 * kH * kW));
}

// Two separate [1,3,H,W] tensors: buffer 0 is left, buffer 1 is right.
// This is the nsdnetv1 sceneflow layout.
void testSplitLayout() {
    std::vector<std::vector<float>> buffers;
    const PackParams p = baseParams(InputLayout::Split3);
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), p, buffers));
    CHECK(buffers.size() == 2);
    CHECK(buffers[0].size() == static_cast<std::size_t>(3 * kH * kW));
    CHECK(buffers[1].size() == static_cast<std::size_t>(3 * kH * kW));

    // RGB order: model channel 0 = R, 1 = G, 2 = B.
    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, kW), norm255(30), 1e-6);
    CHECK_NEAR(at(buffers[0], 1, 2, 3, kH, kW), norm255(20), 1e-6);
    CHECK_NEAR(at(buffers[0], 2, kH - 1, kW - 1, kH, kW), norm255(10), 1e-6);

    CHECK_NEAR(at(buffers[1], 0, 0, 0, kH, kW), norm255(60), 1e-6);
    CHECK_NEAR(at(buffers[1], 1, 1, 1, kH, kW), norm255(50), 1e-6);
    CHECK_NEAR(at(buffers[1], 2, kH - 1, kW - 1, kH, kW), norm255(40), 1e-6);

    // The two tensors must stay independent: nothing from the right image may
    // land in the left tensor.
    for (float v : buffers[0]) {
        CHECK(v < norm255(35));
    }
}

// One [1,6,H,W] tensor: channels 0-2 are left, 3-5 are right.
void testChannelConcatLayout() {
    std::vector<std::vector<float>> buffers;
    const PackParams p = baseParams(InputLayout::ChannelConcat6);
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), p, buffers));
    CHECK(buffers.size() == 1);
    CHECK(buffers[0].size() == static_cast<std::size_t>(6 * kH * kW));

    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, kW), norm255(30), 1e-6);  // left R
    CHECK_NEAR(at(buffers[0], 2, 0, 0, kH, kW), norm255(10), 1e-6);  // left B
    CHECK_NEAR(at(buffers[0], 3, 0, 0, kH, kW), norm255(60), 1e-6);  // right R
    CHECK_NEAR(at(buffers[0], 5, 0, 0, kH, kW), norm255(40), 1e-6);  // right B
}

// One [1,3,H,2W] tensor: left occupies columns [0,W), right [W,2W).
void testSideBySideLayout() {
    std::vector<std::vector<float>> buffers;
    const PackParams p = baseParams(InputLayout::SideBySide3);
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), p, buffers));
    CHECK(buffers.size() == 1);

    const int tw = kW * 2;
    CHECK(buffers[0].size() == static_cast<std::size_t>(3 * kH * tw));
    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, tw), norm255(30), 1e-6);         // left R
    CHECK_NEAR(at(buffers[0], 0, 0, kW - 1, kH, tw), norm255(30), 1e-6);    // left R, last col
    CHECK_NEAR(at(buffers[0], 0, 0, kW, kH, tw), norm255(60), 1e-6);        // right R, first col
    CHECK_NEAR(at(buffers[0], 2, kH - 1, tw - 1, kH, tw), norm255(40), 1e-6); // right B, last
}

void testChannelOrderBgr() {
    std::vector<std::vector<float>> buffers;
    PackParams p = baseParams(InputLayout::Split3);
    p.input_rgb = false;
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), p, buffers));
    // BGR order: model channel 0 = B, 2 = R -- the mirror of the RGB case.
    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, kW), norm255(10), 1e-6);
    CHECK_NEAR(at(buffers[0], 2, 0, 0, kH, kW), norm255(30), 1e-6);
}

void testMeanStdNormalization() {
    std::vector<std::vector<float>> buffers;
    PackParams p = baseParams(InputLayout::Split3);
    p.mean_std_en = true;
    p.mean[0] = 0.485f; p.mean[1] = 0.456f; p.mean[2] = 0.406f;
    p.std[0] = 0.229f;  p.std[1] = 0.224f;  p.std[2] = 0.225f;
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), p, buffers));

    // (pixel/255 - mean) / std, applied per model channel.
    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, kW), (norm255(30) - 0.485f) / 0.229f, 1e-5);
    CHECK_NEAR(at(buffers[0], 1, 0, 0, kH, kW), (norm255(20) - 0.456f) / 0.224f, 1e-5);
    CHECK_NEAR(at(buffers[0], 2, 0, 0, kH, kW), (norm255(10) - 0.406f) / 0.225f, 1e-5);

    // A zero std must not produce inf/nan.
    PackParams zero = p;
    zero.std[0] = 0.0f;
    CHECK(packStereoInput(solid(kLeftBgr), solid(kRightBgr), zero, buffers));
    CHECK(std::isfinite(at(buffers[0], 0, 0, 0, kH, kW)));
}

// A source larger than the model input is resized down; a solid image stays solid.
void testResizesToModelInput() {
    std::vector<std::vector<float>> buffers;
    const PackParams p = baseParams(InputLayout::Split3);
    CHECK(packStereoInput(solid(kLeftBgr, kW * 4, kH * 4),
                          solid(kRightBgr, kW * 4, kH * 4), p, buffers));
    CHECK(buffers.size() == 2);
    CHECK(buffers[0].size() == static_cast<std::size_t>(3 * kH * kW));
    CHECK_NEAR(at(buffers[0], 0, 0, 0, kH, kW), norm255(30), 1e-6);
    CHECK_NEAR(at(buffers[1], 0, kH - 1, kW - 1, kH, kW), norm255(60), 1e-6);
}

void testRejectsBadInput() {
    std::vector<std::vector<float>> buffers;
    const PackParams p = baseParams(InputLayout::Split3);

    CHECK(!packStereoInput(cv::Mat(), solid(kRightBgr), p, buffers));
    CHECK(!packStereoInput(solid(kLeftBgr), cv::Mat(), p, buffers));

    // Only BGR8 is accepted; a single-channel source must be rejected rather
    // than read as Vec3b.
    cv::Mat gray(kH, kW, CV_8UC1, cv::Scalar(128));
    CHECK(!packStereoInput(gray, solid(kRightBgr), p, buffers));

    // Side-by-side must have tensor_w == 2 * per_image_w.
    PackParams bad_sbs = baseParams(InputLayout::SideBySide3);
    bad_sbs.tensor_w = kW * 2 - 1;
    CHECK(!packStereoInput(solid(kLeftBgr), solid(kRightBgr), bad_sbs, buffers));

    // The single-tensor-width layouts must have tensor_w == per_image_w.
    PackParams bad_split = baseParams(InputLayout::Split3);
    bad_split.tensor_w = kW * 2;
    CHECK(!packStereoInput(solid(kLeftBgr), solid(kRightBgr), bad_split, buffers));

    PackParams zero_dims = baseParams(InputLayout::Split3);
    zero_dims.tensor_h = 0;
    CHECK(!packStereoInput(solid(kLeftBgr), solid(kRightBgr), zero_dims, buffers));
}


// The real geometry: a 1280x720 rectified frame into the sceneflow engine's
// 960x544 slot. The reference pipeline letterboxes, giving 960x540 of content plus 4 padded
// rows -- which is where the "model is 960x540" figure comes from.
void testLetterboxGeometryMatchesReference() {
    PackParams p;
    p.layout = InputLayout::Split3;
    p.resize_mode = ResizeMode::Letterbox;
    p.tensor_h = 544;
    p.tensor_w = 960;
    p.per_image_w = 960;

    // 960/544 = 1.7647 < 1280/720 = 1.7778, so the width is the binding side.
    CHECK_NEAR(letterboxScale(1280, 720, 960, 544), 1280.0 / 960.0, 1e-9);
    const ContentRect content = contentRect(p, 1280, 720);
    CHECK(content.width == 960);
    CHECK(content.height == 540);

    // A taller-than-target source binds on height instead.
    PackParams tall = p;
    const ContentRect tall_content = contentRect(tall, 640, 480);
    CHECK(tall_content.height == 544);
    CHECK(tall_content.width < 960);

    // Stretch always fills the whole slot.
    PackParams stretched = p;
    stretched.resize_mode = ResizeMode::Stretch;
    const ContentRect full = contentRect(stretched, 1280, 720);
    CHECK(full.width == 960);
    CHECK(full.height == 544);
}

// Padded rows must be the normalized value of pixel 0, because the reference
// pads the pixel buffer and normalizes afterwards.
void testLetterboxPadding() {
    const int th = 10;
    const int tw = 8;
    PackParams p;
    p.layout = InputLayout::Split3;
    p.resize_mode = ResizeMode::Letterbox;
    p.tensor_h = th;
    p.tensor_w = tw;
    p.per_image_w = tw;
    p.input_rgb = false;

    // 8x10 slot, 8x4 source -> width binds (8/8 = 1.0 vs 4/10 = 0.4): aspect
    // 2.0 > 0.8, so the target ratio is smaller and the width is the binding side.
    const int sw = 8;
    const int sh = 4;
    const ContentRect content = contentRect(p, sw, sh);
    CHECK(content.width == 8);
    CHECK(content.height == 4);

    std::vector<std::vector<float>> buffers;
    CHECK(packStereoInput(solid(kLeftBgr, sw, sh), solid(kRightBgr, sw, sh), p, buffers));
    // Content rows carry the image (BGR order: channel 0 = B = 10).
    CHECK_NEAR(at(buffers[0], 0, 0, 0, th, tw), norm255(10), 1e-6);
    CHECK_NEAR(at(buffers[0], 0, content.height - 1, tw - 1, th, tw), norm255(10), 1e-6);
    // Padded rows are zero under MINMAX.
    CHECK_NEAR(at(buffers[0], 0, content.height, 0, th, tw), 0.0f, 1e-6);
    CHECK_NEAR(at(buffers[0], 2, th - 1, tw - 1, th, tw), 0.0f, 1e-6);

    // With mean/std the padding becomes (0 - mean)/std, not 0.
    PackParams ms = p;
    ms.mean_std_en = true;
    ms.mean[0] = 0.485f; ms.std[0] = 0.229f;
    ms.mean[1] = 0.456f; ms.std[1] = 0.224f;
    ms.mean[2] = 0.406f; ms.std[2] = 0.225f;
    CHECK(packStereoInput(solid(kLeftBgr, sw, sh), solid(kRightBgr, sw, sh), ms, buffers));
    CHECK_NEAR(at(buffers[0], 0, content.height, 0, th, tw), (0.0f - 0.485f) / 0.229f, 1e-5);
}

// Side-by-side letterboxing must pad inside each half, not across the seam.
void testLetterboxSideBySideKeepsHalvesSeparate() {
    const int th = 10;
    const int slot_w = 8;
    PackParams p;
    p.layout = InputLayout::SideBySide3;
    p.resize_mode = ResizeMode::Letterbox;
    p.tensor_h = th;
    p.tensor_w = slot_w * 2;
    p.per_image_w = slot_w;
    p.input_rgb = false;

    std::vector<std::vector<float>> buffers;
    CHECK(packStereoInput(solid(kLeftBgr, 8, 4), solid(kRightBgr, 8, 4), p, buffers));
    CHECK(buffers.size() == 1);

    const int tw = slot_w * 2;
    // Row 0: left half is left image, right half is right image.
    CHECK_NEAR(at(buffers[0], 0, 0, 0, th, tw), norm255(10), 1e-6);
    CHECK_NEAR(at(buffers[0], 0, 0, slot_w, th, tw), norm255(40), 1e-6);
    // Padded row: both halves padded.
    CHECK_NEAR(at(buffers[0], 0, 5, 0, th, tw), 0.0f, 1e-6);
    CHECK_NEAR(at(buffers[0], 0, 5, slot_w, th, tw), 0.0f, 1e-6);
}

void testInputBinLoading() {
    const auto path = std::filesystem::temp_directory_path() / "nsdnet_input_pack_test.bin";
    const float data[] = {0.25f, 0.5f, 0.75f, 1.0f};
    {
        std::ofstream out(path, std::ios::binary);
        out.write(reinterpret_cast<const char*>(data), sizeof(data));
    }
    std::vector<std::vector<float>> inputs{{0.0f, 0.0f}, {0.0f, 0.0f}};
    std::string error;
    CHECK(cndcam::nsdnet::loadInputBin(path.string(), inputs, error));
    CHECK(inputs[0][0] == data[0] && inputs[0][1] == data[1]);
    CHECK(inputs[1][0] == data[2] && inputs[1][1] == data[3]);
    inputs.push_back({0.0f});
    CHECK(!cndcam::nsdnet::loadInputBin(path.string(), inputs, error));
    std::filesystem::remove(path);
}

void testRawDisparityFrameOwnership() {
    cv::Mat raw(2, 3, CV_32FC1, cv::Scalar(4.5f));
    cndcam::Frame frame;
    cndcam::detail::wrapFrame(frame, {}, cndcam::PixelFormat::Unknown,
                              {}, cndcam::PixelFormat::Z16,
                              {}, cndcam::PixelFormat::GRAY8, raw.clone());
    CHECK(frame.disparity.format == cndcam::PixelFormat::DISPARITY_F32);
    CHECK(frame.disparity.width == 3 && frame.disparity.height == 2);
    cndcam::Frame copied = frame;
    frame = {};
    const auto* values = reinterpret_cast<const float*>(copied.disparity.data);
    CHECK_NEAR(values[0], 4.5f, 1e-6);
}

} // namespace

NXTEST_CASE(nsdnet_input_pack) {
    testTensorCountAndSize();
    testSplitLayout();
    testChannelConcatLayout();
    testSideBySideLayout();
    testChannelOrderBgr();
    testMeanStdNormalization();
    testResizesToModelInput();
    testLetterboxGeometryMatchesReference();
    testLetterboxPadding();
    testLetterboxSideBySideKeepsHalvesSeparate();
    testRejectsBadInput();
    testInputBinLoading();
    testRawDisparityFrameOwnership();
    return nxtest::report("nsdnet_input_pack");
}
