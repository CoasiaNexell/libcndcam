// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Internal helper, not a public header.
//
// Packs a rectified left/right pair into the NCHW float tensor(s) an NSDNet
// TensorRT engine expects. Deliberately free of TensorRT/CUDA headers so it can
// be unit tested on hosts without the vendor stack (see
// src/tests/test_nsdnet_input_pack.cpp).
//
// The exported NSDNet engines come in three input layouts:
//   ChannelConcat6 : one [1,6,H,W] tensor, channels 0-2 = left, 3-5 = right
//   SideBySide3    : one [1,3,H,2W] tensor, left in the left half, right in the right
//   Split3         : two [1,3,H,W] tensors, left and right as separate engine inputs
// The first two are the engine exporter's `model_input_combined`; Split3 is the
// `model_input_combined = 0` path used by the nsdnetv1 sceneflow engines.
// Per-image preprocessing is identical across all three; only the destination
// placement differs.
//
// Fitting the rectified image into the slot follows the reference pipeline:
// it letterboxes by default -- scale
// uniformly to fit, anchor at the top-left, zero-pad the rest -- which is why a
// 1280x720 source lands as 960x540 content inside a 960x544 tensor. Stretch mode
// is kept for engines exported without letterboxing.
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <cstddef>
#include <vector>

namespace cndcam {
namespace nsdnet {

enum class InputLayout {
    ChannelConcat6,
    SideBySide3,
    Split3
};

// How a rectified image is fitted into its slot in the input tensor.
enum class ResizeMode {
    Letterbox,  // uniform scale to fit, top-left anchored, zero padding (reference)
    Stretch     // anisotropic resize that fills the whole slot
};

inline const char* toString(ResizeMode mode) {
    return mode == ResizeMode::Letterbox ? "letterbox" : "stretch";
}

inline const char* toString(InputLayout layout) {
    switch (layout) {
    case InputLayout::ChannelConcat6: return "concat6";
    case InputLayout::SideBySide3:    return "side-by-side";
    case InputLayout::Split3:         return "split-lr";
    }
    return "unknown";
}

// Number of engine input tensors a layout occupies.
inline int inputTensorCount(InputLayout layout) {
    return layout == InputLayout::Split3 ? 2 : 1;
}

struct PackParams {
    InputLayout layout = InputLayout::SideBySide3;
    ResizeMode resize_mode = ResizeMode::Letterbox;
    int  tensor_h = 0;      // H of one input tensor
    int  tensor_w = 0;      // W of one input tensor (2 * per_image_w for SideBySide3)
    int  per_image_w = 0;   // width of one image slot in the tensor
    // Channel order fed to the network. RGB is what the vendor's nsdnetv1
    // engines expect, verified bit-exact against their golden disparity; see
    // StereoParams::model_input_rgb. The backend always sets this explicitly
    // from StereoParams, so this default only affects direct users of the packer.
    bool input_rgb = true;
    bool mean_std_en = false;
    float mean[3] = {0.f, 0.f, 0.f};
    float std[3] = {1.f, 1.f, 1.f};
};

// Region of an image slot that actually carries pixels. Under Stretch this is
// the whole slot; under Letterbox the remainder is zero padding.
struct ContentRect {
    int width = 0;
    int height = 0;
};

// Mirrors the reference pipeline's letterbox scale: the factor the
// source is divided by to fit inside the slot.
inline double letterboxScale(int src_w, int src_h, int slot_w, int slot_h) {
    if (src_w <= 0 || src_h <= 0 || slot_w <= 0 || slot_h <= 0) return 1.0;
    const double target_ratio = static_cast<double>(slot_w) / slot_h;
    const double src_ratio = static_cast<double>(src_w) / src_h;
    return (target_ratio >= src_ratio) ? static_cast<double>(src_h) / slot_h
                                       : static_cast<double>(src_w) / slot_w;
}

inline ContentRect contentRect(const PackParams& p, int src_w, int src_h) {
    ContentRect rect{p.per_image_w, p.tensor_h};
    if (p.resize_mode != ResizeMode::Letterbox) return rect;
    const double scale = letterboxScale(src_w, src_h, p.per_image_w, p.tensor_h);
    if (scale <= 0.0) return rect;
    rect.width = std::min(p.per_image_w,
                          std::max(1, static_cast<int>(static_cast<double>(src_w) / scale)));
    rect.height = std::min(p.tensor_h,
                           std::max(1, static_cast<int>(static_cast<double>(src_h) / scale)));
    return rect;
}

// Elements in one input tensor for `layout`.
inline std::size_t tensorElementCount(const PackParams& p) {
    const int channels = (p.layout == InputLayout::ChannelConcat6) ? 6 : 3;
    return static_cast<std::size_t>(channels) *
           static_cast<std::size_t>(p.tensor_h) *
           static_cast<std::size_t>(p.tensor_w);
}

// Write one already-fitted BGR image into a destination tensor slot.
// `dst_channel_base` is the first model channel to write (3 for the right image
// of ChannelConcat6), `x_offset` the column offset inside each channel plane
// (per_image_w for the right image of SideBySide3). `content` is the sub-region
// of the slot that carries pixels; the rest gets the padding value.
//
// The reference pads the *pixel* buffer with zeros and normalizes afterwards, so
// the padded region must hold normalize(0), not literal 0.0 -- identical under
// MINMAX, but not once mean/std is enabled.
inline void packOneImage(const cv::Mat& bgr, const PackParams& p,
                         const ContentRect& content,
                         int dst_channel_base, int x_offset, float* dst) {
    const std::size_t plane =
        static_cast<std::size_t>(p.tensor_h) * static_cast<std::size_t>(p.tensor_w);
    const float inv255 = 1.0f / 255.0f;

    for (int c = 0; c < 3; ++c) {
        // Map model channel c onto a BGR source channel (B=0, G=1, R=2).
        const int src_ch = p.input_rgb ? (2 - c) : c;
        const float m = p.mean[c];
        const float s = (p.std[c] != 0.f) ? p.std[c] : 1.f;
        const float pad = p.mean_std_en ? ((0.0f - m) / s) : 0.0f;
        float* dst_plane = dst + static_cast<std::size_t>(dst_channel_base + c) * plane;

        for (int y = 0; y < p.tensor_h; ++y) {
            float* out_row = dst_plane + static_cast<std::size_t>(y) * p.tensor_w + x_offset;
            if (y >= content.height) {
                std::fill(out_row, out_row + p.per_image_w, pad);
                continue;
            }
            const cv::Vec3b* row = bgr.ptr<cv::Vec3b>(y);
            if (p.mean_std_en) {
                for (int x = 0; x < content.width; ++x)
                    out_row[x] = (static_cast<float>(row[x][src_ch]) * inv255 - m) / s;
            } else {
                for (int x = 0; x < content.width; ++x)
                    out_row[x] = static_cast<float>(row[x][src_ch]) * inv255;
            }
            std::fill(out_row + content.width, out_row + p.per_image_w, pad);
        }
    }
}

// Pack a rectified BGR8 pair into `buffers`, fitted to the model input size.
// `buffers` is sized to inputTensorCount(layout); each entry holds one engine
// input tensor. Returns false on an inconsistent PackParams or a non-BGR8 input.
inline bool packStereoInput(const cv::Mat& left_bgr, const cv::Mat& right_bgr,
                            const PackParams& p,
                            std::vector<std::vector<float>>& buffers) {
    if (left_bgr.empty() || right_bgr.empty()) return false;
    if (left_bgr.type() != CV_8UC3 || right_bgr.type() != CV_8UC3) return false;
    if (p.tensor_h <= 0 || p.tensor_w <= 0 || p.per_image_w <= 0) return false;
    if (p.layout == InputLayout::SideBySide3 && p.per_image_w * 2 != p.tensor_w) return false;
    if (p.layout != InputLayout::SideBySide3 && p.per_image_w != p.tensor_w) return false;

    const int tensors = inputTensorCount(p.layout);
    const std::size_t elements = tensorElementCount(p);
    buffers.resize(static_cast<std::size_t>(tensors));
    for (auto& buffer : buffers) buffer.assign(elements, 0.f);

    // Both images are rectified to the same size, so one content rect covers both.
    const ContentRect content = contentRect(p, left_bgr.cols, left_bgr.rows);
    if (content.width <= 0 || content.height <= 0) return false;
    const cv::Size fit_size(content.width, content.height);
    const cv::Mat* src[2] = {&left_bgr, &right_bgr};
    cv::Mat resized;

    for (int img = 0; img < 2; ++img) {
        const cv::Mat* image = src[img];
        if (image->size() != fit_size) {
            cv::resize(*image, resized, fit_size, 0, 0, cv::INTER_LINEAR);
            image = &resized;
        }

        int buffer_index = 0;
        int channel_base = 0;
        int x_offset = 0;
        switch (p.layout) {
        case InputLayout::ChannelConcat6:
            channel_base = img * 3;
            break;
        case InputLayout::SideBySide3:
            x_offset = img * p.per_image_w;
            break;
        case InputLayout::Split3:
            buffer_index = img;
            break;
        }
        packOneImage(*image, p, content, channel_base, x_offset,
                     buffers[static_cast<std::size_t>(buffer_index)].data());
    }
    return true;
}

} // namespace nsdnet
} // namespace cndcam
