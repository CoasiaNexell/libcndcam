// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Internal helper, not a public header. Binds cv::Mat pixel memory to FrameMeta::holder.
#include "cndcam/types.hpp"
#include <opencv2/core.hpp>
#include <memory>
#include <utility>

namespace cndcam {
namespace detail {
// Package-scoped so the same type names in cndcam_depthcam and cndcam_calcdepth
// mangle differently. Without it both .so files export
// _Sp_counted_ptr_inplace<detail::MatPair>::_M_dispose as one weak symbol,
// the loader binds every holder to whichever library loaded first, and a
// Frame from one package is destroyed with the other's layout.
inline namespace depthcam {

// One holder owns a color/depth cv::Mat pair and manages Frame lifetime.
struct MatPair {
    cv::Mat color;
    // Second eye, for a mode that delivers a stereo pair alongside depth. Empty
    // otherwise, which is every mode on a single-sensor device.
    cv::Mat color_right;
    cv::Mat depth;
};

// One holder owns a left/right stereo cv::Mat pair and manages StereoFrame lifetime.
struct MatStereoPair {
    cv::Mat left;
    cv::Mat right;
    // The CFA planes, when the caller asked for them. Held here so they live
    // exactly as long as left/right do -- the consumer gets one holder and one
    // lifetime, not two to keep straight.
    cv::Mat raw_left;
    cv::Mat raw_right;
};

// Wrap moved color/depth Mats in a Frame; an empty Mat produces an empty ImageBuffer.
inline void wrapFrame(Frame& f,
                      cv::Mat color, PixelFormat color_fmt,
                      cv::Mat depth, PixelFormat depth_fmt,
                      cv::Mat color_right = cv::Mat()) {
    auto p = std::make_shared<MatPair>();
    p->color = std::move(color);
    p->color_right = std::move(color_right);
    p->depth = std::move(depth);
    f.holder = p;

    if (!p->color.empty()) {
        f.color = { p->color.data, p->color.cols, p->color.rows,
                    static_cast<int>(p->color.step), color_fmt };
    } else {
        f.color = ImageBuffer{};
    }
    if (!p->color_right.empty()) {
        f.color_right = { p->color_right.data, p->color_right.cols, p->color_right.rows,
                          static_cast<int>(p->color_right.step), color_fmt };
    } else {
        f.color_right = ImageBuffer{};
    }
    if (!p->depth.empty()) {
        f.depth = { p->depth.data, p->depth.cols, p->depth.rows,
                    static_cast<int>(p->depth.step), depth_fmt };
    } else {
        f.depth = ImageBuffer{};
    }
}

// Wrap moved left/right Mats in a StereoFrame; an empty Mat produces an empty ImageBuffer.
inline void wrapStereoFrame(StereoFrame& f,
                            cv::Mat left, PixelFormat left_fmt,
                            cv::Mat right, PixelFormat right_fmt,
                            cv::Mat raw_left = {}, cv::Mat raw_right = {},
                            PixelFormat raw_left_fmt = PixelFormat::Unknown,
                            PixelFormat raw_right_fmt = PixelFormat::Unknown) {
    auto p = std::make_shared<MatStereoPair>();
    p->left = std::move(left);
    p->right = std::move(right);
    p->raw_left = std::move(raw_left);
    p->raw_right = std::move(raw_right);
    f.holder = p;

    const auto plane = [](const cv::Mat& m, PixelFormat fmt) {
        return m.empty() ? ImageBuffer{}
                         : ImageBuffer{ m.data, m.cols, m.rows,
                                        static_cast<int>(m.step), fmt };
    };
    // One format per eye. The two eyes are independent captures and can be a
    // frame apart on whether they are carrying a mosaic at all, so a shared
    // format labels one of them wrongly exactly when it matters.
    f.raw_left = plane(p->raw_left, raw_left_fmt);
    f.raw_right = plane(p->raw_right, raw_right_fmt);

    if (!p->left.empty()) {
        f.left = { p->left.data, p->left.cols, p->left.rows,
                   static_cast<int>(p->left.step), left_fmt };
    } else {
        f.left = ImageBuffer{};
    }
    if (!p->right.empty()) {
        f.right = { p->right.data, p->right.cols, p->right.rows,
                    static_cast<int>(p->right.step), right_fmt };
    } else {
        f.right = ImageBuffer{};
    }
}

} // inline namespace depthcam
} // namespace detail
} // namespace cndcam
