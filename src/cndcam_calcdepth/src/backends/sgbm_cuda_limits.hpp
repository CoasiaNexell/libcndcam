// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Limits of cv::cuda::StereoSGM that the SGBM backend's CUDA path works
// around. No CUDA here, so the unit tests check them on any build.
#include <climits>
#include <cmath>
#include <cstdint>

namespace cndcam {
namespace detail {

// The size cv::cuda::resize gives a width x height image at `downscale`
// (fx = fy = downscale; it rounds as cv::resize does). 1 or more, or outside
// (0, 1), keeps the full size, as the backend does.
inline void sgbmCudaMatchSize(int width, int height, double downscale, int& match_width,
                              int& match_height) {
    if (downscale >= 0.999 || downscale <= 0.0) {
        match_width = width;
        match_height = height;
        return;
    }
    match_width = static_cast<int>(std::lround(width * downscale));
    match_height = static_cast<int>(std::lround(height * downscale));
}

// Whether the 8-path mode (MODE_HH) can match a width x height pair over
// `num_disparities` (the 64, 128 or 256 the matcher was built with). Its path
// cost buffer, width x height x disparities x 8 entries, is sized with an int,
// and above INT_MAX every compute fails its own assertion (stereosgm.cu,
// `dest.rows == 1 && buffer_step * num_paths == dest.cols`): 1920x1440 and
// 2000x1500 at 128 disparities do, 1920x1080 does not. The 4-path mode needs
// half and is what the backend falls back to.
inline bool sgbmCudaEightPathsFit(int match_width, int match_height, int num_disparities) {
    const std::int64_t entries = static_cast<std::int64_t>(match_width) * match_height *
                                 num_disparities * 8;
    return entries <= INT_MAX;
}

} // namespace detail
} // namespace cndcam
