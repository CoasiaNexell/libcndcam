// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
/*
 * Minimal logging shim for the vendored TensorRTInference.cpp inside libcndcam,
 * without pulling in the upstream logging stack.
 *
 * The upstream core/util/Log.h depends on a platform header and a separate
 * logging implementation. The vendored TensorRTInference.cpp only needs
 * the LOGE / LOGW / LOGI / LOG_MODEL macros, so this header provides lightweight
 * fprintf versions. This directory is on the include path so that the vendored
 * TensorRTInference.cpp's #include "core/util/Log.h" resolves here.
 */
#ifndef CNDCAM_NSDNET_LOG_SHIM_H
#define CNDCAM_NSDNET_LOG_SHIM_H

#include <cstdio>

#define CNDCAM_TRT_LOG(stream, prefix, fmt, ...) \
    do { std::fprintf((stream), "[nsdnet-trt] " prefix ": " fmt "\n", ##__VA_ARGS__); } while (0)

#define LOGE(fmt, ...) CNDCAM_TRT_LOG(stderr, "E", fmt, ##__VA_ARGS__)
#define LOGW(fmt, ...) CNDCAM_TRT_LOG(stderr, "W", fmt, ##__VA_ARGS__)
#define LOGI(fmt, ...) CNDCAM_TRT_LOG(stdout, "I", fmt, ##__VA_ARGS__)
#define LOGD(fmt, ...) do { } while (0)
#define LOGV(fmt, ...) do { } while (0)
#define LOG_MODEL(fmt, ...) do { } while (0)

#endif // CNDCAM_NSDNET_LOG_SHIM_H
