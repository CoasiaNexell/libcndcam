// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Vendored TensorRT engine runner, kept inside libcndcam so the NSDNet backend
// needs no other source tree.
// Divergence from upstream, kept minimal and marked in place:
//   - dropped an upstream-only platform include
//   - added inferHostBuffers(): upstream reaches multi-input engines only
//     through DMA-BUF, which libcndcam has no path to.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <utility>
#include <string>
#include <vector>

class TensorRTInference {
    public:
    struct TensorInfo {
        std::string name;
        std::string mode;
        std::string data_type;
        std::string location;
        std::string format;
        std::vector<int64_t> shape;
    };

    TensorRTInference();
    ~TensorRTInference();

    TensorRTInference(const TensorRTInference &) = delete;
    TensorRTInference &operator=(const TensorRTInference &) = delete;

    int init(const std::string &engine_path);
    void deinit(void);
    int infer(const void *input, size_t input_bytes, std::vector<float> &output);
    int inferDmaBuf(int dma_fd, size_t input_bytes, std::vector<float> &output);
    int inferDmaBufs(const std::vector<std::pair<int, size_t>> &inputs,
        std::vector<float> &output);
    // libcndcam addition: host-memory equivalent of inferDmaBufs, for engines
    // that take left and right as separate input tensors. Buffers are bound in
    // engine input order.
    int inferHostBuffers(const std::vector<std::pair<const void *, size_t>> &inputs,
        std::vector<float> &output);

    // libcndcam addition: the persistent device buffers TensorRT is already bound
    // to, so a CUDA producer can write an input in place and a CUDA consumer can
    // read the output in place. Together with inferDeviceResident() this removes
    // the host staging buffer, the packing pass over it and both copies.
    // Valid only between init() and deinit(); index is the engine input order.
    void *inputDevicePtr(size_t index) const;
    void *outputDevicePtr(void) const;
    const float *confidenceHostPtr() const;
    const float *confidenceDevicePtr() const;
    // The stream every enqueue and copy above runs on. Kernels writing the input
    // or reading the output must use it, or be ordered against it.
    void *cudaStream(void) const;
    // Run the engine on inputs already resident in inputDevicePtr(), leaving the
    // result in outputDevicePtr(). Synchronizes the stream before returning, so
    // the output is ready for a kernel or a copy issued afterwards.
    int inferDeviceResident(void);

    size_t inputElementCount(void) const;
    const std::vector<int64_t> &inputShape(void) const;
    const std::vector<int64_t> &outputShape(void) const;
    const std::vector<TensorInfo> &tensorInfo(void) const;
    int32_t runtimeVersion(void) const;
    std::string cudaDeviceName(void) const;
    int64_t deviceMemorySize(void) const;

    private:
    class Impl;
    std::unique_ptr<Impl> impl_;
};
