// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

namespace cndcam::nsdnet {

// Read raw FP32 tensors concatenated in engine input order. The caller sizes
// each buffer from TensorRT's input shapes before calling this function.
inline bool loadInputBin(const std::string& path,
                         std::vector<std::vector<float>>& inputs,
                         std::string& error) {
    std::size_t expected_bytes = 0;
    for (const auto& input : inputs) expected_bytes += input.size() * sizeof(float);
    std::error_code ec;
    const auto actual_bytes = std::filesystem::file_size(path, ec);
    if (ec || actual_bytes != expected_bytes) {
        error = "expected " + std::to_string(expected_bytes) + " FP32 bytes; found " +
                (ec ? ec.message() : std::to_string(actual_bytes));
        return false;
    }
    std::ifstream file(path, std::ios::binary);
    for (auto& input : inputs) {
        const auto bytes = static_cast<std::streamsize>(input.size() * sizeof(float));
        if (!file.read(reinterpret_cast<char*>(input.data()), bytes)) {
            error = "failed to read tensor bytes";
            return false;
        }
    }
    return true;
}

} // namespace cndcam::nsdnet
