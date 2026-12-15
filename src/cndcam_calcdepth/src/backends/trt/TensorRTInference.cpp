// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Vendored TensorRT engine runner, kept here so that the NSDNet TensorRT backend
// is self-contained. Divergence from upstream:
//   - its own include path -> "TensorRTInference.h"
//   - "core/util/Log.h" is satisfied by the local nsdnet_shim (fprintf-based)
//   - added inferHostBuffers() (see the header)
#include "TensorRTInference.h"

#include <cstring>
#include <fstream>
#include <iterator>
#include <utility>
#include <unordered_map>

#include <unistd.h>

#include <NvInfer.h>
#include <NvInferPlugin.h>
#include <cuda_runtime_api.h>

#include "core/util/Log.h"

namespace {

// Ultralytics (`yolo export format=engine`) prepends a small metadata header
// before the actual TensorRT engine plan:
//   [4 bytes, little-endian int32] length of a UTF-8 JSON metadata string
//   [that many bytes]              the JSON string (description/author/date/
//                                   version/task/stride/imgsz/names/...)
//   [remaining bytes]              the real serialized TensorRT engine
// A plain trtexec-built .engine has none of this and starts directly with
// the engine plan, so deserializing it as-is fails for Ultralytics-exported
// files. Detect the header the same way Ultralytics' own loader does
// (autobackend.py): read the length prefix, and only trust it if that many
// bytes actually look like a JSON object; otherwise treat the file as a raw
// engine with no header. Returns the byte offset where the real engine plan
// starts (0 if no header was found).
size_t skipUltralyticsMetadataHeader(const std::vector<char> &bytes) {
    constexpr size_t kHeaderLenBytes = 4;
    if (bytes.size() <= kHeaderLenBytes)
        return 0;

    int32_t meta_len = 0;
    std::memcpy(&meta_len, bytes.data(), sizeof(meta_len));
    if (meta_len <= 0 || static_cast<size_t>(meta_len) > bytes.size() - kHeaderLenBytes)
        return 0;

    const char *meta_begin = bytes.data() + kHeaderLenBytes;
    const size_t meta_end = kHeaderLenBytes + static_cast<size_t>(meta_len);
    if (meta_begin[0] != '{' || bytes[meta_end - 1] != '}')
        return 0;
    for (size_t i = 0; i < static_cast<size_t>(meta_len); ++i) {
        const unsigned char c = static_cast<unsigned char>(meta_begin[i]);
        // Reject anything that isn't printable/whitespace text -- real
        // engine-plan bytes will almost certainly trip this.
        if (c == 0 || (c < 0x20 && c != '\n' && c != '\r' && c != '\t'))
            return 0;
    }
    return meta_end;
}

class TensorRTLogger final : public nvinfer1::ILogger {
    void log(Severity severity, const char *message) noexcept override {
        if (severity <= Severity::kERROR)
            LOGE("TensorRT: %s", message);
        else if (severity == Severity::kWARNING)
            LOGW("TensorRT: %s", message);
    }
};

size_t elementCount(const nvinfer1::Dims &dims) {
    size_t count = 1;
    for (int i = 0; i < dims.nbDims; ++i) {
        if (dims.d[i] <= 0)
            return 0;
        count *= static_cast<size_t>(dims.d[i]);
    }
    return count;
}

const char *dataTypeName(nvinfer1::DataType type) {
    switch (type) {
    case nvinfer1::DataType::kFLOAT: return "FP32";
    case nvinfer1::DataType::kHALF: return "FP16";
    case nvinfer1::DataType::kINT8: return "INT8";
    case nvinfer1::DataType::kINT32: return "INT32";
    case nvinfer1::DataType::kBOOL: return "BOOL";
    case nvinfer1::DataType::kUINT8: return "UINT8";
    case nvinfer1::DataType::kFP8: return "FP8";
    case nvinfer1::DataType::kBF16: return "BF16";
    case nvinfer1::DataType::kINT64: return "INT64";
    case nvinfer1::DataType::kINT4: return "INT4";
    }
    return "UNKNOWN";
}

float halfToFloat(uint16_t value) {
    const uint32_t sign = static_cast<uint32_t>(value & 0x8000U) << 16U;
    uint32_t exponent = (value >> 10U) & 0x1FU;
    uint32_t mantissa = value & 0x03FFU;
    uint32_t result_bits = 0;

    if (exponent == 0) {
        if (mantissa == 0) {
            result_bits = sign;
        } else {
            int32_t normalized_exponent = -14;
            while ((mantissa & 0x0400U) == 0) {
                mantissa <<= 1U;
                --normalized_exponent;
            }
            mantissa &= 0x03FFU;
            result_bits = sign |
                (static_cast<uint32_t>(normalized_exponent + 127) << 23U) |
                (mantissa << 13U);
        }
    } else if (exponent == 0x1FU) {
        result_bits = sign | 0x7F800000U | (mantissa << 13U);
    } else {
        exponent += 112U;
        result_bits = sign | (exponent << 23U) | (mantissa << 13U);
    }

    float result = 0.0F;
    std::memcpy(&result, &result_bits, sizeof(result));
    return result;
}

} // namespace

class TensorRTInference::Impl {
    public:
    struct ExternalInput {
        cudaExternalMemory_t memory{nullptr};
        void *device_ptr{nullptr};
        size_t mapped_size{0};
    };

    TensorRTLogger logger;
    nvinfer1::IRuntime *runtime{nullptr};
    nvinfer1::ICudaEngine *engine{nullptr};
    nvinfer1::IExecutionContext *context{nullptr};
    cudaStream_t stream{nullptr};
    void *input_device{nullptr};
    void *output_device{nullptr};
    void *confidence_host{nullptr};
    void *confidence_device{nullptr};
    std::string input_name;
    std::string output_name;
    size_t input_elements{0};
    size_t output_elements{0};
    nvinfer1::DataType output_data_type{nvinfer1::DataType::kFLOAT};
    size_t output_element_size{sizeof(float)};
    std::vector<uint16_t> output_fp16;
    std::vector<int32_t> output_int32;
    std::vector<void *> input_devices;
    std::vector<std::string> input_names;
    std::vector<size_t> input_element_counts;
    std::vector<int64_t> input_shape;
    std::vector<int64_t> output_shape;
    std::vector<TensorRTInference::TensorInfo> tensor_info;
    int32_t runtime_version{0};
    std::string cuda_device_name;
    int64_t device_memory_size{0};
    std::unordered_map<int, ExternalInput> external_inputs;

    int copyOutput(std::vector<float> &output) {
        output.resize(output_elements);
        void *host_output = output.data();
        if (output_data_type == nvinfer1::DataType::kHALF) {
            output_fp16.resize(output_elements);
            host_output = output_fp16.data();
        } else if (output_data_type == nvinfer1::DataType::kINT32) {
            output_int32.resize(output_elements);
            host_output = output_int32.data();
        }

        const size_t output_bytes = output_elements * output_element_size;
        if (cudaMemcpyAsync(host_output, output_device, output_bytes,
                cudaMemcpyDeviceToHost, stream) != cudaSuccess ||
                cudaStreamSynchronize(stream) != cudaSuccess) {
            output.clear();
            return -1;
        }

        if (output_data_type == nvinfer1::DataType::kHALF) {
            for (size_t index = 0; index < output_elements; ++index)
                output[index] = halfToFloat(output_fp16[index]);
        } else if (output_data_type == nvinfer1::DataType::kINT32) {
            for (size_t index = 0; index < output_elements; ++index)
                output[index] = static_cast<float>(output_int32[index]);
        }
        return 0;
    }
};

TensorRTInference::TensorRTInference() : impl_(std::make_unique<Impl>()) {}
TensorRTInference::~TensorRTInference() { deinit(); }

int TensorRTInference::init(const std::string &engine_path) {
    deinit();
    std::ifstream file(engine_path, std::ios::binary);
    if (!file) {
        LOGE("Failed to open TensorRT engine: %s", engine_path.c_str());
        return -1;
    }
    std::vector<char> bytes((std::istreambuf_iterator<char>(file)), {});
    if (bytes.empty()) {
        LOGE("TensorRT engine is empty: %s", engine_path.c_str());
        return -1;
    }

    const size_t engine_offset = skipUltralyticsMetadataHeader(bytes);
    if (engine_offset > 0) {
        LOGI("TensorRT engine has an Ultralytics metadata header (%zu bytes), "
            "skipping it: %s", engine_offset, engine_path.c_str());
    }

    initLibNvInferPlugins(&impl_->logger, "");
    impl_->runtime = nvinfer1::createInferRuntime(impl_->logger);
    if (!impl_->runtime)
        return -1;
    impl_->engine = impl_->runtime->deserializeCudaEngine(
        bytes.data() + engine_offset, bytes.size() - engine_offset);
    if (!impl_->engine) {
        LOGE("Failed to deserialize TensorRT engine: %s", engine_path.c_str());
        deinit();
        return -1;
    }
    impl_->context = impl_->engine->createExecutionContext();
    if (!impl_->context) {
        deinit();
        return -1;
    }

    impl_->runtime_version = getInferLibVersion();
    int cuda_device = 0;
    cudaDeviceProp device_properties{};
    if (cudaGetDevice(&cuda_device) == cudaSuccess &&
            cudaGetDeviceProperties(&device_properties, cuda_device) == cudaSuccess)
        impl_->cuda_device_name = device_properties.name;
    impl_->device_memory_size = impl_->engine->getDeviceMemorySizeV2();

    std::vector<std::string> outputs;
    std::string confidence_name;
    for (int i = 0; i < impl_->engine->getNbIOTensors(); ++i) {
        const char *name = impl_->engine->getIOTensorName(i);
        const auto mode = impl_->engine->getTensorIOMode(name);
        const auto dims = impl_->engine->getTensorShape(name);
        TensorInfo tensor;
        tensor.name = name;
        tensor.mode = mode == nvinfer1::TensorIOMode::kINPUT ? "input" : "output";
        tensor.data_type = dataTypeName(impl_->engine->getTensorDataType(name));
        tensor.location = impl_->engine->getTensorLocation(name) ==
            nvinfer1::TensorLocation::kDEVICE ? "device" : "host";
        tensor.format = impl_->engine->getTensorFormatDesc(name);
        for (int dim = 0; dim < dims.nbDims; ++dim)
            tensor.shape.push_back(dims.d[dim]);
        impl_->tensor_info.push_back(std::move(tensor));
        if (mode == nvinfer1::TensorIOMode::kINPUT) {
            impl_->input_names.emplace_back(name);
            if (impl_->input_name.empty())
                impl_->input_name = name;
        } else if (mode == nvinfer1::TensorIOMode::kOUTPUT) {
            outputs.emplace_back(name);
        }
    }
    for (const auto &name : outputs) {
        if (outputs.size() == 1) {
            impl_->output_name = name;
        } else if (name == "valid_mask" || name == "confidence" || name == "conf") {
            if (confidence_name.empty()) confidence_name = name;
        } else if (impl_->output_name.empty()) {
            impl_->output_name = name;
        }
    }
    if (impl_->input_name.empty() || impl_->output_name.empty() ||
        outputs.size() != (confidence_name.empty() ? 1U : 2U)) {
        LOGE("TensorRT engine requires disparity and at most one confidence output");
        deinit();
        return -1;
    }
    for (const auto &input_name : impl_->input_names) {
        if (impl_->engine->getTensorDataType(input_name.c_str()) != nvinfer1::DataType::kFLOAT) {
            LOGE("TensorRT engine input tensor must use FP32 I/O: %s",
                input_name.c_str());
            deinit();
            return -1;
        }
    }
    impl_->output_data_type =
        impl_->engine->getTensorDataType(impl_->output_name.c_str());
    if (impl_->output_data_type == nvinfer1::DataType::kHALF) {
        impl_->output_element_size = sizeof(uint16_t);
    } else if (impl_->output_data_type == nvinfer1::DataType::kINT32) {
        impl_->output_element_size = sizeof(int32_t);
    } else if (impl_->output_data_type == nvinfer1::DataType::kFLOAT) {
        impl_->output_element_size = sizeof(float);
    } else {
        LOGE("Unsupported TensorRT engine output tensor type. name:%s, type:%s",
            impl_->output_name.c_str(), dataTypeName(impl_->output_data_type));
        deinit();
        return -1;
    }

    const auto output_dims = impl_->engine->getTensorShape(impl_->output_name.c_str());
    impl_->output_elements = elementCount(output_dims);
    for (const auto &input_name : impl_->input_names) {
        const auto input_dims = impl_->engine->getTensorShape(input_name.c_str());
        const size_t input_elements = elementCount(input_dims);
        if (!input_elements) {
            LOGE("Dynamic TensorRT tensor shapes are not supported by this engine runner");
            deinit();
            return -1;
        }
        impl_->input_element_counts.push_back(input_elements);
        if (impl_->input_shape.empty()) {
            impl_->input_elements = input_elements;
            for (int i = 0; i < input_dims.nbDims; ++i)
                impl_->input_shape.push_back(input_dims.d[i]);
        }
    }
    if (!impl_->input_elements || !impl_->output_elements) {
        LOGE("Dynamic TensorRT tensor shapes are not supported by this engine runner");
        deinit();
        return -1;
    }
    for (int i = 0; i < output_dims.nbDims; ++i)
        impl_->output_shape.push_back(output_dims.d[i]);

    if (!confidence_name.empty()) {
        const char *name = confidence_name.c_str();
        const auto dims = impl_->engine->getTensorShape(name);
        const bool matching_plane = dims.nbDims >= 2 && output_dims.nbDims >= 2 &&
            dims.d[dims.nbDims - 1] == output_dims.d[output_dims.nbDims - 1] &&
            dims.d[dims.nbDims - 2] == output_dims.d[output_dims.nbDims - 2] &&
            elementCount(dims) == impl_->output_elements &&
            impl_->output_elements == static_cast<size_t>(dims.d[dims.nbDims - 1]) *
                                      static_cast<size_t>(dims.d[dims.nbDims - 2]);
        if (!matching_plane ||
            impl_->engine->getTensorDataType(name) != nvinfer1::DataType::kFLOAT ||
            impl_->engine->getTensorFormat(name) != nvinfer1::TensorFormat::kLINEAR ||
            impl_->engine->getTensorLocation(name) != nvinfer1::TensorLocation::kDEVICE) {
            LOGE("TensorRT confidence output must be a linear FP32 device plane matching disparity");
            deinit();
            return -1;
        }
        // TensorRT writes the mask here. After stream completion the CPU can
        // find the box without an extra transfer, and CUDA can reuse the mask.
        if (cudaHostAlloc(&impl_->confidence_host, impl_->output_elements * sizeof(float),
                          cudaHostAllocMapped) != cudaSuccess ||
            cudaHostGetDevicePointer(&impl_->confidence_device, impl_->confidence_host, 0) != cudaSuccess ||
            !impl_->context->setTensorAddress(name, impl_->confidence_device)) {
            LOGE("Failed to allocate or bind TensorRT confidence output");
            deinit();
            return -1;
        }
        LOGI("TensorRT confidence output bound: %s", name);
    }
    if (cudaStreamCreateWithFlags(&impl_->stream, cudaStreamNonBlocking) != cudaSuccess ||
        cudaMalloc(&impl_->output_device,
            impl_->output_elements * impl_->output_element_size) != cudaSuccess) {
        LOGE("Failed to allocate or bind TensorRT CUDA buffers");
        deinit();
        return -1;
    }
    for (size_t i = 0; i < impl_->input_names.size(); ++i) {
        void *input_device = nullptr;
        if (cudaMalloc(&input_device, impl_->input_element_counts[i] * sizeof(float)) != cudaSuccess ||
            !impl_->context->setTensorAddress(impl_->input_names[i].c_str(), input_device)) {
            LOGE("Failed to allocate or bind TensorRT CUDA input buffer: %s",
                impl_->input_names[i].c_str());
            if (input_device)
                cudaFree(input_device);
            deinit();
            return -1;
        }
        impl_->input_devices.push_back(input_device);
    }
    impl_->input_device = impl_->input_devices.empty() ? nullptr : impl_->input_devices[0];
    if (!impl_->context->setTensorAddress(impl_->output_name.c_str(), impl_->output_device)) {
        LOGE("Failed to bind TensorRT CUDA output buffer");
        deinit();
        return -1;
    }

    LOGI("TensorRT engine initialized. inputs:%zu, first_input:%s(%zu), "
        "output:%s(%zu, %s)",
        impl_->input_names.size(), impl_->input_name.c_str(), impl_->input_elements,
        impl_->output_name.c_str(), impl_->output_elements,
        dataTypeName(impl_->output_data_type));
    return 0;
}

void TensorRTInference::deinit(void) {
    if (!impl_)
        return;
    for (auto &item : impl_->external_inputs) {
        if (item.second.device_ptr)
            cudaFree(item.second.device_ptr);
        if (item.second.memory)
            cudaDestroyExternalMemory(item.second.memory);
    }
    impl_->external_inputs.clear();
    if (impl_->confidence_host) {
        if (impl_->stream)
            cudaStreamSynchronize(impl_->stream);
        cudaFreeHost(impl_->confidence_host);
    }
    impl_->confidence_host = nullptr;
    impl_->confidence_device = nullptr;
    if (impl_->output_device)
        cudaFree(impl_->output_device);
    for (void *input_device : impl_->input_devices)
        if (input_device)
            cudaFree(input_device);
    if (impl_->stream)
        cudaStreamDestroy(impl_->stream);
    delete impl_->context;
    delete impl_->engine;
    delete impl_->runtime;
    impl_->output_device = nullptr;
    impl_->input_device = nullptr;
    impl_->input_devices.clear();
    impl_->stream = nullptr;
    impl_->context = nullptr;
    impl_->engine = nullptr;
    impl_->runtime = nullptr;
    impl_->input_name.clear();
    impl_->input_names.clear();
    impl_->output_name.clear();
    impl_->input_elements = 0;
    impl_->input_element_counts.clear();
    impl_->output_elements = 0;
    impl_->output_data_type = nvinfer1::DataType::kFLOAT;
    impl_->output_element_size = sizeof(float);
    impl_->output_fp16.clear();
    impl_->output_int32.clear();
    impl_->output_shape.clear();
    impl_->input_shape.clear();
    impl_->tensor_info.clear();
    impl_->runtime_version = 0;
    impl_->cuda_device_name.clear();
    impl_->device_memory_size = 0;
}

int TensorRTInference::infer(const void *input, size_t input_bytes,
        std::vector<float> &output) {
    if (impl_->input_names.size() != 1) {
        LOGE("TensorRT host inference expects one input, engine inputs:%zu",
            impl_->input_names.size());
        return -1;
    }
    if (!impl_->context || !input || input_bytes != impl_->input_elements * sizeof(float)) {
        LOGE("Invalid TensorRT input size: %zu (expected %zu)", input_bytes,
            impl_->input_elements * sizeof(float));
        return -1;
    }
    if (cudaMemcpyAsync(impl_->input_device, input, input_bytes,
            cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess ||
        !impl_->context->enqueueV3(impl_->stream) ||
        impl_->copyOutput(output) < 0) {
        LOGE("TensorRT inference failed");
        output.clear();
        return -1;
    }
    return 0;
}

// libcndcam addition. Upstream reaches multi-input engines only through
// inferDmaBufs(); libcndcam stages its tensors in host memory (they come from
// cv::Mat), so this is the host-memory equivalent. Buffers are consumed in
// engine input order -- for the split-input NSDNet models that is left, right.
int TensorRTInference::inferHostBuffers(
        const std::vector<std::pair<const void *, size_t>> &inputs,
        std::vector<float> &output) {
    if (!impl_->context || inputs.size() != impl_->input_names.size()) {
        LOGE("TensorRT host input count mismatch: %zu (expected %zu)",
            inputs.size(), impl_->input_names.size());
        return -1;
    }
    for (size_t i = 0; i < inputs.size(); ++i) {
        const size_t expected = impl_->input_element_counts[i] * sizeof(float);
        if (!inputs[i].first || inputs[i].second != expected) {
            LOGE("Invalid TensorRT host input %zu (%s): %zu bytes (expected %zu)",
                i, impl_->input_names[i].c_str(), inputs[i].second, expected);
            return -1;
        }
    }

    for (size_t i = 0; i < inputs.size(); ++i) {
        // Rebind explicitly: a previous inferDmaBuf(s) call may have pointed this
        // tensor at imported external memory.
        if (!impl_->context->setTensorAddress(
                impl_->input_names[i].c_str(), impl_->input_devices[i])) {
            LOGE("Failed to bind TensorRT host input buffer: %s",
                impl_->input_names[i].c_str());
            return -1;
        }
        if (cudaMemcpyAsync(impl_->input_devices[i], inputs[i].first, inputs[i].second,
                cudaMemcpyHostToDevice, impl_->stream) != cudaSuccess) {
            LOGE("Failed to upload TensorRT host input: %s",
                impl_->input_names[i].c_str());
            return -1;
        }
    }

    if (!impl_->context->enqueueV3(impl_->stream) || impl_->copyOutput(output) < 0) {
        LOGE("TensorRT multi-input host inference failed");
        output.clear();
        return -1;
    }
    return 0;
}

int TensorRTInference::inferDmaBuf(int dma_fd, size_t input_bytes,
        std::vector<float> &output) {
    if (impl_->input_names.size() != 1) {
        LOGE("TensorRT DMA-BUF inference expects one input, engine inputs:%zu",
            impl_->input_names.size());
        return -1;
    }
    return inferDmaBufs({{dma_fd, input_bytes}}, output);
}

int TensorRTInference::inferDmaBufs(const std::vector<std::pair<int, size_t>> &inputs,
        std::vector<float> &output) {
    if (!impl_->context || inputs.size() != impl_->input_names.size()) {
        LOGE("Invalid TensorRT DMA-BUF input count: %zu (expected %zu)",
            inputs.size(), impl_->input_names.size());
        return -1;
    }

    std::vector<Impl::ExternalInput *> external_inputs;
    external_inputs.reserve(inputs.size());
    for (size_t input_idx = 0; input_idx < inputs.size(); ++input_idx) {
        const int dma_fd = inputs[input_idx].first;
        const size_t input_bytes = inputs[input_idx].second;
        const size_t expected_size = impl_->input_element_counts[input_idx] * sizeof(float);
        if (dma_fd < 0 || input_bytes != expected_size) {
            LOGE("Invalid TensorRT DMA-BUF input[%zu]: fd(%d), size(%zu), expected(%zu)",
                input_idx, dma_fd, input_bytes, expected_size);
            return -1;
        }

        auto found = impl_->external_inputs.find(dma_fd);
        if (found == impl_->external_inputs.end()) {
            const long page_size_value = sysconf(_SC_PAGESIZE);
            const size_t page_size = page_size_value > 0 ?
                static_cast<size_t>(page_size_value) : 4096U;
            const size_t allocation_size =
                (input_bytes + page_size - 1U) & ~(page_size - 1U);

            const int import_fd = dup(dma_fd);
            if (import_fd < 0) {
                LOGE("Failed to duplicate DMA-BUF fd:%d for CUDA", dma_fd);
                return -1;
            }

            cudaExternalMemoryHandleDesc handle_desc{};
            handle_desc.type = cudaExternalMemoryHandleTypeOpaqueFd;
            handle_desc.handle.fd = import_fd;
            handle_desc.size = allocation_size;

            Impl::ExternalInput external;
            cudaError_t cuda_ret = cudaImportExternalMemory(&external.memory, &handle_desc);
            if (cuda_ret != cudaSuccess) {
                LOGE("cudaImportExternalMemory failed. fd:%d, size:%zu, error:%s",
                    dma_fd, allocation_size, cudaGetErrorString(cuda_ret));
                close(import_fd);
                return -1;
            }

            cudaExternalMemoryBufferDesc buffer_desc{};
            buffer_desc.offset = 0;
            buffer_desc.size = input_bytes;
            cuda_ret = cudaExternalMemoryGetMappedBuffer(
                &external.device_ptr, external.memory, &buffer_desc);
            if (cuda_ret != cudaSuccess) {
                LOGE("cudaExternalMemoryGetMappedBuffer failed. fd:%d, error:%s",
                    dma_fd, cudaGetErrorString(cuda_ret));
                cudaDestroyExternalMemory(external.memory);
                return -1;
            }
            external.mapped_size = input_bytes;
            found = impl_->external_inputs.emplace(dma_fd, external).first;
            LOG_MODEL("[TensorRTInference:%s] imported DMA-BUF. fd:%d, device:%p, size:%zu",
                __func__, dma_fd, external.device_ptr, input_bytes);
        } else if (found->second.mapped_size != input_bytes) {
            LOGE("TensorRT DMA-BUF fd:%d mapped size mismatch: %zu (expected %zu)",
                dma_fd, found->second.mapped_size, input_bytes);
            return -1;
        }

        external_inputs.push_back(&found->second);
    }

    for (size_t input_idx = 0; input_idx < inputs.size(); ++input_idx) {
        if (!impl_->context->setTensorAddress(
                impl_->input_names[input_idx].c_str(), external_inputs[input_idx]->device_ptr)) {
            LOGE("Failed to bind CUDA external-memory input[%zu]. fd:%d",
                input_idx, inputs[input_idx].first);
            return -1;
        }
    }

    if (!impl_->context->enqueueV3(impl_->stream) ||
        impl_->copyOutput(output) < 0) {
        LOGE("TensorRT DMA-BUF zero-copy inference failed");
        output.clear();
        return -1;
    }
    return 0;
}

void *TensorRTInference::inputDevicePtr(size_t index) const {
    if (!impl_ || index >= impl_->input_devices.size()) return nullptr;
    return impl_->input_devices[index];
}

void *TensorRTInference::outputDevicePtr(void) const {
    return impl_ ? impl_->output_device : nullptr;
}

const float *TensorRTInference::confidenceHostPtr() const {
    return static_cast<const float *>(impl_->confidence_host);
}

const float *TensorRTInference::confidenceDevicePtr() const {
    return static_cast<const float *>(impl_->confidence_device);
}

void *TensorRTInference::cudaStream(void) const {
    return impl_ ? static_cast<void *>(impl_->stream) : nullptr;
}

int TensorRTInference::inferDeviceResident(void) {
    if (!impl_ || !impl_->context) {
        LOGE("TensorRT context is not initialized");
        return -1;
    }
    // Rebind: a previous inferDmaBuf(s) may have pointed a tensor at imported
    // external memory, which would silently ignore what a kernel just wrote.
    for (size_t i = 0; i < impl_->input_names.size(); ++i) {
        if (!impl_->context->setTensorAddress(
                impl_->input_names[i].c_str(), impl_->input_devices[i])) {
            LOGE("Failed to bind TensorRT device input: %s",
                impl_->input_names[i].c_str());
            return -1;
        }
    }
    if (!impl_->context->setTensorAddress(impl_->output_name.c_str(),
            impl_->output_device)) {
        LOGE("Failed to bind TensorRT device output: %s",
            impl_->output_name.c_str());
        return -1;
    }
    if (!impl_->context->enqueueV3(impl_->stream)) {
        LOGE("TensorRT device-resident inference failed");
        return -1;
    }
    if (cudaStreamSynchronize(impl_->stream) != cudaSuccess) {
        LOGE("TensorRT device-resident stream synchronize failed");
        return -1;
    }
    return 0;
}

size_t TensorRTInference::inputElementCount(void) const { return impl_->input_elements; }
const std::vector<int64_t> &TensorRTInference::inputShape(void) const {
    return impl_->input_shape;
}
const std::vector<int64_t> &TensorRTInference::outputShape(void) const {
    return impl_->output_shape;
}
const std::vector<TensorRTInference::TensorInfo> &TensorRTInference::tensorInfo(void) const {
    return impl_->tensor_info;
}
int32_t TensorRTInference::runtimeVersion(void) const { return impl_->runtime_version; }
std::string TensorRTInference::cudaDeviceName(void) const { return impl_->cuda_device_name; }
int64_t TensorRTInference::deviceMemorySize(void) const { return impl_->device_memory_size; }
