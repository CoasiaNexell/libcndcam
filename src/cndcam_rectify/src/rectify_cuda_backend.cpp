// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "rectify_cuda_backend.hpp"

#include <opencv2/core/cuda.hpp>
#include <opencv2/cudawarping.hpp>
#include <cuda_runtime_api.h>
#include <mutex>

namespace cndcam {
namespace detail {
namespace {

class OpenCvCudaRectifyBackend final : public CudaRectifyBackend {
public:
    OpenCvCudaRectifyBackend(const cv::Mat& map1x, const cv::Mat& map1y,
                             const cv::Mat& map2x, const cv::Mat& map2y)
        : left_stream_(cudaStreamNonBlocking), right_stream_(cudaStreamNonBlocking) {
        if (cv::cuda::getCudaEnabledDeviceCount() <= 0) return;
        map1x_.upload(map1x); map1y_.upload(map1y);
        map2x_.upload(map2x); map2y_.upload(map2y);
        slots_.push_back(std::make_shared<Slot>());
        slots_.push_back(std::make_shared<Slot>());
        ready_ = true;
    }

    bool ready() const override { return ready_; }

    bool rectify(const cv::Mat& left, const cv::Mat& right,
                 cv::Mat* host_left, cv::Mat* host_right) override {
        if (!ready_ || left.empty() || right.empty()) return false;
        std::lock_guard<std::mutex> lock(slots_mutex_);
        if (!acquireSlot()) return false;
        left_.upload(left, left_stream_);
        right_.upload(right, right_stream_);
        cv::cuda::remap(left_, slots_[slot_]->left, map1x_, map1y_, cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, cv::Scalar(), left_stream_);
        cv::cuda::remap(right_, slots_[slot_]->right, map2x_, map2y_, cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, cv::Scalar(), right_stream_);
        if (host_left && host_right) {
            slots_[slot_]->left.download(*host_left, left_stream_);
            slots_[slot_]->right.download(*host_right, right_stream_);
        }
        left_stream_.waitForCompletion();
        right_stream_.waitForCompletion();
        return true;
    }

    bool rectifyDevice(const CudaImageBuffer& left, const CudaImageBuffer& right) override {
        if (!ready_ || left.empty() || right.empty()) return false;
        const int type = left.format == PixelFormat::GRAY8 ? CV_8UC1 : CV_8UC3;
        std::lock_guard<std::mutex> lock(slots_mutex_);
        if (!acquireSlot()) return false;
        // Wrapping, not copying: these GpuMats borrow the caller's allocation
        // and must not outlive it, which is why they are locals.
        const cv::cuda::GpuMat left_in(left.height, left.width, type,
                                       const_cast<void*>(left.data),
                                       static_cast<size_t>(left.stride));
        const cv::cuda::GpuMat right_in(right.height, right.width, type,
                                        const_cast<void*>(right.data),
                                        static_cast<size_t>(right.stride));
        cv::cuda::remap(left_in, slots_[slot_]->left, map1x_, map1y_, cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, cv::Scalar(), left_stream_);
        cv::cuda::remap(right_in, slots_[slot_]->right, map2x_, map2y_, cv::INTER_LINEAR,
                        cv::BORDER_CONSTANT, cv::Scalar(), right_stream_);
        left_stream_.waitForCompletion();
        right_stream_.waitForCompletion();
        return true;
    }

    CudaImageBuffer leftOutput(PixelFormat format) const override {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        return slot_ < 0 ? CudaImageBuffer{} : asBuffer(slots_[slot_]->left, format);
    }

    CudaImageBuffer rightOutput(PixelFormat format) const override {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        return slot_ < 0 ? CudaImageBuffer{} : asBuffer(slots_[slot_]->right, format);
    }

    std::shared_ptr<void> outputLease() const override {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        return slot_ < 0 ? std::shared_ptr<void>{} : slots_[slot_];
    }

    std::vector<MemoryItem> memoryUsage() const override {
        std::lock_guard<std::mutex> lock(slots_mutex_);
        std::vector<MemoryItem> out;
        const auto bytes = [](const cv::cuda::GpuMat& m) {
            return m.empty() ? size_t{0} : m.step * static_cast<size_t>(m.rows);
        };
        const auto add = [&](const char* name,
                             std::initializer_list<const cv::cuda::GpuMat*> mats) {
            size_t total = 0;
            int count = 0;
            for (const cv::cuda::GpuMat* m : mats) {
                if (m->empty()) continue;
                total += bytes(*m);
                ++count;
            }
            if (count > 0) out.push_back({name, total, count, false});
        };
        add("rectify maps", {&map1x_, &map1y_, &map2x_, &map2y_});
        for (const auto& slot : slots_)
            add("rectify output slot", {&slot->left, &slot->right});
        add("rectify host-input upload", {&left_, &right_});
        return out;
    }

private:
    static CudaImageBuffer asBuffer(const cv::cuda::GpuMat& image,
                                    PixelFormat format) {
        if (image.empty()) return {};
        return {image.data, image.cols, image.rows,
                static_cast<int>(image.step), format, 0};
    }

    bool ready_ = false;
    cv::cuda::GpuMat map1x_, map1y_, map2x_, map2y_;
    cv::cuda::GpuMat left_, right_;
    struct Slot { cv::cuda::GpuMat left, right; };
    // Bound GPU memory and drop new pairs if every slot is held by consumers.
    static constexpr std::size_t kMaxSlots = 8;
    mutable std::mutex slots_mutex_;
    std::vector<std::shared_ptr<Slot>> slots_;
    int slot_ = -1;
    bool acquireSlot() {
        for (std::size_t i = 1; i <= slots_.size(); ++i) {
            const int candidate = (slot_ + static_cast<int>(i)) % slots_.size();
            if (slots_[candidate].use_count() == 1) { slot_ = candidate; return true; }
        }
        if (slots_.size() == kMaxSlots) return false;
        slots_.push_back(std::make_shared<Slot>());
        slot_ = static_cast<int>(slots_.size()) - 1;
        return true;
    }
    // Inputs are complete before entry and both streams finish before return.
    // Avoid legacy-default-stream work (e.g. UI uploads) stalling these remaps.
    cv::cuda::Stream left_stream_, right_stream_;
};

} // namespace

std::unique_ptr<CudaRectifyBackend> createCudaRectifyBackend(
    const cv::Mat& map1x, const cv::Mat& map1y,
    const cv::Mat& map2x, const cv::Mat& map2y) {
    auto backend = std::make_unique<OpenCvCudaRectifyBackend>(
        map1x, map1y, map2x, map2y);
    return backend->ready() ? std::move(backend) : nullptr;
}

} // namespace detail
} // namespace cndcam
