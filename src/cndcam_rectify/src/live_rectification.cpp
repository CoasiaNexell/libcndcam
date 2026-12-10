// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/live_rectification.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <mutex>

namespace cndcam {
namespace {

using Clock = std::chrono::steady_clock;

int bytesPerPixel(PixelFormat f) {
    switch (f) {
        case PixelFormat::GRAY8: return 1;
        case PixelFormat::YUYV: return 2;
        case PixelFormat::BGR8:
        case PixelFormat::RGB8: return 3;
        default: return 0;
    }
}

void copyRows(const ImageBuffer& b, int row_bytes, std::vector<std::uint8_t>& out) {
    out.resize(static_cast<std::size_t>(row_bytes) * b.height);
    for (int y = 0; y < b.height; ++y)
        std::memcpy(out.data() + static_cast<std::size_t>(y) * row_bytes,
                    b.data + static_cast<std::size_t>(y) * b.stride, row_bytes);
}

std::mutex& registryMutex() {
    static std::mutex m;
    return m;
}
std::vector<std::weak_ptr<LiveRectification>>& registry() {
    static std::vector<std::weak_ptr<LiveRectification>> r;
    return r;
}

}  // namespace

ImageBuffer LiveRectification::Pair::leftView() const {
    ImageBuffer b;
    b.data = left.data();
    b.width = width;
    b.height = height;
    b.stride = stride;
    b.format = format;
    return b;
}

ImageBuffer LiveRectification::Pair::rightView() const {
    ImageBuffer b = leftView();
    b.data = right.data();
    return b;
}

struct LiveRectification::Impl {
    StereoRectifyParams base;
    // Held while a hook runs, so detach() cannot return under one.
    mutable std::mutex hook_mutex;
    Hooks hooks;
    std::atomic<bool> attached{true};

    // Copies: how often, and when the last went over.
    std::atomic<long long> interval_ns{0};   // 0: none wanted
    mutable std::atomic<long long> last_ns{0};

    std::mutex pair_mutex;
    Pair pair;               // the newest offered
    std::uint64_t offered = 0;
    std::uint64_t taken = 0;

    static long long now() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
    }
};

LiveRectification::LiveRectification(const StereoRectifyParams& base, Hooks hooks)
    : impl_(std::make_unique<Impl>()) {
    impl_->base = base;
    impl_->hooks = std::move(hooks);
}

LiveRectification::~LiveRectification() { detach(); }

void LiveRectification::detach() {
    std::lock_guard<std::mutex> lock(impl_->hook_mutex);
    impl_->attached = false;
    impl_->hooks = Hooks{};
    impl_->interval_ns = 0;
}

bool LiveRectification::wantsFrame() const {
    const long long interval = impl_->interval_ns.load();
    if (interval <= 0 || !impl_->attached) return false;
    return Impl::now() - impl_->last_ns.load() >= interval;
}

void LiveRectification::offer(const ImageBuffer& left, const ImageBuffer& right,
                              const RectifyCorrection& made_with) {
    const int bpp = bytesPerPixel(left.format);
    if (!impl_->attached || bpp == 0 || left.empty() || right.empty() || left.format != right.format ||
        left.width != right.width || left.height != right.height)
        return;
    // The newest replaces one not yet taken; the consumer wants the latest.
    impl_->last_ns = Impl::now();
    const int row_bytes = left.width * bpp;
    std::lock_guard<std::mutex> lock(impl_->pair_mutex);
    Pair& p = impl_->pair;
    copyRows(left, row_bytes, p.left);
    copyRows(right, row_bytes, p.right);
    p.width = left.width;
    p.height = left.height;
    p.stride = row_bytes;
    p.format = left.format;
    p.made_with = made_with;
    p.sequence = ++impl_->offered;
}

bool LiveRectification::attached() const { return impl_->attached; }

const StereoRectifyParams& LiveRectification::baseParams() const { return impl_->base; }

RectifyCorrection LiveRectification::correction() const {
    std::lock_guard<std::mutex> lock(impl_->hook_mutex);
    return impl_->hooks.correction ? impl_->hooks.correction() : RectifyCorrection{};
}

bool LiveRectification::setCorrection(const RectifyCorrection& correction) {
    std::lock_guard<std::mutex> lock(impl_->hook_mutex);
    return impl_->attached && impl_->hooks.set_correction && impl_->hooks.set_correction(correction);
}

bool LiveRectification::canWriteToSource() const {
    std::lock_guard<std::mutex> lock(impl_->hook_mutex);
    return impl_->attached && static_cast<bool>(impl_->hooks.write_to_source);
}

bool LiveRectification::writeToSource(const CalibrationCorrection& absolute, const std::string& backup_dir,
                                      std::string& note) {
    std::lock_guard<std::mutex> lock(impl_->hook_mutex);
    if (!impl_->attached) {
        note = "the stream has closed";
        return false;
    }
    return impl_->hooks.write_to_source && impl_->hooks.write_to_source(absolute, backup_dir, note);
}

void LiveRectification::requestFrames(double per_second) {
    impl_->interval_ns = per_second > 0.0 ? static_cast<long long>(1e9 / per_second) : 0;
}

bool LiveRectification::takeFrame(Pair& out) {
    std::lock_guard<std::mutex> lock(impl_->pair_mutex);
    if (impl_->offered == impl_->taken || impl_->pair.left.empty()) return false;
    // Swapped, not copied: `out`'s buffers become the ones the next offer()
    // fills, so a consumer taking every pair allocates nothing after the first.
    std::swap(out, impl_->pair);
    impl_->taken = impl_->offered;
    return true;
}

void publishLiveRectification(const std::shared_ptr<LiveRectification>& link) {
    std::lock_guard<std::mutex> lock(registryMutex());
    auto& r = registry();
    r.erase(std::remove_if(r.begin(), r.end(), [](const std::weak_ptr<LiveRectification>& w) { return w.expired(); }),
            r.end());
    r.push_back(link);
}

std::shared_ptr<LiveRectification> currentLiveRectification() {
    std::lock_guard<std::mutex> lock(registryMutex());
    auto& r = registry();
    for (auto it = r.rbegin(); it != r.rend(); ++it)
        if (auto link = it->lock())
            if (link->attached()) return link;
    return nullptr;
}

}  // namespace cndcam
