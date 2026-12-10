// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "esp876_controls_win.hpp"
#if defined(_WIN32)
#include "esp876_uvc_win.hpp"
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <dshow.h>
#include <mfidl.h>

#include <array>
#include <cstdio>
#include <mutex>

namespace cndcam::win {
namespace {
// KSPROPERTY_VIDEOPROCAMP_POWERLINE_FREQUENCY, forwarded by the KS proxy.
constexpr long kPowerLine = 13;
template<class T> void release(T*& p) {
    if (p) p->Release();
    p = nullptr;
}
}

struct UvcControls::Impl {
    std::shared_ptr<esp876::win::UvcDevice> device;
    IAMCameraControl* camera = nullptr;
    IAMVideoProcAmp* proc = nullptr;
    std::array<UvcRange, 3> ranges;
    std::array<bool, 3> range_valid{};
    mutable std::mutex mutex;
};

UvcControls::UvcControls() : impl_(std::make_unique<Impl>()) {}
UvcControls::~UvcControls() { close(); }

bool UvcControls::open(const std::string& node_path) {
    close();
    std::lock_guard<std::mutex> lock(impl_->mutex);
    int error = 0;
    impl_->device = esp876::win::acquireDevice(node_path, error);
    if (!impl_->device) return false;
    auto* source = esp876::win::mediaSource(*impl_->device);
    source->QueryInterface(IID_PPV_ARGS(&impl_->camera));
    source->QueryInterface(IID_PPV_ARGS(&impl_->proc));
    if (impl_->camera || impl_->proc) return true;
    impl_->device.reset();
    return false;
}

void UvcControls::close() {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    release(impl_->camera);
    release(impl_->proc);
    impl_->device.reset();
    impl_->range_valid.fill(false);
}

bool UvcControls::range(Control c, UvcRange& out) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    const auto index = static_cast<std::size_t>(c);
    if (index >= impl_->ranges.size()) return false;
    // Bounds and supported modes belong to the device session. Querying them
    // on every AE/AWB read adds USB requests to the GUI's frame loop. Current
    // values and auto flags still go through get(); close() clears this cache.
    if (impl_->range_valid[index]) {
        out = impl_->ranges[index];
        return true;
    }
    long caps = 0;
    UvcRange r;
    HRESULT hr = E_NOINTERFACE;
    if (c == Control::kExposure && impl_->camera) {
        hr = impl_->camera->GetRange(CameraControl_Exposure, &r.min, &r.max, &r.step, &r.def, &caps);
    } else if (c != Control::kExposure && impl_->proc) {
        const long property = c == Control::kWhiteBalance ? VideoProcAmp_WhiteBalance : kPowerLine;
        hr = impl_->proc->GetRange(property, &r.min, &r.max, &r.step, &r.def, &caps);
    }
    if (FAILED(hr) || r.max < r.min) return false;
    if (r.step <= 0) r.step = 1;
    r.can_auto = (caps & CameraControl_Flags_Auto) != 0;
    impl_->ranges[index] = r;
    impl_->range_valid[index] = true;
    out = r;
    return true;
}

bool UvcControls::get(Control c, long& value, bool& automatic) const {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    long v = 0, flags = 0;
    HRESULT hr = E_NOINTERFACE;
    if (c == Control::kExposure && impl_->camera) {
        hr = impl_->camera->Get(CameraControl_Exposure, &v, &flags);
    } else if (c != Control::kExposure && impl_->proc) {
        const long property = c == Control::kWhiteBalance ? VideoProcAmp_WhiteBalance : kPowerLine;
        hr = impl_->proc->Get(property, &v, &flags);
    }
    if (FAILED(hr)) return false;
    value = v;
    automatic = (flags & CameraControl_Flags_Auto) != 0;
    return true;
}

bool UvcControls::set(Control c, long value, bool automatic) {
    std::lock_guard<std::mutex> lock(impl_->mutex);
    HRESULT hr = E_NOINTERFACE;
    if (c == Control::kExposure && impl_->camera) {
        const long flags = automatic ? CameraControl_Flags_Auto : CameraControl_Flags_Manual;
        hr = impl_->camera->Set(CameraControl_Exposure, value, flags);
    } else if (c != Control::kExposure && impl_->proc) {
        const long property = c == Control::kWhiteBalance ? VideoProcAmp_WhiteBalance : kPowerLine;
        const bool use_auto = automatic && c != Control::kPowerLine;
        const long flags = use_auto ? VideoProcAmp_Flags_Auto : VideoProcAmp_Flags_Manual;
        hr = impl_->proc->Set(property, value, flags);
    }
    if (FAILED(hr)) {
        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "UvcControls", "set failed: 0x%08lx\n", static_cast<unsigned long>(hr));
        return false;
    }
    return true;
}

}  // namespace cndcam::win
#endif
