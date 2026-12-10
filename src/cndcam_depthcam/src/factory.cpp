// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/factory.hpp"
#include "backends/cnd_usb_adapter.hpp"

#ifdef CNDCAM_WITH_GMSL_STEREO
#include "backends/cns_gmsl_adapter.hpp"
#endif
#ifdef CNDCAM_WITH_STEREO_TEST_SOURCES
#include "sources/image_pair_stereo_source.hpp"
#include "sources/synthetic_stereo_source.hpp"
#endif

namespace cndcam {

namespace {

} // namespace

std::string_view toString(DeviceFamily family) {
    switch (family) {
    case DeviceFamily::CND: return "cnd";
    case DeviceFamily::CNS: return "cns";
    }
    return "unknown";
}

std::string_view toString(DeviceModel model) {
    switch (model) {
    case DeviceModel::CND100: return "cnd100";
    case DeviceModel::CND110: return "cnd110";
    case DeviceModel::CNS100: return "cns100";
    case DeviceModel::CNS101: return "cns101";
    }
    return "unknown";
}

std::shared_ptr<IDepthCamera> createDepthCamera(std::string_view backend) {
    if (backend == "cnd100") {
        return createDepthCamera(DeviceModel::CND100);
    }
    if (backend == "cnd110") {
        return createDepthCamera(DeviceModel::CND110);
    }
    // The eSP876 over USB (XU/V4L2), whichever CND model answers.
    if (backend == "cnd_usb") {
        return std::make_shared<CndUsbAdapter>();
    }
    return nullptr;
}

std::shared_ptr<IDepthCamera> createDepthCamera(DeviceModel model) {
    const auto& profile = getProductProfile(model);
    if (profile.kind != DeviceKind::DepthCamera) {
        return nullptr;
    }
    return createDepthCamera(toString(profile.backend));
}

std::shared_ptr<IDepthCamera> createDepthCamera(DeviceFamily family) {
    return createDepthCamera(defaultModelForFamily(family));
}

std::shared_ptr<IStereoRawSource> createStereoRawSource(std::string_view backend) {
#if defined(CNDCAM_HAS_CND_USB_STEREO)
    // The same eSP876 the "cnd_usb" depth camera drives, seen as raw imagery
    // instead of hardware depth. One backend, two views -- see
    // backends/cnd_usb_adapter.hpp.
    if (backend == "cnd_usb") {
        return std::make_shared<CndUsbStereoSource>();
    }
#endif
    if (backend == "cns100") {
        return createStereoRawSource(DeviceModel::CNS100);
    }
    if (backend == "cns101") {
        return createStereoRawSource(DeviceModel::CNS101);
    }
#ifdef CNDCAM_WITH_GMSL_STEREO
    if (backend == "cns_gmsl") {
        return std::make_shared<CnsGmslAdapter>();
    }
#endif
#ifdef CNDCAM_WITH_STEREO_TEST_SOURCES
    if (backend == "image_pair") {
        return std::make_shared<ImagePairStereoSource>();
    }
    if (backend == "synthetic") {
        return std::make_shared<SyntheticStereoSource>();
    }
#endif
    (void)backend;
    return nullptr;
}

std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceModel model) {
    const auto& profile = getProductProfile(model);
    if (profile.kind != DeviceKind::StereoSource) {
        return nullptr;
    }
    return createStereoRawSource(toString(profile.backend));
}

std::shared_ptr<IStereoRawSource> createStereoRawSource(DeviceFamily family) {
    return createStereoRawSource(defaultModelForFamily(family));
}

StereoOpenParams defaultStereoOpenParams(DeviceFamily family) {
#ifdef CNDCAM_WITH_GMSL_STEREO
    if (family == DeviceFamily::CNS) return CnsGmslAdapter::shippedOpenParams();
#else
    (void)family;
#endif
    return StereoOpenParams{};
}

} // namespace cndcam
