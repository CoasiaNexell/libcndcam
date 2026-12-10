// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// isp_config.hpp - the SW ISP's settings, under the depth camera's namespace.
//
// The definitions are the Nexell SW ISP's (nexell/swisp/isp_config.hpp); the
// depth camera API (IStereoIspControl, StereoOpenParams::isp) takes the same
// types, so a cndcam:: name and its nexell::swisp:: name are one type.
//
// Only in a build with the Nexell SW ISP (cndcam/build_config.hpp,
// CNDCAM_WITH_SWISP); the headers are the installed libnexell-swisp's
// (0.10: find_package(nexell_swisp 0.10)).
#include "cndcam/build_config.hpp"
#if !CNDCAM_WITH_SWISP
#error "cndcam/isp_config.hpp: this build of the SDK has no Nexell SW ISP (CNDCAM_WITH_SWISP is 0)"
#endif
#include "nexell/swisp/isp_config.hpp"

namespace cndcam {
using nexell::swisp::AeMetering;
using nexell::swisp::AeRoi;
using nexell::swisp::CcmMode;
using nexell::swisp::ToneCurve;
using nexell::swisp::LumaNrMethod;
using nexell::swisp::AeConfig;
using nexell::swisp::AwbConfig;
using nexell::swisp::CcmConfig;
using nexell::swisp::ToneConfig;
using nexell::swisp::ShadingConfig;
using nexell::swisp::NrConfig;
using nexell::swisp::LumaNrConfig;
using nexell::swisp::ChromaNrConfig;
using nexell::swisp::SharpenProfile;
using nexell::swisp::SharpenConfig;
using nexell::swisp::IspConfig;
using nexell::swisp::IspAdjustment;
using nexell::swisp::IspApplyResult;
} // namespace cndcam
