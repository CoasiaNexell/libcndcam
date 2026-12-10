// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <cndcam/istereo_raw_source.hpp>
#include <memory>
#include <string>

// Replay a fixed pair without resizing. Raw replay shares the tutorial ISP.
std::shared_ptr<cndcam::IStereoRawSource> makeFileReplaySource(
    bool before_isp, const std::string& isp_config);
