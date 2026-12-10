// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// isp_config_io.hpp - IspConfig to and from a YAML file, under the depth
// camera's namespace. The functions are the Nexell SW ISP's; see
// nexell/swisp/isp_config_io.hpp for the file format. Only in a build with the
// Nexell SW ISP, like isp_config.hpp.
#include "cndcam/isp_config.hpp"
#include "nexell/swisp/isp_config_io.hpp"

namespace cndcam {
using nexell::swisp::readIspConfig;
using nexell::swisp::writeIspConfig;
} // namespace cndcam
