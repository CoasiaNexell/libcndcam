// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/version.hpp"

// Written by cmake/cndcam_version.cmake on every build; see there.
#include "cndcam_version_info.h"

#ifndef CNDCAM_BUILD_CONFIG
#define CNDCAM_BUILD_CONFIG ""
#endif

namespace cndcam {

const char* libraryVersion() { return CNDCAM_VERSION_STRING; }
const char* libraryReleaseVersion() { return CNDCAM_VERSION_RELEASE; }
const char* libraryCommit() { return CNDCAM_VERSION_COMMIT; }
const char* libraryCommitDate() { return CNDCAM_VERSION_COMMIT_DATE; }
const char* libraryBuildType() { return CNDCAM_BUILD_CONFIG; }

}  // namespace cndcam
