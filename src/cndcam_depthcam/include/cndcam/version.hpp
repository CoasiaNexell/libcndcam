// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// The release this library was built from, as git describes its source at
// build time. Releases are tagged release_X.Y.Z. Asked of the library at run
// time, so an application learns the version of the library it actually
// loaded, not the one it was compiled against. Every string is static and
// never null.
#include "cndcam/export.hpp"

namespace cndcam {

// "0.9.0" built on the release_0.9.0 commit, "0.9.0+25.gc655689" 25 commits
// after it, with ".dirty" appended when the tree had uncommitted changes
// ("0.9.0+dirty" on the tag itself). "unreleased+g<hash>" when no release tag
// is behind the build, and "unknown" for a source without git history built
// without -DCNDCAM_VERSION_OVERRIDE.
CNDCAM_API const char* libraryVersion();
// The release alone, "0.9.0"; empty when no release tag is behind the build.
CNDCAM_API const char* libraryReleaseVersion();
// The short commit hash and its commit date (YYYY-MM-DD); empty without git.
CNDCAM_API const char* libraryCommit();
CNDCAM_API const char* libraryCommitDate();
// The build configuration the library was compiled in (Release, Debug, ...);
// empty when none was set.
CNDCAM_API const char* libraryBuildType();

}  // namespace cndcam
