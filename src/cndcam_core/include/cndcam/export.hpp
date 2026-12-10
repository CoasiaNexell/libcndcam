// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Cross-platform symbol visibility macros.
// - Windows: define CNDCAM_BUILD_SHARED while building a shared library and CNDCAM_USE_SHARED while consuming it.
// - Other platforms: use default visibility.
#if defined(_WIN32)
#  if defined(CNDCAM_BUILD_SHARED)
#    define CNDCAM_API __declspec(dllexport)
#  elif defined(CNDCAM_USE_SHARED)
#    define CNDCAM_API __declspec(dllimport)
#  else
#    define CNDCAM_API
#  endif
#else
#  define CNDCAM_API __attribute__((visibility("default")))
#endif
