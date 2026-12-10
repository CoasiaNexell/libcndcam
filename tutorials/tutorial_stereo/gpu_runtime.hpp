// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Keep CUDA headers out of the tutorial's host-only orchestration tests.
// This checks a build-time capability, not whether a CUDA device is present.
bool cudaRuntimeLinked();
// Wait for all device streams before timing completion or reusing GPU buffers.
// Returns false when CUDA runtime support was not linked or the wait fails.
bool synchronizeCudaDevice();
