#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
# Shared by tutorial_depth/build.sh and tutorial_stereo/build.sh.
# The caller supplies tutorial_dir.
set -euo pipefail

sdk_root="${CNDCAM_ROOT:-"${tutorial_dir}/../.."}"
# Keep the SDK staging step consistent with CMake's command-line override.
cmake_args=("$@")
for ((i = 0; i < ${#cmake_args[@]}; ++i)); do
    arg="${cmake_args[i]}"
    if [[ "$arg" == -D && $((i + 1)) -lt ${#cmake_args[@]} ]]; then
        i=$((i + 1))
        arg="-D${cmake_args[i]}"
    fi
    case "$arg" in
        -DCNDCAM_ROOT=*|-DCNDCAM_ROOT:PATH=*|-DCNDCAM_ROOT:STRING=*)
            sdk_root="${arg#*=}" ;;
    esac
done
sdk_root="$(cd -- "$sdk_root" && pwd)"

# A fresh checkout has no install/. Falling back to /usr/local can select an
# older SDK with incompatible headers and vtables. Build and stage this SDK,
# preserving its cached backend/CUDA options. No system-wide install is needed.
cmake -S "${sdk_root}/src/standalone" -B "${sdk_root}/build"
cmake --build "${sdk_root}/build" -j4
cmake --install "${sdk_root}/build" --prefix "${sdk_root}/install"

# Discard cached package locations from previous system SDK configurations.
cmake -S "${tutorial_dir}" -B "${tutorial_dir}/build" \
    -U 'cndcam_*_DIR' \
    -DCMAKE_BUILD_TYPE=Release "$@" \
    -DCNDCAM_ROOT="${sdk_root}"
cmake --build "${tutorial_dir}/build" -j4
