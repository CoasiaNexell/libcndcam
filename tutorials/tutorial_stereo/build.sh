#!/usr/bin/env bash
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
set -euo pipefail

tutorial_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${tutorial_dir}/../build_tutorial.sh" "$@"
