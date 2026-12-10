// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
//
// The viewer's depth colour range by baseline (apps/common/view_helpers.hpp):
// a 60 mm module gets the long range, a 20 mm one the short range, and a
// baseline not known yet goes by the product profile instead of reading as 0.
#include "check.hpp"
#include "common/view_helpers.hpp"

#include "cndcam/types.hpp"

namespace {

bool isLong(const DepthDisplayRange& r) { return r.min_m == 0.19 && r.max_m == 2.83; }
bool isShort(const DepthDisplayRange& r) { return r.min_m == 0.07 && r.max_m == 0.94; }

}  // namespace

NXTEST_CASE(depth_display_range) {
    // The CNS module the range was reported for: 57.17 mm from its EEPROM.
    CHECK(isLong(depthDisplayRange(0.05717)));
    CHECK(isLong(depthDisplayRange(0.06)));
    CHECK(isShort(depthDisplayRange(0.02)));
    CHECK(isShort(depthDisplayRange(0.0199075)));
    CHECK(isLong(depthDisplayRange(0.04)));

    // The calibration's baseline wins; none yet (0) takes the profile's.
    const double cns100 = cndcam::getProductProfile(cndcam::DeviceModel::CNS100).baseline_m;
    const double cns101 = cndcam::getProductProfile(cndcam::DeviceModel::CNS101).baseline_m;
    CHECK(depthRangeBaseline(0.05717, cns101) == 0.05717);
    CHECK(depthRangeBaseline(0.02, cns100) == 0.02);
    CHECK(isLong(depthDisplayRange(depthRangeBaseline(0.0, cns100))));
    CHECK(isShort(depthDisplayRange(depthRangeBaseline(0.0, cns101))));
    CHECK(!isShort(depthDisplayRange(depthRangeBaseline(0.0, cns100))));
    return nxtest::report("depth_display_range");
}
