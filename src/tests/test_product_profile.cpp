// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// ProductProfile and resolveOpenParams(): only that the table agrees with
// itself. The numbers are placeholders until each product is specified, so
// none of them is pinned here.
#include "check.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/types.hpp"

#include <set>
#include <string>

using namespace cndcam;

namespace {

const DeviceModel kModels[] = {DeviceModel::CND100, DeviceModel::CND110,
                               DeviceModel::CNS100, DeviceModel::CNS101};

void testProfilesAgreeWithTheirModel() {
    std::set<std::string> names;
    for (DeviceModel m : kModels) {
        const ProductProfile& p = getProductProfile(m);
        CHECK(p.model == m);
        // CND is a depth camera, CNS a raw stereo source.
        if (p.family == DeviceFamily::CND) CHECK(p.kind == DeviceKind::DepthCamera);
        else                               CHECK(p.kind == DeviceKind::StereoSource);
        CHECK(p.default_width > 0 && p.default_height > 0 && p.default_fps > 0);
        CHECK(p.min_depth_m > 0.0 && p.min_depth_m < p.max_depth_m);
        CHECK(p.baseline_m >= 0.0);
        const std::string name(toString(m));
        CHECK(!name.empty());
        names.insert(name);
    }
    CHECK(names.size() == sizeof(kModels) / sizeof(kModels[0]));   // Distinct names.

    for (DeviceFamily f : {DeviceFamily::CND, DeviceFamily::CNS})
        CHECK(getProductProfile(defaultModelForFamily(f)).family == f);
}

void testResolveFillsOnlyWhatIsUnset() {
    for (DeviceModel m : kModels) {
        const ProductProfile& p = getProductProfile(m);
        OpenParams user;
        user.model = m;
        const OpenParams r = resolveOpenParams(user);
        CHECK(r.width == p.default_width && r.height == p.default_height && r.fps == p.default_fps);

        // Values the user gave are kept; a non-positive one counts as unset.
        OpenParams given = user;
        given.width = p.default_width + 2;
        given.height = -1;
        given.fps = p.default_fps + 1;
        const OpenParams g = resolveOpenParams(given);
        CHECK(g.width == given.width && g.fps == given.fps);
        CHECK(g.height == p.default_height);

        StereoOpenParams su;
        su.model = m;
        const StereoOpenParams sr = resolveStereoOpenParams(su);
        CHECK(sr.width == p.default_width && sr.height == p.default_height && sr.fps == p.default_fps);

        const ValidationCriteria c = defaultValidationCriteria(m);
        CHECK(c.plausible_min_m == p.min_depth_m && c.plausible_max_m == p.max_depth_m);
    }
}

}  // namespace

NXTEST_CASE(product_profile) {
    testProfilesAgreeWithTheirModel();
    testResolveFillsOnlyWhatIsUnset();
    return nxtest::report("product_profile");
}
