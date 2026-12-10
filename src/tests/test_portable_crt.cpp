// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "check.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include <cerrno>
#include <cstdlib>
#include <string>

namespace {
constexpr const char* kName = "CNDCAM_TEST_PORTABLE_CRT";
void setValue(const char* value) {
#if defined(_MSC_VER)
    CHECK(::_putenv_s(kName, value ? value : "") == 0);
#else
    CHECK(value ? ::setenv(kName, value, 1) == 0 : ::unsetenv(kName) == 0);
#endif
}
}

NXTEST_CASE(portable_crt) {
    using namespace cndcam::detail;
    setValue(nullptr);
    CHECK(environmentVariable(kName).empty());
    setValue("first");
    const std::string first = environmentVariable(kName);
    setValue("second");
    CHECK(first == "first");
    CHECK(environmentVariable(kName) == "second");
    setValue("");
    CHECK(environmentVariable(kName).empty());
    setValue(nullptr);

    CHECK(!errorMessage(EINVAL).empty());
    CHECK(!errorMessage(ENOENT).empty());

    std::tm utc{}, local{};
    CHECK(utcTime(946684800, utc)); // 2000-01-01T00:00:00Z
    CHECK(utc.tm_year == 100 && utc.tm_mon == 0 && utc.tm_mday == 1);
    CHECK(utc.tm_hour == 0 && utc.tm_min == 0 && utc.tm_sec == 0);
    CHECK(localTime(946684800, local));
    CHECK(local.tm_mon >= 0 && local.tm_mon <= 11);
    CHECK(local.tm_hour >= 0 && local.tm_hour <= 23);
    CHECK(utc.tm_hour == 0); // The local conversion cannot overwrite this result.
    return nxtest::report("portable_crt");
}
