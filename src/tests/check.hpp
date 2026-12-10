// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Lightweight, dependency-free test macros (no gtest/network, ROS-free, cross-platform).
#include <cstdio>
#include <cmath>
#include <cstring>
#include <map>
#include <string>

namespace nxtest {
inline int& failures() { static int f = 0; return f; }
inline int report(const char* name) {
    if (failures() == 0) { std::printf("[PASS] %s\n", name); return 0; }
    std::printf("[FAIL] %s (%d check(s) failed)\n", name, failures());
    return 1;
}

// Test cases. Each former test program is one case; the cases of one
// executable share a runner, and ctest runs each as `<exe> <case>`.
// A case returns 0 to pass, 77 to skip, anything else to fail.
using CaseFn = int (*)();
inline std::map<std::string, CaseFn>& cases() { static std::map<std::string, CaseFn> c; return c; }
struct CaseRegistrar {
    CaseRegistrar(const char* name, CaseFn fn) { cases()[name] = fn; }
};

// `<exe> <case>` runs one case, `<exe> --list` names them, `<exe>` runs all.
inline int runMain(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--list") == 0) {
        for (const auto& c : cases()) std::printf("%s\n", c.first.c_str());
        return 0;
    }
    if (argc > 1) {
        const auto it = cases().find(argv[1]);
        if (it == cases().end()) { std::printf("unknown case: %s\n", argv[1]); return 2; }
        failures() = 0;
        return it->second();
    }
    int failed = 0;
    for (const auto& c : cases()) {
        failures() = 0;
        const int rc = c.second();
        if (rc == 77) std::printf("[SKIP] %s\n", c.first.c_str());
        else if (rc != 0) ++failed;
    }
    std::printf("%d of %zu case(s) failed\n", failed, cases().size());
    return failed ? 1 : 0;
}
} // namespace nxtest

#define NXTEST_CASE(name)                                                        \
    static int nxtest_case_##name();                                             \
    static const ::nxtest::CaseRegistrar nxtest_registrar_##name(#name,          \
                                                                 &nxtest_case_##name); \
    static int nxtest_case_##name()

#define CHECK(cond)                                                              \
    do { if (!(cond)) {                                                          \
        std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);            \
        ++nxtest::failures();                                                    \
    } } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
    do { double _d = std::fabs((double)(a) - (double)(b));                       \
        if (_d > (double)(tol)) {                                                \
            std::printf("  FAIL %s:%d: |%s - %s| = %g > %g\n",                   \
                        __FILE__, __LINE__, #a, #b, _d, (double)(tol));          \
            ++nxtest::failures();                                                \
        } } while (0)
