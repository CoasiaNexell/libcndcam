// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include <cstdlib>
#include <ctime>
#include <memory>
#include <string>
#include <system_error>

namespace cndcam::detail {

// Own the value so another environment query cannot invalidate it.
inline std::string environmentVariable(const char* name) {
    if (!name || !*name) return {};
#if defined(_MSC_VER)
    char* raw = nullptr;
    const auto result = ::_dupenv_s(&raw, nullptr, name);
    std::unique_ptr<char, decltype(&std::free)> value(raw, &std::free);
    return result == 0 && value ? std::string(value.get()) : std::string{};
#else
    const char* value = std::getenv(name);
    return value ? std::string(value) : std::string{};
#endif
}

inline std::string errorMessage(int error) {
    return std::error_code(error, std::generic_category()).message();
}

inline bool localTime(std::time_t value, std::tm& out) {
#if defined(_MSC_VER)
    return ::localtime_s(&out, &value) == 0;
#else
    return ::localtime_r(&value, &out) != nullptr;
#endif
}

inline bool utcTime(std::time_t value, std::tm& out) {
#if defined(_MSC_VER)
    return ::gmtime_s(&out, &value) == 0;
#else
    return ::gmtime_r(&value, &out) != nullptr;
#endif
}

} // namespace cndcam::detail
