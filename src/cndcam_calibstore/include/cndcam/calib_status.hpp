// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Status-returning counterparts of the `bool f(..., std::string& error)` calls in
// calib_store.hpp and calib_eeprom.hpp. The bool forms remain; these say the same
// thing as a cndcam::Status (code + message), so a caller handles calibration
// failures the way it handles a camera's.

#include "cndcam/status.hpp"
#include <algorithm>
#include <cctype>
#include <string>

namespace cndcam {
namespace detail {

inline bool containsNoCase(const std::string& text, const char* needle) {
    std::string hay = text;
    std::string n = needle;
    std::transform(hay.begin(), hay.end(), hay.begin(), [](unsigned char c) { return std::tolower(c); });
    std::transform(n.begin(), n.end(), n.begin(), [](unsigned char c) { return std::tolower(c); });
    return hay.find(n) != std::string::npos;
}

// The calibration code reports reasons as text (with strerror() for OS failures).
// Pick the closest StatusCode from it; `fallback` when nothing says more.
inline StatusCode classifyCalibError(StatusCode fallback, const std::string& message) {
    if (containsNoCase(message, "permission denied")) return StatusCode::PermissionDenied;
    if (containsNoCase(message, "busy")) return StatusCode::DeviceBusy;
    if (containsNoCase(message, "no such file") || containsNoCase(message, "no such device"))
        return StatusCode::DeviceNotFound;
    if (containsNoCase(message, "layout module")) return StatusCode::NotSupported;
    if (message == "not open" || containsNoCase(message, "no eeprom open")) return StatusCode::InvalidParam;
    if (containsNoCase(message, "crc") || containsNoCase(message, "magic") ||
        containsNoCase(message, "blank") || containsNoCase(message, "not a calibration"))
        return StatusCode::CalibError;
    return fallback;
}

// ok -> Ok. Otherwise an error carrying `error` as its message. A failure that
// left `error` empty still fails, with a message saying so.
inline Status calibStatus(bool ok, const std::string& error, StatusCode fallback) {
    if (ok) return Status::Ok();
    const std::string msg = error.empty() ? std::string("failed (no reason given)") : error;
    return Status::Error(classifyCalibError(fallback, msg), msg);
}

}  // namespace detail
}  // namespace cndcam
