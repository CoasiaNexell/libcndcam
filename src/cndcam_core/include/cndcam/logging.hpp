// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/status.hpp"
#include <atomic>
#include <cerrno>
#include <cstdio>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>

namespace cndcam {

enum class LogLevel : int {
    Trace = 0,
    Debug = 1,
    Info  = 2,
    Warn  = 3,
    Error = 4,
    Fatal = 5,
    Off   = 6
};

inline std::string_view toString(LogLevel level) {
    switch (level) {
    case LogLevel::Trace: return "TRACE";
    case LogLevel::Debug: return "DEBUG";
    case LogLevel::Info:  return "INFO";
    case LogLevel::Warn:  return "WARN";
    case LogLevel::Error: return "ERROR";
    case LogLevel::Fatal: return "FATAL";
    case LogLevel::Off:   return "OFF";
    }
    return "UNKNOWN";
}

using LogCallback = std::function<void(LogLevel level, const char* tag, const char* message)>;

namespace detail {

inline std::atomic<LogLevel>& globalLogLevel() {
    static std::atomic<LogLevel> level{LogLevel::Info};
    return level;
}

// The callback is replaced and read under a lock, and handed out as a shared_ptr
// so a log call in flight keeps the callback it started with alive. It is safe
// to call setLogCallback() at any time, from any thread, while others log.
struct LogSink {
    std::mutex                              mutex;
    std::shared_ptr<const LogCallback>      callback;
};

inline LogSink& globalLogSink() {
    static LogSink sink;
    return sink;
}

// Thread-local storage for the most recent failure status.
inline Status& threadLastStatus() {
    thread_local Status last_status = Status::Ok();
    return last_status;
}

// Thread-local copy of the most recent Warn-or-above message. Lets a public
// entry point turn "the backend logged why it gave up" into a Status.
inline std::string& threadLastWarn() {
    thread_local std::string last_warn;
    return last_warn;
}

inline void defaultConsoleLog(LogLevel level, const char* tag, const char* message) {
    std::ostream& os = (level >= LogLevel::Warn) ? std::cerr : std::cout;
    os << "[" << toString(level) << "] [" << (tag ? tag : "CndCam") << "] " << message << "\n";
}

} // namespace detail

inline void setLogLevel(LogLevel level) {
    detail::globalLogLevel().store(level, std::memory_order_relaxed);
}

inline LogLevel getLogLevel() {
    return detail::globalLogLevel().load(std::memory_order_relaxed);
}

// Replace the log sink. A null/empty callback restores the default console sink.
// Thread-safe; the callback itself may run on any thread and must be thread-safe.
inline void setLogCallback(LogCallback cb) {
    auto& sink = detail::globalLogSink();
    std::shared_ptr<const LogCallback> next =
        cb ? std::make_shared<const LogCallback>(std::move(cb)) : nullptr;
    std::lock_guard<std::mutex> lock(sink.mutex);
    sink.callback = std::move(next);
}

inline void logMessage(LogLevel level, const char* tag, const std::string& message) {
    if (level >= LogLevel::Warn && level < LogLevel::Off) {
        detail::threadLastWarn() = message;
    }
    if (level < getLogLevel() || level >= LogLevel::Off) {
        return;
    }
    std::shared_ptr<const LogCallback> cb;
    {
        auto& sink = detail::globalLogSink();
        std::lock_guard<std::mutex> lock(sink.mutex);
        cb = sink.callback;
    }
    if (cb) {
        (*cb)(level, tag, message.c_str());
    } else {
        detail::defaultConsoleLog(level, tag, message.c_str());
    }
}

// Set the last status on the current thread. If it represents an error, also log it.
inline Status recordStatus(Status status, const char* tag = nullptr) {
    detail::threadLastStatus() = status;
    if (!status.ok()) {
        logMessage(LogLevel::Error, tag ? tag : "Status", status.toString());
    }
    return status;
}

// Start of a public operation: forget what an earlier call left behind.
inline void beginOperation() {
    detail::threadLastStatus() = Status::Ok();
    detail::threadLastWarn().clear();
}

// Map an errno value to the closest StatusCode.
inline StatusCode codeFromErrno(int e) {
    switch (e) {
    case 0:                          return StatusCode::Ok;
    case EACCES: case EPERM:         return StatusCode::PermissionDenied;
    case EBUSY:                      return StatusCode::DeviceBusy;
    case ENOENT: case ENODEV:
    case ENXIO:                      return StatusCode::DeviceNotFound;
    case ETIMEDOUT:                  return StatusCode::Timeout;
    case EINVAL:                     return StatusCode::InvalidParam;
    case EPIPE: case EIO:
#ifdef ESHUTDOWN  // POSIX only; the MSVC CRT has no ESHUTDOWN.
    case ESHUTDOWN:
#endif
    case EPROTO:                     return StatusCode::Disconnected;
    default:                         return StatusCode::IoError;
    }
}

// End of a failed public operation: the status a backend recorded, or else the
// last warning it logged under `fallback`, or else a bare `fallback`.
inline Status takeFailure(StatusCode fallback, const char* default_message = "unspecified failure") {
    Status s = detail::threadLastStatus();
    if (!s.ok()) return s;
    const std::string& w = detail::threadLastWarn();
    return Status::Error(fallback, w.empty() ? std::string(default_message) : w);
}

// Retrieve the most recent status on the calling thread.
inline Status getLastStatus() {
    return detail::threadLastStatus();
}

// Clear the thread-local status.
inline void clearLastStatus() {
    detail::threadLastStatus() = Status::Ok();
}

} // namespace cndcam

// Convenience logging macros
#define CNDCAM_LOG(level, tag, ...) \
    do { \
        if ((level) >= ::cndcam::getLogLevel()) { \
            std::ostringstream _cndcam_oss; \
            _cndcam_oss << __VA_ARGS__; \
            ::cndcam::logMessage((level), (tag), _cndcam_oss.str()); \
        } \
    } while (0)

#define CNDCAM_LOG_DEBUG(tag, ...) CNDCAM_LOG(::cndcam::LogLevel::Debug, tag, __VA_ARGS__)
#define CNDCAM_LOG_INFO(tag, ...)  CNDCAM_LOG(::cndcam::LogLevel::Info, tag, __VA_ARGS__)
#define CNDCAM_LOG_WARN(tag, ...)  CNDCAM_LOG(::cndcam::LogLevel::Warn, tag, __VA_ARGS__)
#define CNDCAM_LOG_ERROR(tag, ...) CNDCAM_LOG(::cndcam::LogLevel::Error, tag, __VA_ARGS__)

// Like CNDCAM_MAKE_ERROR, with the code chosen from an errno value.
#define CNDCAM_MAKE_ERRNO(err, tag, ...) \
    ([&]() -> ::cndcam::Status { \
        const int _err = (err); \
        std::ostringstream _oss; \
        _oss << __VA_ARGS__; \
        return ::cndcam::recordStatus(::cndcam::Status::Error(::cndcam::codeFromErrno(_err), _oss.str(), _err), (tag)); \
    }())

// printf-style variant, for call sites that format with %d/%s. The compiler still
// checks the arguments against the format; a trailing newline is dropped.
#define CNDCAM_LOGF(level, tag, ...) \
    do { \
        if ((level) >= ::cndcam::getLogLevel()) { \
            char _cndcam_buf[1024]; \
            std::snprintf(_cndcam_buf, sizeof _cndcam_buf, __VA_ARGS__); \
            std::string _cndcam_msg(_cndcam_buf); \
            while (!_cndcam_msg.empty() && (_cndcam_msg.back() == '\n' || _cndcam_msg.back() == '\r')) \
                _cndcam_msg.pop_back(); \
            ::cndcam::logMessage((level), (tag), _cndcam_msg); \
        } \
    } while (0)

// Record failure status and log simultaneously
#define CNDCAM_MAKE_ERROR(code, tag, ...) \
    ([&]() -> ::cndcam::Status { \
        std::ostringstream _oss; \
        _oss << __VA_ARGS__; \
        return ::cndcam::recordStatus(::cndcam::Status::Error((code), _oss.str()), (tag)); \
    }())
