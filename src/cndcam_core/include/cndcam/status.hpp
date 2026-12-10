// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include <cstdint>
#include <ostream>
#include <string>
#include <string_view>
#include <utility>

namespace cndcam {

// Explicit error codes across the CndCam SDK.
enum class StatusCode : int {
    Ok = 0,
    InvalidParam = 1,
    DeviceNotFound = 2,
    DeviceBusy = 3,
    PermissionDenied = 4,
    Timeout = 5,
    BackendError = 6,
    NotSupported = 7,
    Disconnected = 8,
    IoError = 9,
    CalibError = 10,
    InternalError = 11
};

inline std::string_view toString(StatusCode code) {
    switch (code) {
    case StatusCode::Ok:               return "Ok";
    case StatusCode::InvalidParam:     return "InvalidParam";
    case StatusCode::DeviceNotFound:   return "DeviceNotFound";
    case StatusCode::DeviceBusy:       return "DeviceBusy";
    case StatusCode::PermissionDenied: return "PermissionDenied";
    case StatusCode::Timeout:          return "Timeout";
    case StatusCode::BackendError:     return "BackendError";
    case StatusCode::NotSupported:     return "NotSupported";
    case StatusCode::Disconnected:     return "Disconnected";
    case StatusCode::IoError:          return "IoError";
    case StatusCode::CalibError:       return "CalibError";
    case StatusCode::InternalError:    return "InternalError";
    }
    return "Unknown";
}

// Rich status type encapsulating error code, human-readable message,
// and underlying OS/system error code (e.g. errno or GetLastError()).
class Status {
public:
    Status() : code_(StatusCode::Ok), system_code_(0) {}

    explicit Status(StatusCode code, std::string message = "", int system_code = 0)
        : code_(code), message_(std::move(message)), system_code_(system_code) {}

    static Status Ok() {
        return Status();
    }

    static Status Error(StatusCode code, std::string message, int system_code = 0) {
        return Status(code, std::move(message), system_code);
    }

    bool ok() const { return code_ == StatusCode::Ok; }
    explicit operator bool() const { return ok(); }

    StatusCode code() const { return code_; }
    const std::string& message() const { return message_; }
    int systemCode() const { return system_code_; }

    std::string toString() const {
        if (ok()) return "Ok";
        std::string s = std::string(cndcam::toString(code_));
        if (!message_.empty()) {
            s += ": ";
            s += message_;
        }
        if (system_code_ != 0) {
            s += " (sys=" + std::to_string(system_code_) + ")";
        }
        return s;
    }

private:
    StatusCode  code_;
    std::string message_;
    int         system_code_;
};

inline std::ostream& operator<<(std::ostream& os, const Status& status) {
    return os << status.toString();
}

// Result<T> represents either a value of type T or a failure Status.
template <typename T>
class Result {
public:
    Result(T value) : value_(std::move(value)), status_(Status::Ok()) {}
    Result(Status status) : value_{}, status_(std::move(status)) {}
    Result(StatusCode code, std::string msg = "", int sys_code = 0)
        : value_{}, status_(Status::Error(code, std::move(msg), sys_code)) {}

    bool ok() const { return status_.ok(); }
    explicit operator bool() const { return ok(); }

    const Status& status() const { return status_; }
    StatusCode code() const { return status_.code(); }
    const std::string& message() const { return status_.message(); }

    T& value() { return value_; }
    const T& value() const { return value_; }

    T* operator->() { return &value_; }
    const T* operator->() const { return &value_; }

    T& operator*() { return value_; }
    const T& operator*() const { return value_; }

private:
    T      value_;
    Status status_;
};

// Specialization for void Result
template <>
class Result<void> {
public:
    Result() : status_(Status::Ok()) {}
    Result(Status status) : status_(std::move(status)) {}
    Result(StatusCode code, std::string msg = "", int sys_code = 0)
        : status_(Status::Error(code, std::move(msg), sys_code)) {}

    bool ok() const { return status_.ok(); }
    explicit operator bool() const { return ok(); }

    const Status& status() const { return status_; }
    StatusCode code() const { return status_.code(); }
    const std::string& message() const { return status_.message(); }

private:
    Status status_;
};

} // namespace cndcam
