// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "viewer_startup_config.hpp"
#include "cndcam/detail/portable_crt.hpp"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <initializer_list>
#if defined(_WIN32)
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif

namespace cndcam_viewer {
namespace {
struct Reader {
    std::string& error;
    bool fail(const std::string& message) { if (error.empty()) error = message; return false; }
    bool keys(const cv::FileNode& node, const std::string& path,
              std::initializer_list<const char*> allowed) {
        if (!node.isMap()) return fail(path + " must be a map");
        for (const auto& item : node) {
            const std::string key = item.name();
            if (std::none_of(allowed.begin(), allowed.end(),
                             [&](const char* k) { return key == k; }))
                return fail("unknown key '" + path + "." + key + "'");
        }
        return true;
    }
    bool integer(const cv::FileNode& node, const char* key, const std::string& path,
                 int& value) {
        const auto v = node[key];
        if (v.isNone()) return true;
        if (!v.isInt()) return fail(path + "." + key + " must be an integer");
        value = static_cast<int>(v);
        return true;
    }
    static std::string word(const cv::FileNode& v) {
        std::string s = static_cast<std::string>(v);
        for (std::size_t i = 1; i < s.size(); ++i)
            if (s[i] == '#' && std::isspace(static_cast<unsigned char>(s[i - 1]))) {
                s.erase(i); break;
            }
        const auto first = s.find_first_not_of(" \t\r\n");
        if (first == std::string::npos) return {};
        s = s.substr(first, s.find_last_not_of(" \t\r\n") - first + 1);
        std::transform(s.begin(), s.end(), s.begin(),
                       [](unsigned char c) { return std::tolower(c); });
        return s;
    }
    bool choice(const cv::FileNode& node, const char* key, const std::string& path,
                const char* a, const char* b, std::string& value) {
        const auto v = node[key];
        if (v.isNone()) return true;
        if (!v.isString()) return fail(path + "." + key + " must be a string");
        const auto s = word(v);
        if (s != a && s != b) return fail(path + "." + key + " must be " + a + " or " + b);
        value = s;
        return true;
    }
    bool boolean(const cv::FileNode& node, const char* key, const std::string& path,
                 bool& value) {
        const auto v = node[key];
        if (v.isNone()) return true;
        if (v.isInt() && (static_cast<int>(v) == 0 || static_cast<int>(v) == 1)) {
            value = static_cast<int>(v) != 0; return true;
        }
        if (v.isString()) {
            const auto s = word(v);
            if (s == "true" || s == "yes" || s == "on" || s == "1") { value = true; return true; }
            if (s == "false" || s == "no" || s == "off" || s == "0") { value = false; return true; }
        }
        return fail(path + "." + key + " must be 0/1 or true/false");
    }
};
}

std::string findViewerConfig(const std::string& cli_path) {
    namespace fs = std::filesystem;
    // 1. --config, 2. CNDCAM_CONFIG: named by the user, used even if missing
    // (loading it then says so).
    if (!cli_path.empty()) return cli_path;
    if (std::string env = cndcam::detail::environmentVariable("CNDCAM_CONFIG"); !env.empty()) return env;
    std::error_code ec;
    fs::path exe;
#if defined(_WIN32)
    // A distributed viewer has no source tree. Find the config beside the EXE,
    // including when Explorer starts it with another working directory.
    std::wstring path(32768, L'\0');
    const DWORD size = GetModuleFileNameW(nullptr, path.data(), static_cast<DWORD>(path.size()));
    if (size == 0 || size >= path.size())
        ec = std::make_error_code(std::errc::filename_too_long);
    else
        exe = fs::path(path.substr(0, size));
#else
    exe = fs::read_symlink("/proc/self/exe", ec);
#endif
    if (!ec) {
        // 3. Beside the executable (the Windows ZIP, or one dropped in by hand).
        const fs::path beside = exe.parent_path() / "cndcam_config.yaml";
        if (fs::is_regular_file(beside, ec)) return beside.string();
#ifdef CNDCAM_VIEWER_INSTALLED_CONFIG
        // 4a. Installed: <prefix>/etc/cndcam/cndcam_config.yaml.
        const fs::path installed =
            (exe.parent_path() / CNDCAM_VIEWER_INSTALLED_CONFIG).lexically_normal();
        if (fs::is_regular_file(installed, ec)) return installed.string();
#endif
    }
#ifdef CNDCAM_VIEWER_CONFIG_FALLBACK
    // 4b. Run from the build tree: the source tree's.
    if (fs::is_regular_file(CNDCAM_VIEWER_CONFIG_FALLBACK, ec))
        return CNDCAM_VIEWER_CONFIG_FALLBACK;
#endif
    return {};
}

namespace {
bool parseImpl(const cv::FileNode& root, ViewerStartupConfig& out, std::string& error) {
    error.clear();
    Reader r{error};
    ViewerStartupConfig c;
    cv::FileNode configured_mode;
    if (!r.keys(root, "cndcam_viewer_config", {"version", "startup", "depth_engines", "isp_presets"}))
        return false;
    int version = 1;
    if (!r.integer(root, "version", "cndcam_viewer_config", version)) return false;
    if (version != 1) return r.fail("cndcam_viewer_config.version must be 1");
    const auto startup = root["startup"];
    if (!startup.isNone()) {
        const std::string path = "cndcam_viewer_config.startup";
        if (!r.keys(startup, path, {"session", "cns"}) ||
            !r.choice(startup, "session", path, "cns", "cnd", c.session)) return false;
        const auto cns = startup["cns"];
        if (!cns.isNone()) {
            const std::string cp = path + ".cns";
            if (!r.keys(cns, cp, {"left_camera", "right_camera", "depth_engine", "depth_threshold", "sensor_mode",
                                 "width", "height", "fps", "auto_apply"}) ||
                !r.choice(cns, "depth_engine", cp, "nsdnet", "sgbm", c.cns.depth_engine) ||
                !r.boolean(cns, "auto_apply", cp, c.cns.auto_apply)) return false;
            const auto threshold = cns["depth_threshold"];
            if (!threshold.isNone()) {
                if (!threshold.isInt() && !threshold.isReal())
                    return r.fail(cp + ".depth_threshold must be a number in [0, 1]");
                const double value = static_cast<double>(threshold);
                if (!std::isfinite(value) || value < 0 || value > 1)
                    return r.fail(cp + ".depth_threshold must be a number in [0, 1]");
                c.cns.depth_threshold = static_cast<float>(value);
            }
            configured_mode = cns["sensor_mode"];
            for (const auto& entry : {std::pair<const char*, int*>{"left_camera", &c.cns.left_camera},
                 {"right_camera", &c.cns.right_camera},
                 {"width", &c.cns.width}, {"height", &c.cns.height}, {"fps", &c.cns.fps}})
                if (!r.integer(cns, entry.first, cp, *entry.second)) return false;
            if (c.cns.left_camera < -1 || c.cns.right_camera < -1)
                return r.fail(cp + ": camera indices must be -1 or greater");
            if (c.cns.auto_apply && (c.cns.left_camera < 0 || c.cns.right_camera < 0))
                return r.fail(cp + ": auto_apply needs a left and a right camera");
            if (c.cns.left_camera >= 0 && c.cns.left_camera == c.cns.right_camera)
                return r.fail(cp + ": left_camera and right_camera must be different nodes");
            if (c.cns.width <= 0 || c.cns.height <= 0 || c.cns.fps <= 0)
                return r.fail(cp + ": width, height and fps must be positive integers");
        }
    }
    // The mode itself is picked when the camera opens, from the driver's own
    // list (cndcam::queryCnsSensorModes): no camera is there to ask yet, and
    // a table copied here would drift from the driver. A number is kept only
    // so the open can refuse it when it does not match width/height/fps.
    if (!configured_mode.isNone()) {
        if (configured_mode.isString() && Reader::word(configured_mode) == "auto") {
            c.cns.sensor_mode = -1;
        } else if (configured_mode.isInt() && static_cast<int>(configured_mode) >= 0) {
            c.cns.sensor_mode = static_cast<int>(configured_mode);
        } else {
            return r.fail("startup.cns.sensor_mode must be auto or a mode number of 0 or more");
        }
    }
    out = std::move(c);
    return true;
}

} // namespace

cndcam::Status parseViewerStartup(const cv::FileNode& root, ViewerStartupConfig& out) {
    std::string error;
    if (parseImpl(root, out, error)) return cndcam::Status::Ok();
    return cndcam::Status::Error(cndcam::StatusCode::InvalidParam, error);
}

cndcam::Status loadViewerStartup(const std::string& path, ViewerStartupConfig& out) {
    try {
        cv::FileStorage file(path, cv::FileStorage::READ);
        if (!file.isOpened())
            return cndcam::Status::Error(cndcam::StatusCode::IoError, path + ": cannot read config");
        const cndcam::Status s = parseViewerStartup(file["cndcam_viewer_config"], out);
        if (s.ok()) return s;
        return cndcam::Status::Error(s.code(), path + ": " + s.message());
    } catch (const cv::Exception& e) {
        return cndcam::Status::Error(cndcam::StatusCode::InvalidParam, path + ": " + e.what());
    }
}
} // namespace cndcam_viewer
