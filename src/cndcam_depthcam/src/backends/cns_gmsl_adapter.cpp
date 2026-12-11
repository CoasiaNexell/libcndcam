// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "cns_gmsl_adapter.hpp"
#include "nexell/swisp/log.hpp"
#include "frame_internal.hpp"

#include <opencv2/imgproc.hpp>

#include <chrono>
#include <cctype>
#include <cerrno>
#include <thread>
#include <cmath>
#include <cstdio>
#if defined(__linux__)
#include <linux/videodev2.h>
#endif
#include <cstdlib>
#include <cstring>
#include <sys/stat.h>
#include <unistd.h>   // environ
#include <algorithm>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <utility>

namespace cndcam {

namespace {

namespace sw = nexell::swisp;

// Frame sync reporting. The two sensors sync to each other in hardware -- one
// dual sync master, one slave, over a shared GPIO -- and a healthy pair lands
// within microseconds (measured 4-11 us at 30 fps, 1920x1440). Saying that it
// stopped holding needs two guards. The streams start about a second apart and
// a slave only snaps to the master's phase once it is itself streaming, so the
// opening pairs are far apart and mean nothing; and one late buffer is not a
// lost sync.
constexpr int kSyncSettleFrames = 15;
constexpr int kSyncLostFrames = 10;
// How long every buffer may be held downstream before the capture stage
// calls it a stall rather than a busy moment. Generous on purpose: a
// single slow ISP frame must not end the stream, and a downstream that
// has genuinely stopped will not come back inside a second either.
constexpr uint64_t kHeldBusyLimitNs = 1000ull * 1000 * 1000;

bool isIntegerString(const std::string& s) {
    if (s.empty()) return false;
    size_t i = (s[0] == '-' || s[0] == '+') ? 1 : 0;
    if (i == s.size()) return false;
    for (; i < s.size(); ++i) {
        if (!std::isdigit(static_cast<unsigned char>(s[i]))) return false;
    }
    return true;
}

// CNDCAM_ISP_APPLY_LATENCY overrides the profile's isp_apply_latency_frames,
// for measuring it.
int ispApplyLatencyFrames(int profile_value) {
    const char* env = std::getenv("CNDCAM_ISP_APPLY_LATENCY");
    if (env == nullptr || *env == '\0') return profile_value;
    char* end = nullptr;
    const long v = std::strtol(env, &end, 10);
    return end != env && *end == '\0' && v >= -1 && v <= 16 ? static_cast<int>(v) : profile_value;
}

// steady_clock nanoseconds, the clock every capture stage stamp is on. Not the
// clock of the V4L2 buffer timestamps, which the Tegra VI keeps on its own.
uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

const StereoSensorMode* findMode(const std::vector<StereoSensorMode>& modes, int index) {
    for (const StereoSensorMode& m : modes) if (m.index == index) return &m;
    return nullptr;
}

// The sensor mode for what was asked (2026-11-04, ISP_PARAMETER_EXTERNALIZATION
// 0.8): width/height/fps choose it, the model's default where not given;
// sensor_mode, when given, must agree with whatever else was. `asked` is the
// caller's params before the model's defaults filled them, so "not given" can
// be told from "given the default". A rate not given takes the model's when
// the mode streams at it, else the mode's nearest.
bool chooseSensorMode(const StereoOpenParams& asked, const ProductProfile& profile,
                      const std::vector<StereoSensorMode>& modes, int& mode,
                      int& fps, std::string& error) {
    const auto perEye = [](const StereoSensorMode& m) { return m.width; };
    const auto has = [](const StereoSensorMode& m, int f) {
        return std::find(m.fps.begin(), m.fps.end(), f) != m.fps.end();
    };
    const auto nearest = [](const StereoSensorMode& m, int f) {
        int best = m.fps.empty() ? f : m.fps.front();
        for (int v : m.fps) if (std::abs(v - f) < std::abs(best - f)) best = v;
        return best;
    };
    const auto list = [&] {
        std::string out;
        for (const auto& m : modes) {
            out += "\n  mode " + std::to_string(m.index) + ": " + std::to_string(perEye(m)) +
                   "x" + std::to_string(m.height) + " @";
            for (size_t i = 0; i < m.fps.size(); ++i)
                out += (i ? "/" : "") + std::to_string(m.fps[i]);
        }
        return out;
    };
    if (asked.sensor_mode >= 0) {
        const StereoSensorMode* p = findMode(modes, asked.sensor_mode);
        if (!p) {
            error = "no sensor mode " + std::to_string(asked.sensor_mode) + "; the modes are:" + list();
            return false;
        }
        if ((asked.width > 0 && asked.width != perEye(*p)) ||
            (asked.height > 0 && asked.height != p->height)) {
            error = "sensor mode " + std::to_string(asked.sensor_mode) + " reads out " +
                    std::to_string(perEye(*p)) + "x" + std::to_string(p->height) + ", not " +
                    std::to_string(asked.width) + "x" + std::to_string(asked.height) + list();
            return false;
        }
        if (asked.fps > 0 && !has(*p, asked.fps)) {
            error = "sensor mode " + std::to_string(asked.sensor_mode) + " does not stream at " +
                    std::to_string(asked.fps) + " fps" + list();
            return false;
        }
        mode = asked.sensor_mode;
        fps = asked.fps > 0 ? asked.fps : nearest(*p, profile.default_fps);
        return true;
    }
    const int w = asked.width > 0 ? asked.width : profile.default_width;
    const int h = asked.height > 0 ? asked.height : profile.default_height;
    const StereoSensorMode* sized = nullptr;
    for (const auto& m : modes) {
        if (perEye(m) != w || m.height != h) continue;
        if (asked.fps > 0 ? has(m, asked.fps) : true) {
            if (!sized || (asked.fps <= 0 && has(m, profile.default_fps) && !has(*sized, profile.default_fps)))
                sized = &m;
        }
    }
    if (!sized) {
        error = "no sensor mode streams " + std::to_string(w) + "x" + std::to_string(h) +
                (asked.fps > 0 ? " @" + std::to_string(asked.fps) : std::string()) + "; the modes are:" + list();
        return false;
    }
    mode = sized->index;
    fps = asked.fps > 0 ? asked.fps : nearest(*sized, profile.default_fps);
    return true;
}

sw::ProfileParams profileFor(const std::string& module_profile, const std::string& usage_profile,
                             const std::string& awb = std::string()) {
    sw::ProfileParams p;
    p.module_profile = module_profile;
    p.usage_profile = usage_profile;
    p.awb_calibration = awb;
    return p;
}

} // namespace

StereoOpenParams CnsGmslAdapter::shippedOpenParams(DeviceModel model, const std::string& module_profile,
                                                   const std::string& usage_profile) {
    // As the module ships: the Nexell SW ISP's settings for the module and
    // the usage profile, the overrides file over them
    // (IspSession::defaultConfig()). An empty module is the one installed
    // with the library.
    StereoOpenParams p;
    p.model = model;
    p.module_profile = module_profile;
    p.usage_profile = usage_profile;
    const sw::ProfileParams profile = profileFor(module_profile, usage_profile);
    p.isp = sw::IspSession::defaultConfig(profile);
    p.usage_profile = sw::IspSession::usageProfilePath(profile);
    return p;
}

// The SW ISP's messages join the SDK's own: one level (cndcam::setLogLevel),
// one callback, and a library warning on the thread that opened or grabbed
// becomes the reason in that call's Status (takeFailure()). The levels have
// the same values on both sides. Installed once, by the first adapter.
static void routeSwIspLog() {
    static std::once_flag once;
    std::call_once(once, [] {
        sw::setLogLevel(sw::LogLevel::Trace);   // cndcam's level filters.
        sw::setLogCallback([](sw::LogLevel level, const char* tag, const char* message) {
            logMessage(static_cast<LogLevel>(level), tag, message);
        });
    });
}

CnsGmslAdapter::CnsGmslAdapter(DeviceModel model) : model_(model) {
    routeSwIspLog();
    intr_.left.depth_scale = 0.001;
    intr_.right.depth_scale = 0.001;
}

CnsGmslAdapter::~CnsGmslAdapter() { close(); }

bool CnsGmslAdapter::openCapture(cv::VideoCapture& cap, const std::string& source, int width, int height) {
    if (source.empty()) return false;

    if (isIntegerString(source)) {
        // CAP_ANY selects GStreamer on Jetson, where this dual UYVY source is
        // throttled to about 10 fps. Direct V4L2 preserves the camera's 60 fps.
        cap.open(std::stoi(source), cv::CAP_V4L2);
    } else {
        cap.open(source, cv::CAP_ANY);
    }
    if (!cap.isOpened()) return false;

    if (width > 0) cap.set(cv::CAP_PROP_FRAME_WIDTH, width);
    if (height > 0) cap.set(cv::CAP_PROP_FRAME_HEIGHT, height);
    return true;
}

bool CnsGmslAdapter::open(const StereoOpenParams& params) {
    beginOperation();
    const bool ok = openImpl(params);
    last_status_ = ok ? Status::Ok() : takeFailure(StatusCode::BackendError, "open failed");
    return ok;
}

bool CnsGmslAdapter::openImpl(const StereoOpenParams& params) {
    close();
    const StereoOpenParams resolved = resolveStereoOpenParams(params);
    const auto& profile = getProductProfile(resolved.model);

    // The sensor behind the module profile (the one named, else the one
    // installed with the SW ISP). Only device sources need it -- a pair of
    // files has no sensor to configure -- and for them it is required: a
    // guessed mode table or gain unit is a camera that opens and is wrong.
    sensor_info_ = sw::SensorInfo{};
    const bool device_sources = isIntegerString(
        !resolved.left_serial.empty() ? resolved.left_serial
        : *profile.default_left_node ? std::string(profile.default_left_node) : std::string("0"));
    const sw::ProfileParams isp_profile =
        profileFor(resolved.module_profile, resolved.usage_profile, resolved.white_balance_calibration);
    {
        const sw::Status info = sw::IspSession::sensorInfo(isp_profile, sensor_info_);
        if (!info) {
            if (device_sources) {
                CNDCAM_LOG_WARN("CnsGmslAdapter", "sensor profile: " << info.message());
                return false;
            }
        } else {
            std::printf("[CnsGmslAdapter] sensor %s, lens %s\n", sensor_info_.sensor.c_str(),
                        sensor_info_.lens.c_str());
            // The bench overrides in force, so a log says what the run was.
            std::string env;
            for (char** e = environ; e && *e; ++e) {
                if (std::strncmp(*e, "CNDCAM_", 7) == 0) env += std::string(env.empty() ? "" : " ") + *e;
            }
            std::printf("[CnsGmslAdapter] environment: %s\n", env.empty() ? "no CNDCAM_* set" : env.c_str());
        }
    }
    modes_.clear();
    for (const sw::SensorMode& m : sensor_info_.modes) {
        StereoSensorMode s;
        s.index = m.index;
        s.width = m.width;
        s.height = m.height;
        s.fps = m.fps;
        s.read_x = m.read_x;
        s.read_y = m.read_y;
        modes_.push_back(s);
    }

    width_ = resolved.width;
    height_ = resolved.height;
    int open_fps = resolved.fps;
    const std::string left_source = !resolved.left_serial.empty() ? resolved.left_serial
                                  : *profile.default_left_node ? profile.default_left_node
                                                               : "0";
#if defined(__linux__)
    // Sizes, rates and mode numbers are the driver's own list, so they follow
    // the driver rather than a copy of it. The profile keeps what V4L2 does not
    // report -- the window origin, measured -- matched by size; a size it does
    // not know gets none. A node that lists no modes (no sensor_mode control)
    // keeps the profile's.
    if (device_sources) {
        const std::vector<TegraSensorModeInfo> listed = querySensorModes("/dev/video" + left_source);
        if (!listed.empty()) {
            std::vector<StereoSensorMode> modes;
            for (const TegraSensorModeInfo& d : listed) {
                StereoSensorMode m;
                for (const StereoSensorMode& p : modes_) {
                    if (p.width == d.width && p.height == d.height) { m = p; break; }
                }
                m.index = d.index;
                m.width = d.width;
                m.height = d.height;
                m.fps = d.fps;
                modes.push_back(std::move(m));
            }
            modes_ = std::move(modes);
        }
    }
#endif
    // The sensor mode decides the geometry, so the size and rate asked for
    // choose it (chooseSensorMode()). On Tegra a VIDIOC_S_FMT for any other
    // size does not fail -- the driver substitutes one and the VI, formatted
    // for a width the sensor is not sending, shears the picture -- and a
    // mode left as the last process set it opened whatever that was. Now a
    // request no mode meets fails here, and says which modes there are.
    int effective_mode = -1;
    if (device_sources && !modes_.empty()) {
        std::string error;
        if (!chooseSensorMode(params, profile, modes_, effective_mode,
                              open_fps, error)) {
            CNDCAM_LOG_WARN("CnsGmslAdapter", error);
            return false;
        }
        const StereoSensorMode& geometry = *findMode(modes_, effective_mode);
        width_ = geometry.width;
        height_ = geometry.height;
        std::printf("[CnsGmslAdapter] sensor mode %d: %dx%d @%d\n", effective_mode,
                    geometry.width, geometry.height, open_fps);
    }
    swap_lr_ = resolved.swap_lr;
    preferred_format_ = resolved.preferred_format;
    want_raw_ = resolved.isp.want_raw;
    sensor_mode_ = effective_mode;
    isp_cfg_ = resolved.isp;
    const sw::PixelFormat isp_output =
        preferred_format_ == PixelFormat::GRAY8 ? sw::PixelFormat::Gray8 : sw::PixelFormat::Bgr8;

    std::string native_error;   // why the native captures did not open, for the fallback's error
    const std::string right_source = !resolved.right_serial.empty() ? resolved.right_serial
                                   : !resolved.left_serial.empty() || !*profile.default_right_node
                                       ? left_source
                                       : profile.default_right_node;
    bool opened_native = false;
#if defined(__linux__)
    if (isIntegerString(left_source) && isIntegerString(right_source)) {
        native_left_ = std::make_unique<TegraEyeCapture>();
        native_right_ = std::make_unique<TegraEyeCapture>();
        const std::string left_path = "/dev/video" + left_source;
        const std::string right_path = "/dev/video" + right_source;
        opened_native = native_left_->open(left_path, width_, height_, open_fps,
                                           effective_mode, 2) &&
                        native_right_->open(right_path, width_, height_, open_fps,
                                            effective_mode, 2) &&
                        native_left_->start() && native_right_->start();
        if (opened_native && !geometryMatches()) opened_native = false;
        if (opened_native) {
            native_left_->setWantRaw(want_raw_);
            native_right_->setWantRaw(want_raw_);
            // Before the eye threads start: from then on the captures'
            // schedules are written by the loops and read by the ISP.
            const int isp_latency = ispApplyLatencyFrames(sensor_info_.isp_apply_latency_frames);
            native_left_->setSensorApplyLatency(isp_latency);
            native_right_->setSensorApplyLatency(isp_latency);
            // Manual gain values an earlier session left under autogain
            // (see resetManualGain()); a sensor still in manual mode is
            // the exposure loop's to bring back, or someone's on purpose.
            for (TegraEyeCapture* eye : {native_left_.get(), native_right_.get()}) {
                int autogain = 0;
                if (eye->sensorSubdevControl(V4L2_CID_AUTOGAIN, autogain) && autogain != 0 &&
                    !resetManualGain(*eye)) {
                    CNDCAM_LOGF(::cndcam::LogLevel::Warn, "CnsGmslAdapter", "could not reset the manual gain"
                                         " controls to x1\n");
                }
            }
            std::printf("[CnsGmslAdapter] ISP follows sensor writes %d frame(s) late%s\n",
                        isp_latency, isp_latency < 0 ? " (off: G_CTRL)" : "");
            // The mode the driver settled on: a caller that named one still
            // gets it back from here, which also catches a driver that
            // quietly declined the request. The ISP's shading and per-mode
            // tuning follow it.
            int mode = effective_mode;
            if (!native_left_->sensorMode(mode)) mode = effective_mode;
            sensor_mode_ = mode;
            // Raw Bayer goes through the Nexell SW ISP, whose loops drive
            // the sensors through this source; YUV is converted on the CPU.
            if (native_left_->isRaw() && native_right_->isRaw()) {
                sw::RawParams rp;
                rp.eyes = sw::Eyes::Stereo;
                rp.width = native_left_->width();
                rp.height = native_left_->height();
                rp.pattern = native_left_->pattern();
                rp.bits = native_left_->bits();
                rp.output = isp_output;
                rp.sensor_mode = mode;
                rp.sensors = &bridge_;
                rp.profile = isp_profile;
                rp.isp = resolved.isp;
                sw::Status isp_status;
                session_ = sw::IspSession::openRaw(rp, isp_status);
                if (!session_) {
                    CNDCAM_LOG_WARN("CnsGmslAdapter", "SW ISP: " << isp_status.toString());
                    opened_native = false;
                } else {
                    session_->setHostOutput(host_frames_);
                    isp_cfg_ = session_->config();
                }
            }
        }
        if (opened_native) {
            const double left_fps = native_left_->actualFps();
            const double right_fps = native_right_->actualFps();
            if (left_fps > 0.0 && right_fps > 0.0) {
                capture_fps_ = std::min(left_fps, right_fps);
            }
        }
        if (!opened_native) {
            native_error = "native V4L2: left " +
                           (native_left_->lastError().empty() ? std::string("ok") : native_left_->lastError()) +
                           ", right " +
                           (native_right_->lastError().empty() ? std::string("ok") : native_right_->lastError());
            CNDCAM_LOG_WARN("CnsGmslAdapter", native_error << "; falling back to OpenCV V4L2");
            session_.reset();
            native_left_.reset();
            native_right_.reset();
        }
    }
#endif
    native_capture_ = opened_native;
    if (!native_capture_) {
        // The reason open() returns (takeFailure() takes the last warning):
        // which eye, whether its node exists at all, and what the native
        // path said before this fallback was tried.
        const auto openFailed = [&](const char* eye, const std::string& source) {
            std::string why = std::string("could not open the ") + eye + " camera ";
            if (isIntegerString(source)) {
                const std::string node = "/dev/video" + source;
                struct stat st {};
                why += node;
                if (::stat(node.c_str(), &st) != 0) {
                    why += ": no such device node (is the camera driver loaded?)";
                } else if (!native_error.empty()) {
                    why += ": " + native_error;
                } else {
                    why += " (OpenCV V4L2)";
                }
            } else {
                why += "source " + source;
            }
            CNDCAM_LOG_WARN("CnsGmslAdapter", why);
        };
        if (!openCapture(left_cap_, left_source, width_, height_)) {
            openFailed("left", left_source);
            close();
            return false;
        }
        if (!openCapture(right_cap_, right_source, width_, height_)) {
            openFailed("right", right_source);
            close();
            return false;
        }
        // The driver clamps the requested rate; pair matching needs the real
        // one, not what we asked for.
        const double cv_fps = left_cap_.get(cv::CAP_PROP_FPS);
        if (cv_fps > 0.1) capture_fps_ = cv_fps;
    }

    intr_.left.width = width_;
    intr_.left.height = height_;
    // A guess from the frame geometry, not a measurement: this source carries no
    // calibration of its own. It is marked as such so a consumer can tell it from
    // a model that was actually measured. A caller with a real calibration passes
    // it to the rectifier and the depth backend; it does not reach here.
    intr_.left.fx = static_cast<double>(width_) * 0.8;
    intr_.left.fy = intr_.left.fx;
    intr_.left.cx = width_ / 2.0 - 0.5;
    intr_.left.cy = height_ / 2.0 - 0.5;
    intr_.left.calibration_source = CalibrationSource::Estimated;
    intr_.right = intr_.left;
    intr_.baseline_m = profile.baseline_m;
    intr_.calibration_source = CalibrationSource::Estimated;
    seq_ = 0;

    // Whether this device selects its geometry by control rather than by
    // S_FMT, and how many modes it defines. Only the native path can tell.
#if defined(__linux__)
    if (native_left_) {
        native_left_->sensorModeRange(sensor_mode_min_, sensor_mode_max_);
        // Prefer what the driver reports over what was asked for. The mode is
        // sticky across processes, so opening without naming one still lands
        // in whatever mode was left set.
        native_left_->sensorMode(sensor_mode_);
        // A CS board's temperature sensor hangs off one of the two nodes, an
        // ES board's off neither: find out once, here, rather than per read.
        board_temp_sensor_ = native_left_->hasBoardTemperature()                         ? 0
                           : native_right_ && native_right_->hasBoardTemperature() ? 1
                                                                                   : -1;
    }
#endif

    // Drain-to-newest applies to both layouts. Without it a consumer slower
    // than the camera reads the oldest queued buffer every time, so the frame
    // it gets is stale by however far behind it has fallen. Only live camera
    // indices qualify: draining a file source would skip frames rather than
    // avoid staleness.
    const bool live_source = isIntegerString(left_source) && isIntegerString(right_source);
    async_capture_ = native_capture_ || live_source;
    if (async_capture_) {
        capture_failed_ = false;
        stream_failure_ = Status::Ok();
        captured_seq_ = 0;
        consumed_seq_ = 0;
        capture_running_ = true;
#if defined(__linux__)
        // One thread per eye, then the pairing and the ISP.
        if (native_capture_ && native_right_) {
            held_seq_[0] = held_seq_[1] = 0;
            held_failed_[0] = held_failed_[1] = false;
            held_[0] = TegraV4l2Held{};
            held_[1] = TegraV4l2Held{};
            isp_pair_ready_ = false;
            isp_stop_ = false;
            isp_pair_dropped_ = 0;
            for (int eye = 0; eye < 2; ++eye) {
                dequeue_threads_[eye] = std::thread(&CnsGmslAdapter::captureDequeueLoop, this, eye);
            }
            pairing_thread_ = std::thread(&CnsGmslAdapter::pairingLoop, this);
            isp_thread_ = std::thread(&CnsGmslAdapter::ispLoop, this);
        } else {
            capture_thread_ = std::thread(&CnsGmslAdapter::captureLoop, this);
        }
#else
        capture_thread_ = std::thread(&CnsGmslAdapter::captureLoop, this);
#endif
    }

    std::cout << "[CnsGmslAdapter] opened dual-source stereo input at " << width_ << "x" << height_
              << " sensor_mode=" << sensor_mode_
              << " capture=" << (native_capture_ ? "native-v4l2-timestamp"
                                  : async_capture_ ? "async-v4l2" : "sync")
              << " isp=" << (session_ ? "nexell-swisp" : "none")
              << " format="
              << ((native_capture_ && preferred_format_ == PixelFormat::GRAY8) ? "gray8"
                                                                               : "bgr8")
              << " fps=" << capture_fps_
              << " calibration=" << toString(intr_.calibration_source)
              << std::endl;
    return true;
}

std::vector<StereoSensorMode> CnsGmslAdapter::sensorModes() const {
    // The modes open() chose from: sizes and rates as the driver lists them,
    // window origins as measured (the module profile). No control means no
    // modes: a UVC camera takes its resolution straight from VIDIOC_S_FMT and
    // must not be offered this list.
    if (sensor_mode_max_ < sensor_mode_min_) return {};
    std::vector<StereoSensorMode> modes;
    for (const auto& m : modes_) {
        if (m.index < sensor_mode_min_ || m.index > sensor_mode_max_) continue;
        modes.push_back(m);
    }
    return modes;
}

std::vector<MemoryItem> CnsGmslAdapter::memoryUsage() const {
    std::vector<MemoryItem> out;
#if defined(__linux__)
    // Per eye, named for the eye it serves rather than the device node, which
    // swap_lr_ may have crossed.
    const auto take = [&](const TegraEyeCapture* dev, const char* eye) {
        if (!dev) return;
        for (MemoryItem& item : dev->memoryUsage()) {
            item.name = std::string(eye) + " " + item.name;
            out.push_back(std::move(item));
        }
    };
    take(native_left_.get(), swap_lr_ ? "right" : "left");
    take(native_right_.get(), swap_lr_ ? "left" : "right");
#endif
    if (session_) {
        for (const sw::MemoryItem& m : session_->memoryUsage())
            out.push_back(MemoryItem{m.name, m.bytes, m.count, m.host});
    }
    return out;
}

bool CnsGmslAdapter::streamInfo(StereoStreamInfo& info) const {
#if defined(__linux__)
    if (!native_left_ || native_left_->width() <= 0) return false;
    info.width = native_left_->width();
    info.height = native_left_->height();
    info.pixel_format = native_left_->pixelFormatName();
    return true;
#else
    (void)info;
    return false;
#endif
}

// --- IStereoIspControl ------------------------------------------------------

bool CnsGmslAdapter::hasIspControl() const {
#if defined(__linux__)
    return session_ && native_left_ && native_right_;
#else
    return false;
#endif
}

IspConfig CnsGmslAdapter::ispConfig() const { return session_ ? session_->config() : isp_cfg_; }

IspApplyResult CnsGmslAdapter::setIspConfig(const IspConfig& config) {
    IspApplyResult result;
    if (!hasIspControl() || !capture_running_.load()) {
        result.adjusted.push_back({"", "the source is not streaming from its native captures"});
        return result;
    }
    result = session_->setConfig(config);
    // The mosaic is copied by the captures, so its switch is theirs.
    if (config.want_raw != want_raw_.load()) setWantRaw(config.want_raw);
    return result;
}

void CnsGmslAdapter::setHostFrames(bool on) {
    host_frames_ = on;
    // Kept for the next open(): a reopen builds a new session, and the
    // consumer that asked for this has not changed.
    if (session_) session_->setHostOutput(on);
}

void CnsGmslAdapter::setWantRaw(bool on) {
    want_raw_ = on;
    isp_cfg_.want_raw = on;
#if defined(__linux__)
    // Takes effect on the NEXT grab: the mosaic is copied out of the V4L2
    // mapping as each frame is prepared, so a pair already handed over cannot
    // gain one afterwards. Unlike host frames, this does NOT survive a reopen:
    // open() takes IspConfig::want_raw instead.
    if (native_left_) native_left_->setWantRaw(on);
    if (native_right_) native_right_->setWantRaw(on);
#endif
}

// --- IStereoBoardTemperature ------------------------------------------------

Result<double> CnsGmslAdapter::boardTemperature() {
#if defined(__linux__)
    const int sensor = board_temp_sensor_.load();
    const TegraEyeCapture* eye = sensor >= 0 ? sensorCapture(sensor) : nullptr;
    if (!eye) {
        return Result<double>(StatusCode::NotSupported,
                           "board temperature: the camera board has no sensor, or the camera is closed");
    }
    int millicelsius = 0;
    const int err = eye->boardTemperature(millicelsius);
    switch (err) {
    case 0:
        // The driver's unit is the milli-degree.
        return millicelsius / 1000.0;
    case EINVAL:
        return Result<double>(StatusCode::NotSupported, "board temperature: no such control", err);
    case ENODEV:
        return Result<double>(StatusCode::Disconnected,
                           "board temperature: the camera link is down or the driver is going", err);
    case EIO:
        return Result<double>(StatusCode::IoError, "board temperature: the sensor did not answer", err);
    case ERANGE:
        return Result<double>(StatusCode::BackendError,
                           "board temperature: the sensor read outside -55 to 125 C", err);
    default:
        return Result<double>(StatusCode::BackendError,
                           std::string("board temperature: ") + std::strerror(err), err);
    }
#else
    return Result<double>(StatusCode::NotSupported, "board temperature: native V4L2 capture only");
#endif
}

// --- IStereoSensorControl ---------------------------------------------------
//
// The driver's own units: exposure in microseconds, gain in its gain
// control's (sensor_info_.gain_factor per x1).
#if defined(__linux__)
bool CnsGmslAdapter::getLeftExposure(int& value) {
    return native_left_ && native_left_->sensorControl(TegraEyeCapture::SensorControl::ExposureUs, value);
}
bool CnsGmslAdapter::getRightExposure(int& value) {
    return native_right_ && native_right_->sensorControl(TegraEyeCapture::SensorControl::ExposureUs, value);
}
bool CnsGmslAdapter::getLeftGain(int& value) {
    return native_left_ && native_left_->sensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
bool CnsGmslAdapter::getRightGain(int& value) {
    return native_right_ && native_right_->sensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
bool CnsGmslAdapter::getExposureRange(ControlRange& range) {
    return native_left_ &&
           native_left_->sensorControlRange(TegraEyeCapture::SensorControl::ExposureUs, range);
}
bool CnsGmslAdapter::getGainRange(ControlRange& range) {
    return native_left_ && native_left_->sensorControlRange(TegraEyeCapture::SensorControl::Gain, range);
}
void CnsGmslAdapter::setLeftExposure(int value) {
    if (native_left_) native_left_->setSensorControl(TegraEyeCapture::SensorControl::ExposureUs, value);
}
void CnsGmslAdapter::setRightExposure(int value) {
    if (native_right_) native_right_->setSensorControl(TegraEyeCapture::SensorControl::ExposureUs, value);
}
void CnsGmslAdapter::setLeftGain(int value) {
    if (native_left_) native_left_->setSensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
void CnsGmslAdapter::setRightGain(int value) {
    if (native_right_) native_right_->setSensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
#else
bool CnsGmslAdapter::getLeftExposure(int&) { return false; }
bool CnsGmslAdapter::getRightExposure(int&) { return false; }
bool CnsGmslAdapter::getLeftGain(int&) { return false; }
bool CnsGmslAdapter::getRightGain(int&) { return false; }
bool CnsGmslAdapter::getExposureRange(ControlRange&) { return false; }
bool CnsGmslAdapter::getGainRange(ControlRange&) { return false; }
void CnsGmslAdapter::setLeftExposure(int) {}
void CnsGmslAdapter::setRightExposure(int) {}
void CnsGmslAdapter::setLeftGain(int) {}
void CnsGmslAdapter::setRightGain(int) {}
#endif

// The loops' switches are the ISP config's (IspConfig::ae/awb.enabled), applied
// by the session between frames. Declined -- false -- where there is no
// session's loop to switch.
bool CnsGmslAdapter::getAutoExposure(bool& on) {
    if (!hasIspControl()) return false;
    on = session_->config().ae.enabled;
    return true;
}
void CnsGmslAdapter::setAutoExposure(bool on) {
    if (!hasIspControl()) return;
    IspConfig c = session_->config();
    c.ae.enabled = on;
    session_->setConfig(c);
}
bool CnsGmslAdapter::getAutoWhiteBalance(bool& on) {
    if (!hasIspControl()) return false;
    on = session_->config().awb.enabled;
    return true;
}
void CnsGmslAdapter::setAutoWhiteBalance(bool on) {
    if (!hasIspControl()) return;
    IspConfig c = session_->config();
    c.awb.enabled = on;
    session_->setConfig(c);
}

// --- SensorBridge: the session's loops on the captures ----------------------
#if defined(__linux__)
bool CnsGmslAdapter::SensorBridge::exposureRange(int s, int& min_us, int& max_us) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    ControlRange r;
    if (!dev || !dev->sensorControlRange(TegraEyeCapture::SensorControl::ExposureUs, r)) return false;
    min_us = static_cast<int>(r.min);
    max_us = static_cast<int>(r.max);
    return true;
}
bool CnsGmslAdapter::SensorBridge::gainRange(int s, int& min, int& max) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    ControlRange r;
    if (!dev || !dev->sensorControlRange(TegraEyeCapture::SensorControl::Gain, r)) return false;
    min = static_cast<int>(r.min);
    max = static_cast<int>(r.max);
    return true;
}
bool CnsGmslAdapter::SensorBridge::exposure(int s, int& us) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->sensorControl(TegraEyeCapture::SensorControl::ExposureUs, us);
}
bool CnsGmslAdapter::SensorBridge::gain(int s, int& value) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->sensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
bool CnsGmslAdapter::SensorBridge::balance(int s, int& red, int& blue) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->sensorBalance(red, blue);
}
bool CnsGmslAdapter::SensorBridge::setExposure(int s, int us) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->setSensorControl(TegraEyeCapture::SensorControl::ExposureUs, us);
}
bool CnsGmslAdapter::SensorBridge::setGain(int s, int value) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->setSensorControl(TegraEyeCapture::SensorControl::Gain, value);
}
bool CnsGmslAdapter::SensorBridge::setBalance(int s, int red, int blue) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    return dev && dev->setSensorBalance(red, blue);
}
// The gain the loop writes is tegracam's combined "gain", which the driver
// only splits into analogue and digital while the subdev's autogain is on.
// With it off -- as wb3lu and the colour calibration scripts leave it, to
// hold the two registers still -- every gain write is accepted and ignored:
// MEASURED 2026-10-07, the loop walked gain from x5.4 to x1.0 while the
// metered scene did not move at all, then crawled for seconds. So it goes
// back on, and says so, rather than steering a dead axis.
void CnsGmslAdapter::SensorBridge::prepareGainWrites(int s) {
    TegraEyeCapture* dev = owner_.sensorCapture(s);
    int autogain = 1;
    if (dev && dev->sensorSubdevControl(V4L2_CID_AUTOGAIN, autogain) && autogain == 0) {
        CNDCAM_LOG_WARN("CnsGmslAdapter", "sensor gain was in manual mode, where the exposure"
                     " loop's gain writes do nothing; switching it back to auto");
        owner_.leaveManualGain(*dev);
    }
}
#else
bool CnsGmslAdapter::SensorBridge::exposureRange(int, int&, int&) { return false; }
bool CnsGmslAdapter::SensorBridge::gainRange(int, int&, int&) { return false; }
bool CnsGmslAdapter::SensorBridge::exposure(int, int&) { return false; }
bool CnsGmslAdapter::SensorBridge::gain(int, int&) { return false; }
bool CnsGmslAdapter::SensorBridge::balance(int, int&, int&) { return false; }
bool CnsGmslAdapter::SensorBridge::setExposure(int, int) { return false; }
bool CnsGmslAdapter::SensorBridge::setGain(int, int) { return false; }
bool CnsGmslAdapter::SensorBridge::setBalance(int, int, int) { return false; }
void CnsGmslAdapter::SensorBridge::prepareGainWrites(int) {}
#endif

bool CnsGmslAdapter::geometryMatches() {
    if (!native_left_) return true;
    const int w = native_left_->width();
    const int h = native_left_->height();
    if (w <= 0 || h <= 0) return true;
    if (w == width_ && h == height_) return true;
    // Not a warning. The size above came from the sensor mode, so a different
    // one here means the VI is formatted for a geometry the sensor is not
    // sending, and every frame from now on is sheared. Streaming that looks
    // like a working camera with a strange picture, which is the hardest kind
    // of failure to attribute.
    CNDCAM_LOG_WARN("CnsGmslAdapter", "sensor mode " << sensor_mode_ << " reads out "
              << width_ << "x" << height_ << " but V4L2 negotiated " << w << "x" << h
              << "; refusing to stream a sheared frame");
    return false;
}

// Whether the session's exposure loop runs: the manual gain parts are refused
// while it does, since it writes the total.
bool CnsGmslAdapter::autoExposureOn() {
    bool on = false;
    return getAutoExposure(on) && on;
}

bool CnsGmslAdapter::hasSensorControls() const {
#if defined(__linux__)
    if (!native_left_) return false;
    ControlRange range;
    return native_left_->sensorControlRange(TegraEyeCapture::SensorControl::Gain, range);
#else
    return false;
#endif
}


// The driver takes gain two ways. With the subdev's autogain on, one total
// (the tegracam "gain", 100 per x1) that it splits itself, analogue up to x16
// and digital past it; this adapter's exposure loop drives that. With it off,
// analogue_gain and digital_gain set apart, and the total is ignored.
// MEASURED 2026-11-03, nv_s5k3lu 1.6.2, 2 ms exposure: x8 * x2 and x16 * x1
// set apart read the same brightness, and a total written with autogain off
// changed nothing. With autogain on the two manual controls keep their last
// manual values rather than the split, so the reading computes the split.
//
// Those leftover values are not inert. MEASURED 2026-11-04, nv_s5k3lu 1.6.2:
// one eye left at x4 * x2 manual and switched back to autogain jumped about
// 2x in linear light (8-bit 90 -> 125) for several frames at a time, again
// and again, with the total gain, exposure and sequence all unchanged; with
// the two set back to x1 it did not happen once. So whatever goes back to
// the total resets them first, and open() clears any a session left.
#if defined(__linux__)
using SensorControl = TegraEyeCapture::SensorControl;

TegraEyeCapture* CnsGmslAdapter::sensorCapture(int index) const {
    if (index == 0) return native_left_.get();
    if (index == 1) return native_right_.get();
    return nullptr;
}

bool CnsGmslAdapter::enterManualGain(TegraEyeCapture& dev) {
    int autogain = 0;
    if (!dev.sensorSubdevControl(V4L2_CID_AUTOGAIN, autogain)) return false;
    if (autogain == 0) return true;
    int total = 0;
    if (!dev.sensorControl(SensorControl::Gain, total) || total <= 0) return false;
    const double gain = static_cast<double>(total) / sensor_info_.gain_factor;
    const double analog = std::clamp(gain, 1.0, static_cast<double>(sensor_info_.analog_gain_max));
    const double digital = std::clamp(gain / analog, 1.0, static_cast<double>(sensor_info_.digital_gain_max));
    return dev.setSensorSubdevControl(V4L2_CID_ANALOGUE_GAIN,
                                      static_cast<int>(std::lround(analog * sensor_info_.analog_code_per_x))) &&
           dev.setSensorSubdevControl(V4L2_CID_DIGITAL_GAIN,
                                      static_cast<int>(std::lround(digital * sensor_info_.digital_code_per_x))) &&
           dev.setSensorSubdevControl(V4L2_CID_AUTOGAIN, 0);
}

bool CnsGmslAdapter::resetManualGain(TegraEyeCapture& dev) {
    const int analog_x1 = sensor_info_.analog_code_per_x;
    const int digital_x1 = sensor_info_.digital_code_per_x;
    int analog = 0, digital = 0;
    if (dev.sensorSubdevControl(V4L2_CID_ANALOGUE_GAIN, analog) && analog == analog_x1 &&
        dev.sensorSubdevControl(V4L2_CID_DIGITAL_GAIN, digital) && digital == digital_x1)
        return true;
    return dev.setSensorSubdevControl(V4L2_CID_ANALOGUE_GAIN, analog_x1) &&
           dev.setSensorSubdevControl(V4L2_CID_DIGITAL_GAIN, digital_x1);
}

// The reset goes first, while the manual controls still rule: a frame at x1
// on the switch the caller asked for, rather than values left behind that
// the driver may bring back later on its own.
bool CnsGmslAdapter::leaveManualGain(TegraEyeCapture& dev) {
    int autogain = 1;
    if (!dev.sensorSubdevControl(V4L2_CID_AUTOGAIN, autogain)) return false;
    if (autogain != 0) return true;
    return resetManualGain(dev) && dev.setSensorSubdevControl(V4L2_CID_AUTOGAIN, 1);
}

int CnsGmslAdapter::sensorCount() {
    if (!hasSensorControls()) return 0;
    return native_right_ ? 2 : 1;
}

bool CnsGmslAdapter::readSensorExposure(int index, SensorExposure& out) {
    TegraEyeCapture* dev = sensorCapture(index);
    int exposure_us = 0, autogain = 1;
    if (!dev || !dev->sensorControl(SensorControl::ExposureUs, exposure_us)) return false;
    dev->sensorSubdevControl(V4L2_CID_AUTOGAIN, autogain);
    if (autogain != 0) {
        int total = 0;
        if (!dev->sensorControl(SensorControl::Gain, total) || total <= 0) return false;
        const double gain = static_cast<double>(total) / sensor_info_.gain_factor;
        out.analog_gain = std::min(gain, static_cast<double>(sensor_info_.analog_gain_max));
        out.digital_gain = gain / out.analog_gain;
    } else {
        int analog = 0, digital = 0;
        if (!dev->sensorSubdevControl(V4L2_CID_ANALOGUE_GAIN, analog) ||
            !dev->sensorSubdevControl(V4L2_CID_DIGITAL_GAIN, digital))
            return false;
        out.analog_gain = static_cast<double>(analog) / sensor_info_.analog_code_per_x;
        out.digital_gain = static_cast<double>(digital) / sensor_info_.digital_code_per_x;
    }
    out.exposure_ms = exposure_us / 1000.0;
    return true;
}



bool CnsGmslAdapter::getSensorGainRange(int index, double& min, double& max) {
    TegraEyeCapture* dev = sensorCapture(index);
    ControlRange range;
    if (!dev || !dev->sensorControlRange(SensorControl::Gain, range)) return false;
    min = range.min / sensor_info_.gain_factor;
    max = range.max / sensor_info_.gain_factor;
    return true;
}

// Back to the total, which needs autogain on: the same switch the exposure
// loop makes when it starts.
bool CnsGmslAdapter::setSensorGain(int index, double gain) {
    TegraEyeCapture* dev = sensorCapture(index);
    if (!dev) return false;
    if (!leaveManualGain(*dev)) return false;
    return dev->setSensorControl(SensorControl::Gain,
                                 static_cast<int>(std::lround(gain * sensor_info_.gain_factor)));
}

bool CnsGmslAdapter::getAnalogGainRange(int index, double& min, double& max) {
    if (!sensorCapture(index)) return false;
    min = 1.0;
    max = sensor_info_.analog_gain_max;
    return true;
}

// The parts set apart turn autogain off, which the exposure loop's total
// cannot reach, so they are refused while it runs.
bool CnsGmslAdapter::setAnalogGain(int index, double gain) {
    TegraEyeCapture* dev = sensorCapture(index);
    if (!dev || autoExposureOn() || !enterManualGain(*dev)) return false;
    const double x = std::clamp(gain, 1.0, static_cast<double>(sensor_info_.analog_gain_max));
    return dev->setSensorSubdevControl(V4L2_CID_ANALOGUE_GAIN,
                                       static_cast<int>(std::lround(x * sensor_info_.analog_code_per_x)));
}

bool CnsGmslAdapter::getDigitalGainRange(int index, double& min, double& max) {
    if (!sensorCapture(index)) return false;
    min = 1.0;
    max = static_cast<double>(sensor_info_.digital_gain_max);
    return true;
}

bool CnsGmslAdapter::setDigitalGain(int index, double gain) {
    TegraEyeCapture* dev = sensorCapture(index);
    if (!dev || autoExposureOn() || !enterManualGain(*dev)) return false;
    const double x = std::clamp(gain, 1.0, static_cast<double>(sensor_info_.digital_gain_max));
    return dev->setSensorSubdevControl(V4L2_CID_DIGITAL_GAIN,
                                       static_cast<int>(std::lround(x * sensor_info_.digital_code_per_x)));
}
#else
int CnsGmslAdapter::sensorCount() { return 0; }
bool CnsGmslAdapter::readSensorExposure(int, SensorExposure&) { return false; }
bool CnsGmslAdapter::getSensorGainRange(int, double&, double&) { return false; }
bool CnsGmslAdapter::setSensorGain(int, double) { return false; }
bool CnsGmslAdapter::getAnalogGainRange(int, double&, double&) { return false; }
bool CnsGmslAdapter::setAnalogGain(int, double) { return false; }
bool CnsGmslAdapter::getDigitalGainRange(int, double&, double&) { return false; }
bool CnsGmslAdapter::setDigitalGain(int, double) { return false; }
#endif

void CnsGmslAdapter::close() {
    capture_running_ = false;
    capture_cv_.notify_all();
#if defined(__linux__)
    // Downstream first, because each stage waits on the one before it and a
    // predicate that does not also test capture_running_ would never fire.
    // The dequeue threads can be sitting in poll() for as long as the timeout,
    // so they are joined first and everything after them drains.
    held_cv_.notify_all();
    for (std::thread& eye : dequeue_threads_) {
        if (eye.joinable()) eye.join();
    }
    {
        std::lock_guard<std::mutex> lock(isp_mutex_);
        isp_stop_ = true;
    }
    isp_cv_.notify_all();
    if (pairing_thread_.joinable()) pairing_thread_.join();
    if (isp_thread_.joinable()) isp_thread_.join();
    // Whatever the stages were still holding goes back, or the buffers are
    // lost for the next open().
    releaseHeldBuffers();
#endif
    if (capture_thread_.joinable()) capture_thread_.join();
    // After the threads have stopped, and before the captures: the session's
    // loops write the sensors through them.
    session_.reset();
    if (left_cap_.isOpened()) left_cap_.release();
    if (right_cap_.isOpened()) right_cap_.release();
    board_temp_sensor_ = -1;
#if defined(__linux__)
    native_left_.reset();
    native_right_.reset();
#endif
    swap_lr_ = false;
    want_raw_ = false;
    latest_raw_left_.release();
    latest_raw_right_.release();
    latest_raw_left_format_ = PixelFormat::Unknown;
    latest_raw_right_format_ = PixelFormat::Unknown;
    sensor_mode_min_ = 0;
    sensor_mode_max_ = -1;
    async_capture_ = false;
    native_capture_ = false;
    latest_left_.release();
    latest_right_.release();
    latest_holder_.reset();
    latest_cuda_left_ = nullptr;
    latest_cuda_right_ = nullptr;
    latest_cuda_pitch_ = 0;
    latest_capture_meta_ = StereoCaptureMeta{};
}

bool CnsGmslAdapter::isOpen() const {
#if defined(__linux__)
    if (native_capture_) {
        return native_left_ && native_right_ && native_left_->isOpen() &&
               native_right_->isOpen();
    }
#endif
    return left_cap_.isOpened() && right_cap_.isOpened();
}

#if defined(__linux__)
void CnsGmslAdapter::releaseHeldBuffers() {
    if (!native_left_ || !native_right_) return;
    TegraEyeCapture* eyes[2] = {native_left_.get(), native_right_.get()};
    {
        std::lock_guard<std::mutex> lock(held_mutex_);
        for (int eye = 0; eye < 2; ++eye) eyes[eye]->release(held_[eye]);
    }
    std::lock_guard<std::mutex> lock(isp_mutex_);
    for (int eye = 0; eye < 2; ++eye) eyes[eye]->release(isp_pair_[eye]);
    isp_pair_ready_ = false;
}

// Stage 1 -- the wait on the device, and nothing else.
//
// What it publishes is a held buffer, so the pixels stay where the VI wrote
// them and the pairing decides on the timestamp alone. Overwriting the slot
// releases what was in it: that frame is dropped before it has cost a
// conversion, which is the whole point of pairing ahead of the ISP.
void CnsGmslAdapter::captureDequeueLoop(int eye) {
    TegraEyeCapture& device = eye == 0 ? *native_left_ : *native_right_;
    const char* name = eye == 0 ? "left" : "right";

    while (capture_running_) {
        // Every buffer this device may have out can legitimately be downstream
        // at once: one waiting to be paired, one the pairing stage has taken,
        // one the ISP is converting. dequeue() refuses rather than starve the
        // driver, and that refusal is an ordinary busy moment -- the ISP hands
        // one back as soon as it finishes the pair it is on. Treating it as a
        // capture failure is what stopped the camera for good: the thread
        // returned, and nothing ever dequeued again.
        //
        // So wait for a slot instead, and only give up if none comes back at
        // all, which is a downstream that has actually stopped.
        const uint64_t busy_deadline = steadyNowNs() + kHeldBusyLimitNs;
        while (capture_running_ && device.held() >= device.maxHeld()) {
            if (steadyNowNs() > busy_deadline) {
                CNDCAM_LOG_WARN("CnsGmslAdapter", name
                          << " capture stalled: every buffer has been held "
                             "downstream for "
                          << (kHeldBusyLimitNs / 1000000) << " ms");
                std::lock_guard<std::mutex> lock(held_mutex_);
                held_failed_[eye] = true;
                held_cv_.notify_all();
                return;
            }
            std::this_thread::sleep_for(std::chrono::microseconds(200));
        }
        if (!capture_running_) break;

        TegraV4l2Held fresh;
        if (!device.dequeue(fresh, 2500)) {
            // Lost the race: a slot was free a moment ago and something
            // downstream took it. Go round rather than treat it as a failure.
            if (capture_running_ && device.held() >= device.maxHeld()) continue;
            CNDCAM_LOG_WARN("CnsGmslAdapter", name << " capture failed: "
                      << device.lastError());
            std::lock_guard<std::mutex> lock(held_mutex_);
            held_failed_[eye] = true;
            held_cv_.notify_all();
            return;
        }
        {
            std::lock_guard<std::mutex> lock(held_mutex_);
            // The one already there never reached the ISP, so it goes straight
            // back to the driver rather than being left for the next open().
            device.release(held_[eye]);
            held_[eye] = fresh;
            ++held_seq_[eye];
        }
        held_cv_.notify_all();
    }
    std::lock_guard<std::mutex> lock(held_mutex_);
    device.release(held_[eye]);
    held_cv_.notify_all();
}

// Stage 2 -- match the two eyes on timestamp, and hand the ISP a pair.
//
// The two eyes expose together -- they are frame synced in hardware,
// microseconds apart -- but their threads publish independently, and one can
// land a frame ahead of the other when its buffer reaches V4L2 first. Pairing
// whatever each thread happens to hold gave a pair a whole frame apart
// (measured at 33.33 ms, stable for a whole run, because the phase between
// capture and VI holds).
//
// So when the two disagree, wait once for the older eye's next frame. Its
// partner is exposed already and microseconds behind, so this is a short wait,
// and it is taken only if it closes the gap. The cap is what matters: an
// uncapped version of this starved the stream outright when a pair really did
// sit half a frame apart, dropping left, then right, then left again and
// publishing nothing. Capped, the worst case is publishing the mismatched pair
// with pair_delta_ns saying so.
void CnsGmslAdapter::pairingLoop() {
    TegraEyeCapture* eyes[2] = {native_left_.get(), native_right_.get()};
    const double capture_fps = capture_fps_ > 0.0 ? capture_fps_ : 30.0;
    const uint64_t frame_period_ns = static_cast<uint64_t>(1000000000.0 / capture_fps);
    const uint64_t pairing_limit_ns = frame_period_ns / 2;
    const auto gap = [](uint64_t a, uint64_t b) { return a > b ? a - b : b - a; };

    uint64_t consumed[2] = {0, 0};

    while (capture_running_) {
        TegraV4l2Held pair[2];
        {
            std::unique_lock<std::mutex> lock(held_mutex_);
            held_cv_.wait(lock, [&] {
                return !capture_running_ || held_failed_[0] || held_failed_[1] ||
                       (held_seq_[0] > consumed[0] && held_seq_[1] > consumed[1]);
            });
            if (!capture_running_ || held_failed_[0] || held_failed_[1]) break;
            for (int eye = 0; eye < 2; ++eye) {
                pair[eye] = held_[eye];
                held_[eye] = TegraV4l2Held{};   // Taken, not released.
                consumed[eye] = held_seq_[eye];
            }
            // Only when both timestamps are usable: they are on the VI's own
            // clock rather than CLOCK_MONOTONIC, but it is one clock for both
            // nodes, so comparing the two is valid.
            const uint64_t apart = gap(pair[0].timestamp_ns, pair[1].timestamp_ns);
            if (pair[0].monotonic_timestamp && pair[1].monotonic_timestamp &&
                apart > pairing_limit_ns) {
                const int older = pair[0].timestamp_ns < pair[1].timestamp_ns ? 0 : 1;
                held_cv_.wait_for(lock, std::chrono::nanoseconds(frame_period_ns), [&] {
                    return !capture_running_ || held_failed_[older] ||
                           held_seq_[older] > consumed[older];
                });
                if (capture_running_ && !held_failed_[older] &&
                    held_seq_[older] > consumed[older] &&
                    gap(held_[older].timestamp_ns, pair[1 - older].timestamp_ns) < apart) {
                    eyes[older]->release(pair[older]);   // The one being replaced.
                    pair[older] = held_[older];
                    held_[older] = TegraV4l2Held{};
                    consumed[older] = held_seq_[older];
                }
            }
        }

        // Hand it over, or drop it. Dropping here is the cheap one -- the pair
        // has not been converted -- and it is what keeps latency independent
        // of how slow the ISP and everything after it are.
        bool handed = false;
        int dropped_now = 0;
        {
            std::lock_guard<std::mutex> lock(isp_mutex_);
            if (!isp_pair_ready_) {
                isp_pair_[0] = pair[0];
                isp_pair_[1] = pair[1];
                isp_pair_dropped_ += 0;
                isp_pair_ready_ = true;
                handed = true;
            } else {
                // The ISP is still on the last one. Count this pair as dropped
                // so the exposure loop knows how many frames the sensor has
                // put out since it last metered.
                ++isp_pair_dropped_;
                dropped_now = isp_pair_dropped_;
            }
        }
        if (handed) {
            isp_cv_.notify_one();
        } else {
            (void)dropped_now;
            for (int eye = 0; eye < 2; ++eye) eyes[eye]->release(pair[eye]);
        }
    }

    for (int eye = 0; eye < 2; ++eye) {
        std::lock_guard<std::mutex> lock(held_mutex_);
        eyes[eye]->release(held_[eye]);
    }
    {
        std::lock_guard<std::mutex> lock(isp_mutex_);
        isp_stop_ = true;
    }
    isp_cv_.notify_all();
    std::lock_guard<std::mutex> lock(capture_mutex_);
    capture_failed_ = true;
    capture_cv_.notify_all();
}

// Stage 3 -- the matched pair through the Nexell SW ISP, and publish.
//
// Both eyes go to the session together: the pair arrives matched, and keeping
// it together means nothing has to be joined again afterwards -- the
// statistics reach the exposure loop already paired, and so does the picture.
// The session's loops run on a thread of their own, so the sensor writes do
// not hold up a frame.
void CnsGmslAdapter::ispLoop() {
    TegraEyeCapture* eyes[2] = {native_left_.get(), native_right_.get()};
    bool warned_unpaired = false;
    int unpaired_streak = 0;
    int sync_frames = 0;
    const double capture_fps = capture_fps_ > 0.0 ? capture_fps_ : 30.0;
    const uint64_t pairing_limit_ns =
        static_cast<uint64_t>(1000000000.0 / capture_fps) / 2;
    const auto gap = [](uint64_t a, uint64_t b) { return a > b ? a - b : b - a; };

    while (capture_running_) {
        TegraV4l2Held pair[2];
        int pairs_dropped = 0;
        {
            std::unique_lock<std::mutex> lock(isp_mutex_);
            isp_cv_.wait(lock, [&] {
                return !capture_running_ || isp_stop_ || isp_pair_ready_;
            });
            if (!capture_running_ || (isp_stop_ && !isp_pair_ready_)) break;
            pair[0] = isp_pair_[0];
            pair[1] = isp_pair_[1];
            isp_pair_[0] = TegraV4l2Held{};
            isp_pair_[1] = TegraV4l2Held{};
            isp_pair_ready_ = false;
            pairs_dropped = isp_pair_dropped_;
            isp_pair_dropped_ = 0;
        }

        TegraEyeInput in[2];
        bool ok = eyes[0]->prepare(pair[0], in[0]) && eyes[1]->prepare(pair[1], in[1]);
        cv::Mat picture[2];
        const void* cuda[2] = {nullptr, nullptr};
        size_t cuda_pitch = 0;
        uint64_t uploaded[2] = {0, 0}, processed[2] = {0, 0}, downloaded[2] = {0, 0};
        std::shared_ptr<const void> holder;
        sw::Frame isp_frame;
        if (ok && session_) {
            // The frames the pairing dropped are counted in, because a control
            // loop waiting for a write to reach the sensor has to know how many
            // frames the sensor has put out since.
            sw::RawFrame rf;
            for (int eye = 0; eye < 2; ++eye) {
                rf.raw[eye] = in[eye].raw;
                rf.sensor[eye] = in[eye].sensor;
            }
            rf.frames_elapsed = 1 + pairs_dropped + std::max(in[0].dropped, in[1].dropped);
            rf.timestamp_ns = in[0].timestamp_ns;
            const sw::Status isp_status = session_->process(rf, isp_frame);
            ok = isp_status.ok();
            if (!ok) {
                // Kept for grab(), whose thread did not see this one fail.
                CNDCAM_LOG_WARN("CnsGmslAdapter", "SW ISP: " << isp_status.toString());
                std::lock_guard<std::mutex> lock(capture_mutex_);
                stream_failure_ = Status::Error(static_cast<StatusCode>(isp_status.code()),
                                                "SW ISP: " + isp_status.message());
            }
            for (int eye = 0; ok && eye < 2; ++eye) {
                const sw::Buffer& host = isp_frame.host_image[eye];
                if (!host.empty()) {
                    picture[eye] = cv::Mat(host.height, host.width,
                                           preferred_format_ == PixelFormat::GRAY8 ? CV_8UC1 : CV_8UC3,
                                           const_cast<void*>(host.host), host.pitch);
                }
                cuda[eye] = isp_frame.image[eye].native;
                cuda_pitch = isp_frame.image[eye].pitch;
                uploaded[eye] = isp_frame.timing[eye].uploaded_ns;
                processed[eye] = isp_frame.timing[eye].processed_ns;
                downloaded[eye] = isp_frame.timing[eye].downloaded_ns;
            }
            holder = isp_frame.holder;
        } else if (ok) {
            // YUV: converted on the CPU, with nothing to upload.
            for (int eye = 0; ok && eye < 2; ++eye) {
                ok = eyes[eye]->convertYuv(pair[eye], preferred_format_, picture[eye]);
                uploaded[eye] = in[eye].dequeued_ns;
                processed[eye] = downloaded[eye] = steadyNowNs();
            }
        }
        // The ISP has read the dma_bufs, so the driver may have them back. Not
        // one line earlier: requeuing while CUDA is still reading lets the VI
        // write the next frame into the memory being converted.
        for (int eye = 0; eye < 2; ++eye) eyes[eye]->release(pair[eye]);
        if (!ok) break;

        const uint64_t delta_ns = gap(in[0].timestamp_ns, in[1].timestamp_ns);
        // Said once, and only about a sync that is actually gone: a sustained
        // gap, after the streams have settled. pair_delta_ns carries the real
        // number per frame either way.
        unpaired_streak = delta_ns > pairing_limit_ns ? unpaired_streak + 1 : 0;
        if (++sync_frames > kSyncSettleFrames && unpaired_streak > kSyncLostFrames &&
            !warned_unpaired) {
            warned_unpaired = true;
            CNDCAM_LOG_WARN("CnsGmslAdapter", "left/right " << (delta_ns / 1000000)
                      << " ms apart for " << unpaired_streak
                      << " frames: the sensors' frame sync is not holding. Check that"
                         " both nodes carry nexell,dual-sync-role and that the master"
                         " starts first");
        }

        // Read back every frame so the panel shows what is set now, not what
        // was set once. Gain is not a volatile control, so G_CTRL is answered
        // from the V4L2 core's copy without touching the sensor.
        {
            using SC = TegraEyeCapture::SensorControl;
            if (!native_left_->sensorControl(SC::Gain, gain_left_)) gain_left_ = -1;
            if (!native_right_->sensorControl(SC::Gain, gain_right_)) gain_right_ = -1;
        }

        // The exposure loop's state travels with the frame it was decided on
        // -- one cycle behind, since the loop is its own thread, which is
        // metadata for a panel rather than anything the picture depends on.
        StereoCaptureMeta capture_meta;
        const sw::AeResult& a = isp_frame.ae;
        capture_meta.ae.active = a.active;
        capture_meta.ae.state = a.state;
        capture_meta.ae.metered = a.metered;
        capture_meta.ae.committed = a.committed;
        capture_meta.ae.at_limit = a.at_limit;
        capture_meta.ae.exposure_us = a.exposure_us;
        capture_meta.ae.exposure_min_us = a.exposure_min_us;
        capture_meta.ae.exposure_max_us = a.exposure_max_us;
        capture_meta.ae.gain_x = a.gain_x;
        capture_meta.ae.gain_max_x = a.gain_max_x;
        capture_meta.ae.write_failures = a.write_failures;
        capture_meta.ae.scene_log2 = a.scene_log2;
        capture_meta.ae.target_log2 = a.target_log2;
        capture_meta.ae.error_stops = a.error_stops;
        capture_meta.ae.worst_saturation = a.worst_saturation;
        capture_meta.ae.frames_dropped = a.frames_dropped;
        capture_meta.ae_written_ns = isp_frame.ae_written_ns;
        capture_meta.isp_config_id = isp_frame.config_id;
        capture_meta.valid = in[0].monotonic_timestamp && in[1].monotonic_timestamp;
        capture_meta.left_timestamp_ns = in[0].timestamp_ns;
        capture_meta.right_timestamp_ns = in[1].timestamp_ns;
        capture_meta.left_sequence = in[0].sequence;
        capture_meta.right_sequence = in[1].sequence;
        capture_meta.pair_delta_ns = delta_ns;
        capture_meta.sensor_gain_left = swap_lr_ ? gain_right_ : gain_left_;
        capture_meta.sensor_gain_right = swap_lr_ ? gain_left_ : gain_right_;
        capture_meta.sensor_gain_factor = sensor_info_.gain_factor;
        capture_meta.left_wait_started_ns = in[0].wait_started_ns;
        capture_meta.left_dequeued_ns = in[0].dequeued_ns;
        capture_meta.left_uploaded_ns = uploaded[0];
        capture_meta.left_processed_ns = processed[0];
        capture_meta.left_downloaded_ns = downloaded[0];
        capture_meta.right_wait_started_ns = in[1].wait_started_ns;
        capture_meta.right_dequeued_ns = in[1].dequeued_ns;
        capture_meta.right_uploaded_ns = uploaded[1];
        capture_meta.right_processed_ns = processed[1];
        capture_meta.right_downloaded_ns = downloaded[1];
        if (swap_lr_) {
            std::swap(capture_meta.left_timestamp_ns, capture_meta.right_timestamp_ns);
            std::swap(capture_meta.left_sequence, capture_meta.right_sequence);
            std::swap(capture_meta.left_wait_started_ns, capture_meta.right_wait_started_ns);
            std::swap(capture_meta.left_dequeued_ns, capture_meta.right_dequeued_ns);
            std::swap(capture_meta.left_uploaded_ns, capture_meta.right_uploaded_ns);
            std::swap(capture_meta.left_processed_ns, capture_meta.right_processed_ns);
            std::swap(capture_meta.left_downloaded_ns, capture_meta.right_downloaded_ns);
            std::swap(picture[0], picture[1]);
            std::swap(cuda[0], cuda[1]);
            std::swap(in[0].raw_copy, in[1].raw_copy);
            std::swap(in[0].raw_format, in[1].raw_format);
        }

        {
            std::lock_guard<std::mutex> lock(capture_mutex_);
            latest_left_ = std::move(picture[0]);
            latest_right_ = std::move(picture[1]);
            latest_holder_ = std::move(holder);
            latest_raw_left_ = std::move(in[0].raw_copy);
            latest_raw_right_ = std::move(in[1].raw_copy);
            latest_raw_left_format_ = in[0].raw_format;
            latest_raw_right_format_ = in[1].raw_format;
            latest_cuda_left_ = cuda[0];
            latest_cuda_right_ = cuda[1];
            latest_cuda_pitch_ = cuda_pitch;
            latest_capture_meta_ = capture_meta;
            ++captured_seq_;
        }
        capture_cv_.notify_one();
    }

    std::lock_guard<std::mutex> lock(capture_mutex_);
    capture_failed_ = true;
    capture_cv_.notify_all();
}

#endif  // __linux__

void CnsGmslAdapter::captureLoop() {
    // The native dual-source path does not come through here any more: it runs
    // as four stages started in open(). What is left is the OpenCV fallback.
    // The same devices as the native path, so the same hardware sync: the
    // eyes arrive together and one grab from each is the pair. An earlier
    // version re-grabbed the leading eye until the two times agreed, which is
    // the loop the native path removed for starving the stream; there is
    // nothing here for it to fix.
    //
    // The times themselves are the V4L2 buffer time as CAP_PROP_POS_MSEC,
    // which is reported per device and not necessarily on one clock -- fine to
    // publish as metadata, not something to have steered capture by. Backends
    // that report 0 fall through unpaired, with capture meta left invalid.
    const double cv_capture_fps = capture_fps_ > 0.0 ? capture_fps_ : 30.0;
    const double pairing_limit_ms = 1000.0 / cv_capture_fps / 2.0;
    bool warned_unpaired = false;
    int unpaired_streak = 0;
    int sync_frames = 0;

    while (capture_running_) {
        if (!left_cap_.grab()) {
            CNDCAM_LOG_WARN("CnsGmslAdapter", "left capture failed (OpenCV grab)");
            break;
        }
        const double left_ts_ms = left_cap_.get(cv::CAP_PROP_POS_MSEC);
        if (!right_cap_.grab()) {
            CNDCAM_LOG_WARN("CnsGmslAdapter", "right capture failed (OpenCV grab)");
            break;
        }
        const double right_ts_ms = right_cap_.get(cv::CAP_PROP_POS_MSEC);

        const bool timestamps_usable = left_ts_ms > 0.0 && right_ts_ms > 0.0;
        const double delta_ms = std::abs(left_ts_ms - right_ts_ms);
        unpaired_streak = (timestamps_usable && delta_ms > pairing_limit_ms)
                              ? unpaired_streak + 1 : 0;
        if (++sync_frames > kSyncSettleFrames && unpaired_streak > kSyncLostFrames &&
            !warned_unpaired) {
            warned_unpaired = true;
            CNDCAM_LOG_WARN("CnsGmslAdapter", "left/right " << delta_ms << " ms apart for "
                      << unpaired_streak << " frames: the sensors' frame sync is not"
                         " holding, or the two nodes time their buffers differently");
        }

        cv::Mat left;
        cv::Mat right;
        if (!left_cap_.retrieve(left) || !right_cap_.retrieve(right) ||
            left.empty() || right.empty()) {
            break;
        }

        if (left.size() != cv::Size(width_, height_)) {
            cv::resize(left, left, cv::Size(width_, height_));
        }
        if (right.size() != cv::Size(width_, height_)) {
            cv::resize(right, right, cv::Size(width_, height_));
        }

        StereoCaptureMeta capture_meta;
        capture_meta.valid = timestamps_usable;
        if (timestamps_usable) {
            capture_meta.left_timestamp_ns = static_cast<uint64_t>(left_ts_ms * 1e6);
            capture_meta.right_timestamp_ns = static_cast<uint64_t>(right_ts_ms * 1e6);
            capture_meta.pair_delta_ns = static_cast<uint64_t>(delta_ms * 1e6);
        }
        if (swap_lr_) {
            std::swap(left, right);
            std::swap(capture_meta.left_timestamp_ns, capture_meta.right_timestamp_ns);
        }

        {
            std::lock_guard<std::mutex> lock(capture_mutex_);
            latest_left_ = std::move(left);
            latest_right_ = std::move(right);
            latest_capture_meta_ = capture_meta;
            ++captured_seq_;
        }
        capture_cv_.notify_one();
    }

    std::lock_guard<std::mutex> lock(capture_mutex_);
    capture_failed_ = true;
    capture_cv_.notify_all();
}

Status CnsGmslAdapter::streamFailure() {
    std::lock_guard<std::mutex> lock(capture_mutex_);
    return stream_failure_;
}

bool CnsGmslAdapter::grab(StereoFrame& out) {
    beginOperation();
    const bool ok = grabImpl(out);
    if (ok) {
        last_status_ = Status::Ok();
    } else if (!isOpen()) {
        last_status_ = Status::Error(StatusCode::Disconnected, "device is not open (closed or lost)");
    } else if (Status failure = streamFailure(); !failure.ok()) {
        last_status_ = failure;   // Why the stream stopped, from the thread that saw it.
    } else {
        last_status_ = takeFailure(StatusCode::Timeout, "no frame delivered");
    }
    return ok;
}

bool CnsGmslAdapter::grabImpl(StereoFrame& out) {
    if (async_capture_) {
        if (!capture_running_) return false;
    } else if (!isOpen()) {
        return false;
    }

    cv::Mat left;
    cv::Mat right;
    cv::Mat raw_left;
    cv::Mat raw_right;
    PixelFormat raw_left_format = PixelFormat::Unknown;
    PixelFormat raw_right_format = PixelFormat::Unknown;
    const void* cuda_left = nullptr;
    const void* cuda_right = nullptr;
    size_t cuda_pitch = 0;
    StereoCaptureMeta capture_meta;
    std::shared_ptr<const void> holder;
    if (async_capture_) {
        std::unique_lock<std::mutex> lock(capture_mutex_);
        capture_cv_.wait(lock, [&] {
            return captured_seq_ != consumed_seq_ || capture_failed_ ||
                   !capture_running_;
        });
        if (capture_failed_ || !capture_running_) return false;
        left = std::move(latest_left_);
        right = std::move(latest_right_);
        holder = std::move(latest_holder_);
        raw_left = std::move(latest_raw_left_);
        raw_right = std::move(latest_raw_right_);
        raw_left_format = latest_raw_left_format_;
        raw_right_format = latest_raw_right_format_;
        cuda_left = latest_cuda_left_;
        cuda_right = latest_cuda_right_;
        cuda_pitch = latest_cuda_pitch_;
        capture_meta = latest_capture_meta_;
        consumed_seq_ = captured_seq_;
    } else {
        // Dequeue both camera frames before converting either one so the pair
        // remains close in time and neither capture waits behind BGR conversion.
        if (!left_cap_.grab() || !right_cap_.grab()) return false;
        if (!left_cap_.retrieve(left) || !right_cap_.retrieve(right)) return false;
        if (left.empty() || right.empty()) return false;
    }

    if (!async_capture_ && left.size() != cv::Size(width_, height_)) {
        cv::resize(left, left, cv::Size(width_, height_));
    }
    if (!async_capture_ && right.size() != cv::Size(width_, height_)) {
        cv::resize(right, right, cv::Size(width_, height_));
    }
    if (!async_capture_ && swap_lr_) std::swap(left, right);
    // The capture layer may have produced single-channel luma when that is all
    // the consumer asked for, so tag what is actually in the buffers.
    // What is in the buffers, or -- when the host copy was skipped and there
    // are none -- what was asked of the capture, which is what the device
    // buffers hold.
    const PixelFormat frame_format =
        !left.empty() ? (left.channels() == 1 ? PixelFormat::GRAY8 : PixelFormat::BGR8)
                      : (preferred_format_ == PixelFormat::GRAY8 ? PixelFormat::GRAY8
                                                                 : PixelFormat::BGR8);
    detail::wrapStereoFrame(out, std::move(left), frame_format,
                                 std::move(right), frame_format,
                                 std::move(raw_left), std::move(raw_right),
                                 raw_left_format, raw_right_format);
    // Same pixels as out.left/right, addressed on the device. Publishing both
    // lets a CUDA consumer skip the upload while a host consumer carries on
    // unchanged; a consumer that wants neither simply ignores these.
    if (cuda_left != nullptr && cuda_right != nullptr) {
        // Sized from the capture geometry rather than from out.left: with the
        // host copy off there is no host image to take a size from.
        out.cuda_left = CudaImageBuffer{cuda_left, width_, height_,
                                        static_cast<int>(cuda_pitch), frame_format, 0};
        out.cuda_right = CudaImageBuffer{cuda_right, width_, height_,
                                         static_cast<int>(cuda_pitch), frame_format, 0};
    }
    // left/right view the session's host planes; keep them alive with the
    // frame, beside the Mats wrapStereoFrame() holds.
    if (holder) {
        struct Both {
            std::shared_ptr<void> mats;
            std::shared_ptr<const void> session;
        };
        out.holder = std::make_shared<Both>(Both{out.holder, std::move(holder)});
    }
    out.intrinsics = intr_;
    out.capture = capture_meta;
    const uint64_t pair_timestamp = capture_meta.valid
                                        ? (capture_meta.left_timestamp_ns / 2 +
                                           capture_meta.right_timestamp_ns / 2)
                                        : static_cast<uint64_t>(
                                              std::chrono::steady_clock::now()
                                                  .time_since_epoch().count());
    out.setCaptureMeta(pair_timestamp, seq_++);
    return true;
}

} // namespace cndcam
