// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam-viewer's CND session: a CND module over USB, through its depth-camera
// face (L'+D, L'+R'+D) or its raw stereo face (L+R). The chip rectifies and
// computes depth; the host only chooses what to receive and shows it. See
// runCndSession() for how it runs.
#include "cndcam/logging.hpp"
#include "session.hpp"

#include "cndcam/factory.hpp"
#include "cndcam/image_viewer.hpp"
#include "cndcam/image_viewer_depthcam_controls.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam/usb_device_probe.hpp"
#ifdef USB_VIEWER_RECALIBRATION
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/live_rectification.hpp"
#include "cndcam/rectify_correction.hpp"
#endif
#include "capture_save.hpp"
#if defined(_WIN32)
#include "auto_control_cache_win.hpp"
#endif
#include "view_helpers.hpp"
#include <opencv2/core/persistence.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <functional>
#include <iostream>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

namespace {

// Backs the viewer's "Devices" tab: lists the known camera candidates (see
// cndcam::knownUsbDeviceCandidates()), marking whether each is currently
// attached. Row order always matches knownUsbDeviceCandidates(), so a click
// index can be used to look a candidate back up directly.
std::vector<cndcam::viewer::DeviceEntry> buildDeviceEntries() {
    const auto probed = cndcam::probeUsbDevices();
    std::vector<cndcam::viewer::DeviceEntry> entries;
    for (const auto& candidate : cndcam::knownUsbDeviceCandidates()) {
        const bool connected = std::any_of(
            probed.begin(), probed.end(), [&](const cndcam::UsbDeviceInfo& d) {
                return d.vid == candidate.vid && d.pid == candidate.pid;
            });
        char suffix[48];
        std::snprintf(suffix, sizeof(suffix), " [%04x:%04x]%s", candidate.vid, candidate.pid,
                      connected ? "" : " (not connected)");
        entries.push_back({candidate.label + suffix, false});
    }
    return entries;
}

// The three image modes the specification names, and the only three this demo
// offers. The chip emits a fixed set of combinations and the specification's
// bandwidth table is the list of them; everything the device enumerates falls into one of
// these three or into a variant this demo deliberately does not surface.
//
//   L'+D      one rectified eye and a depth map, on two pins
//   L'+R'+D   a rectified pair side by side on one pin, depth on the other
//   L+R       a raw pair side by side, no depth at all
//
// The prime is the vendor's mark for rectified, so L+R really is the
// unrectified pair: picking it is asking for what the sensors produced before
// the chip straightened them.
//
// WHICH VARIANTS ARE HIDDEN, and why. The device also enumerates depth-only
// modes, interleaved modes that carry both kinds down one pin, and D11 modes
// whose depth is disparity needing the unit's lookup table. They are real and
// reachable through ICaptureModeControl; they are left out here because each
// one doubles the list without changing what appears on screen, and the depth
// this demo shows should mean millimetres without a footnote.
enum class ImageMode { LD = 0, LRD = 1, LR = 2 };

const char* imageModeLabel(ImageMode m) {
    switch (m) {
        case ImageMode::LD:  return "L'+D";
        case ImageMode::LRD: return "L'+R'+D";
        case ImageMode::LR:  return "L+R";
    }
    return "?";
}

// Which of the two faces a mode lives on. The eSP876 presents itself as a depth
// camera and as a raw stereo source, and the device can only be held by one at
// a time -- so the choice of image mode is also a choice of which interface to
// open, and switching between L+R and the others is a reopen rather than a
// mode write.
bool modeUsesStereoFace(ImageMode m) { return m == ImageMode::LR; }

// One selectable configuration: a geometry and a rate, with the backend's own
// mode id to commit it by.
struct ModeOption {
    int id = 0;
    int width = 0, height = 0;   // What the viewer will receive, colour side.
    int fps = 0;
    bool colour_is_pair = false;
};

// Does a mode the device enumerated belong to one of the three, and which?
//
// Z14 and non-interleaved only: see the note on ImageMode. needs_lookup_table
// is the D11 disparity form, which would publish disparity where this demo
// promises depth.
bool classify(const cndcam::CaptureModeInfo& m, ImageMode& out) {
    if (!m.has_colour || m.interleaved || m.needs_lookup_table) return false;
    if (m.has_depth && m.rectified && !m.colour_is_pair) { out = ImageMode::LD;  return true; }
    if (m.has_depth && m.rectified &&  m.colour_is_pair) { out = ImageMode::LRD; return true; }
    if (!m.has_depth && !m.rectified && m.colour_is_pair) { out = ImageMode::LR; return true; }
    return false;
}

// The specification writes a side-by-side geometry as the single-eye size with
// (x2) on the width, which is what a reader of that document will look for.
//
// CaptureModeInfo::colour_width is already the per-eye width for a pair mode --
// the backend doubles it only when it comes to setting the format -- so the
// label takes it as given. Halving it here would name a geometry the device
// does not have.
std::string geometryLabel(const ModeOption& o) {
    char buf[48];
    if (o.colour_is_pair)
        std::snprintf(buf, sizeof buf, "%d(x2)x%d", o.width, o.height);
    else
        std::snprintf(buf, sizeof buf, "%dx%d", o.width, o.height);
    return buf;
}

// Every mode of one image mode, grouped so the panel can offer geometry and
// rate as two rows that narrow each other.
struct ModeTable {
    std::vector<ModeOption> options[3];

    bool empty(ImageMode m) const { return options[static_cast<int>(m)].empty(); }

    // Distinct geometries, in the order the device listed them.
    std::vector<std::pair<int, int>> geometries(ImageMode m) const {
        std::vector<std::pair<int, int>> out;
        for (const auto& o : options[static_cast<int>(m)]) {
            const std::pair<int, int> g{o.width, o.height};
            if (std::find(out.begin(), out.end(), g) == out.end()) out.push_back(g);
        }
        return out;
    }

    // Rates available at one geometry, highest first: the fastest a geometry
    // offers is the one a caller that does not care should get.
    std::vector<int> rates(ImageMode m, int w, int h) const {
        std::vector<int> out;
        for (const auto& o : options[static_cast<int>(m)])
            if (o.width == w && o.height == h &&
                std::find(out.begin(), out.end(), o.fps) == out.end())
                out.push_back(o.fps);
        std::sort(out.begin(), out.end(), std::greater<int>());
        return out;
    }

    const ModeOption* find(ImageMode m, int w, int h, int fps) const {
        for (const auto& o : options[static_cast<int>(m)])
            if (o.width == w && o.height == h && o.fps == fps) return &o;
        return nullptr;
    }
};

// Read one face's mode list and file what it offers into the table.
//
// Takes the source by capability rather than by type so the same body serves
// the depth camera and the raw stereo source; they answer the same
// ICaptureModeControl and differ only in which of the three they can satisfy.
template <class Source>
void collectModes(Source& src, ModeTable& table) {
    auto* modes = src.template as<cndcam::ICaptureModeControl>();
    if (!modes) return;
    std::vector<cndcam::CaptureModeInfo> list;
    if (!modes->listCaptureModes(list)) return;
    for (const auto& m : list) {
        ImageMode kind;
        if (!classify(m, kind)) continue;
        if (m.fps <= 0 || m.colour_width <= 0) continue;
        table.options[static_cast<int>(kind)].push_back(
            ModeOption{m.id, m.colour_width, m.colour_height, m.fps, m.colour_is_pair});
    }
}

// The link rate the device negotiated, in Mb/s, or 0 when it cannot be read.
int linkSpeedMbps(const cndcam::UsbDeviceCandidate& candidate) {
    for (const auto& d : cndcam::probeUsbDevices()) {
        if (d.vid != candidate.vid || d.pid != candidate.pid) continue;
        try {
            return static_cast<int>(std::stod(d.link_speed));
        } catch (const std::exception&) {
            return 0;
        }
    }
    return 0;
}

// Drop the modes the specification does not list for a USB 2.0 link.
//
// The device advertises more than it can carry at 480 Mb/s. Its colour pin
// offers side-by-side geometries up to 3840x1440, so a pair mode classifies
// and opens -- and then either runs well under its advertised rate (L+R, which
// measured 2.8 fps where it claimed 5) or delivers nothing at all because both
// pins together exceed the bus (L'+R'+D). The specification names exactly
// three USB 2.0 configurations and all three are L'+D: 1280x960 at 3,
// 1280x720 at 5, 640x480 at 15. Those three are what this offers, so a list the user can
// pick from is a list that works.
//
// Deliberately keyed on the negotiated rate rather than on a product id: it is
// the link that decides, and the same module behaves differently port to port.
void restrictToUsb2Modes(ModeTable& table, const cndcam::UsbDeviceCandidate& candidate) {
    if (linkSpeedMbps(candidate) > 480) return;
    const bool had_pairs = !table.empty(ImageMode::LRD) || !table.empty(ImageMode::LR);
    table.options[static_cast<int>(ImageMode::LRD)].clear();
    table.options[static_cast<int>(ImageMode::LR)].clear();
    if (had_pairs) {
        std::cout << "[CND] USB 2.0 link: offering only " << imageModeLabel(ImageMode::LD)
                  << ", the only image mode the specification lists for this link\n";
    }
}

// What the title bar says once a camera is open: which one, and on what link.
//
// The link rate is there because it changes what the camera can do rather than
// just how fast it does it. The same module in a 2.0 port offers a different,
// much smaller mode list, and the failure that follows reads as a broken camera
// until someone thinks to check the cable. Putting it where it is always
// visible is cheaper than explaining it twice.
std::string windowTitle(const cndcam::UsbDeviceCandidate& candidate) {
    std::string title = "cndcam-viewer  -  CND";
    title += "  -  " + candidate.label;
    for (const auto& d : cndcam::probeUsbDevices()) {
        if (d.vid != candidate.vid || d.pid != candidate.pid) continue;
        const std::string link = cndcam::describeUsbLinkSpeed(d.link_speed);
        if (!link.empty()) title += "  -  " + link;
        break;
    }
    return title;
}

// What the sensors were running at, read from the sensors themselves: while
// AE runs, the UVC exposure control keeps the last value a host wrote, so it
// cannot say this.
struct SensorReading {
    std::vector<cndcam::SensorExposure> sensors;  // in the device's order
    // The module's board temperature (IDeviceTemperature), when it offers one.
    bool   temperature_valid = false;
    double temperature_c = 0.0;
};

// From whichever face is open. Only the thread that grabs may call this: the
// reads go over the same control channel a close or a mode change tears down.
template <class Source>
SensorReading readSensors(Source& src) {
    SensorReading r;
    if (auto* readout = src.template as<cndcam::ISensorExposureControl>()) {
        const int n = readout->sensorCount();
        for (int i = 0; i < n; ++i) {
            cndcam::SensorExposure e;
            if (!readout->readSensorExposure(i, e)) {
                r.sensors.clear();
                break;
            }
            r.sensors.push_back(e);
        }
    }
    if (auto* t = src.template as<cndcam::IDeviceTemperature>())
        r.temperature_valid = t->readTemperature(r.temperature_c);
    return r;
}

// UVC states exposure_time_absolute in units of 100 us.
constexpr int kUvcExposureUs = 100;
// The panel's gain units per x1: the CNS session's, which are its driver's.
constexpr int kGainPerX = 100;

// The rate frames arrive at, as the CNS session's [Sensor] FPS counts it: frames by
// their numbers over the time between their stamps, a second at a time. On
// the raw stereo face the stamp is the capture's, so this is the sensors'
// rate; on the depth face the backend stamps a frame as it hands it over.
struct FrameRate {
    double fps = -1.0;   // -1 until a second has gone by.

    void reset() { *this = FrameRate{}; }

    void add(const cndcam::FrameMeta& meta) {
        if (meta.timestamp_ns == 0) return;
        // A number going backwards is a reopened stream; a gap of seconds is
        // one that stalled. Either way the window starts again.
        if (start_ts_ == 0 || meta.seq < start_seq_ || meta.timestamp_ns <= start_ts_ ||
            meta.timestamp_ns - start_ts_ > 5'000'000'000ull) {
            start_ts_ = meta.timestamp_ns;
            start_seq_ = meta.seq;
            return;
        }
        const double seconds = (meta.timestamp_ns - start_ts_) / 1e9;
        if (seconds < 1.0) return;
        fps = static_cast<double>(meta.seq - start_seq_) / seconds;
        start_ts_ = meta.timestamp_ns;
        start_seq_ = meta.seq;
    }

private:
    uint64_t start_ts_ = 0;
    uint64_t start_seq_ = 0;
};

// The Log strip, laid out as the CNS session's and named the same where it says
// the same thing. What the CNS session has and this does not:
//   - Performance has Framerate only. Depth is computed on the chip, so the
//     host has no ISP, Rectify or Depth stage to time.
//   - Memory Usage has Viewer only. The source's buffers are host memory and
//     it does not report them.
std::vector<cndcam::viewer::InfoSection> infoPanel(bool have_stream,
                                                   const cndcam::StereoStreamInfo& stream,
                                                   const FrameRate& sensor_rate,
                                                   const logstrip::RateHz& rate,
                                                   bool viewer_mb_valid, double viewer_mb,
                                                   const logstrip::ProcessorLoad& load,
                                                   bool temperature_valid, double temperature_c) {
    using cndcam::viewer::InfoRow;
    using logstrip::infoValue;
    std::string resolution = "-";
    std::string pixel_format = "-";
    if (have_stream) {
        resolution = std::to_string(stream.width) + "x" + std::to_string(stream.height);
        if (!stream.pixel_format.empty()) pixel_format = stream.pixel_format;
    }
    return {
        {"Sensor",
         {{"FPS", infoValue(sensor_rate.fps >= 0.0, sensor_rate.fps, "fps"), {}},
          {"Resolution", resolution, {}},
          {"Pixel Format", pixel_format, {}}}},
        {"Temperature", {{"", infoValue(temperature_valid, temperature_c, "C"), {}}}},
        {"Performance",
         {{"Framerate", infoValue(rate.primed(), rate.primed() ? rate.hz() : 0.0, "fps"), {}}}},
        {"Memory Usage", {{"Viewer", infoValue(viewer_mb_valid, viewer_mb, "MB"), {}}}},
        {"Processor Usage",
         {{"CPU", infoValue(load.cpu() >= 0.0, load.cpu(), "%"), {}},
          {"GPU", infoValue(load.gpu() >= 0.0, load.gpu(), "%"), {}}}},
    };
}

// --- Sparse view -------------------------------------------------------------
//
// The Sparse view's values live in one file, like the chip vendor's tool keeps
// an override file next to its defaults: Save writes it, and Enable and Reset
// read it, or the defaults when there is none. Next to the viewer's config, or
// in the working directory without one.
std::string sparseValuesPath(const std::string& viewer_config_path) {
    namespace fs = std::filesystem;
    fs::path dir = viewer_config_path.empty() ? fs::path() : fs::path(viewer_config_path).parent_path();
    return (dir / "cndcam_sparse_mode.yaml").string();
}

std::vector<int> loadSparseValues(const std::string& path,
                                  const std::vector<cndcam::SparseParamInfo>& params) {
    std::vector<int> values;
    for (const auto& p : params) values.push_back(p.def);
    // No saved file yet is the normal case; checking first keeps OpenCV from
    // logging "Can't open file" for it.
    std::error_code ec;
    if (!std::filesystem::exists(path, ec)) return values;
    try {
        cv::FileStorage fs(path, cv::FileStorage::READ);
        if (!fs.isOpened()) return values;
        for (std::size_t i = 0; i < params.size(); ++i) {
            const cv::FileNode n = fs[params[i].name];
            if (n.isInt()) values[i] = std::clamp(static_cast<int>(n), params[i].min, params[i].max);
        }
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_ERROR("CND", path << ": " << e.what());
    }
    return values;
}

bool saveSparseValues(const std::string& path, const std::vector<cndcam::SparseParamInfo>& params,
                      const std::vector<int>& values) {
    if (values.size() != params.size()) return false;
    try {
        cv::FileStorage fs(path, cv::FileStorage::WRITE);
        if (!fs.isOpened()) return false;
        for (std::size_t i = 0; i < params.size(); ++i) fs << params[i].name << values[i];
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_ERROR("CND", path << ": " << e.what());
        return false;
    }
    std::cout << "[CND] sparse mode values saved to " << path << '\n';
    return true;
}

// The Sparse view's panel for `cam`, or an empty one -- the view's
// not-supported notice -- when it has no sparse mode.
cndcam::viewer::SparseModeControls sparseControls(cndcam::IDepthCamera& cam,
                                                  const std::string& values_path) {
    cndcam::viewer::SparseModeControls c;
    auto* sparse = cam.as<cndcam::ISparseModeControl>();
    std::vector<cndcam::SparseParamInfo> params;
    if (!sparse || !sparse->listSparseParams(params) || params.empty()) return c;
    for (const auto& p : params) {
        int value = p.def;
        sparse->getSparseParam(p.id, value);
        c.sliders.push_back({p.name, p.min, p.max, value});
    }
    sparse->getSparseMode(c.enabled);
    // Every value in `values` to the camera, in order; false at the first refused.
    const auto applyAll = [sparse, params](const std::vector<int>& values) {
        for (std::size_t i = 0; i < params.size(); ++i)
            if (!sparse->setSparseParam(params[i].id, values[i])) return false;
        return true;
    };
    c.on_enable = [sparse, params, values_path, applyAll](bool on, std::vector<int>& values) {
        if (!on) return sparse->setSparseMode(false);
        values = loadSparseValues(values_path, params);
        return applyAll(values) && sparse->setSparseMode(true);
    };
    c.on_change = [sparse, params](int index, int value) {
        return index >= 0 && static_cast<std::size_t>(index) < params.size() &&
               sparse->setSparseParam(params[index].id, value);
    };
    c.on_reset = [params, values_path, applyAll](std::vector<int>& values) {
        values = loadSparseValues(values_path, params);
        return applyAll(values);
    };
    c.on_save = [params, values_path](const std::vector<int>& values) {
        return saveSparseValues(values_path, params, values);
    };
    // The chip's own route back to its defaults (ISparseModeControl::
    // resetSparseDefaults), not just these seven fields -- and the saved file
    // goes with it, since "Factory Reset" otherwise leaves a stale Save that
    // Reset and the next Enable would still read. Deleting rather than
    // overwriting with defaults: loadSparseValues() already treats a missing
    // file as the defaults, so the two are equivalent to every reader, and
    // deleting needs no params/FileStorage round trip here.
    c.on_factory_reset = [sparse, values_path](std::vector<int>& values) {
        if (!sparse->resetSparseDefaults(values)) return false;
        std::error_code ec;
        std::filesystem::remove(values_path, ec);
        if (ec)
            CNDCAM_LOG_WARN("CND", "factory reset: could not remove " << values_path
                            << ": " << ec.message());
        return true;
    };
    return c;
}

} // namespace

namespace cndcam_viewer {

// The CND session. The viewer is the shell's; nothing opens until a device is
// picked and applied, and the session returns -- every device closed, the
// worker joined -- when another session is picked or the window closes.
//   - a click in Devices only picks; Apply opens (or, for the device already
//     open, applies the image mode), so a mis-click cannot drop the stream;
//   - the first Apply opens in L'+D 1280x720 @30 rather than whatever the
//     device was left in;
//   - Apply opens on the pass after the one it was pressed in, so "Opening..."
//     is drawn first, and the window waits on it; a failure leaves "Fail" in
//     the status line;
//   - every mode, L+R included, is shown on the 2D tab; the Preview tab is
//     there, disabled;
//   - a device that stops delivering and is gone from the bus reads
//     "Not connected", and the session closes it;
//   - closing hands the module back with AE on.
SessionEnd runCndSession(SessionContext& ctx) {
    cndcam::viewer::ImageViewer& viewer = ctx.viewer;
    viewer.setHoleFillUnavailable("");   // the CNS session may have turned it off

    // Exactly one of these is held at a time: an image mode is also a choice of
    // face, and the device refuses the second opener.
    std::shared_ptr<cndcam::IDepthCamera> cam;
    std::shared_ptr<cndcam::IStereoRawSource> raw;
#if defined(_WIN32)
    cndcam::viewer::AutoControlCache auto_controls;
#endif

    // Where the Sparse view's Save keeps its values.
    const std::string sparse_values_path = sparseValuesPath(ctx.viewer_config_path);

    std::string backend;          // The candidate that is open, by backend name.
    // Its USB serial. Every candidate opens through the same backend, which
    // without a serial takes the first module on the bus, so this is what
    // makes an open, and every reopen for a mode change, reach the module
    // picked in Devices. Empty when the module reports none.
    std::string device_serial;
    int opened_candidate = -1;    // Its row in Devices, or -1.
    int picked_candidate = -1;    // The row picked last, applied or not.
    ModeTable table;              // What that device can do, by image mode.
    std::string applied;          // The mode now running, as the log names it.
    // The image mode actually streaming -- not the one picked in the panel and
    // not applied yet. The Capture section offers what this one produces.
    bool streaming = false;
    ImageMode streaming_mode = ImageMode::LD;
    // The panel's controls were set before the sensors had been read, so the
    // gain rows are still to come: the GUI loop sets them again once a reading
    // names the sensors. GUI thread only.
    bool gain_rows_pending = false;

    // The Log strip's numbers, measured from the frames themselves rather than
    // from what was asked for. GUI thread only.
    FrameRate sensor_rate;          // [Sensor] FPS
    logstrip::RateHz show_rate;     // [Performance] Framerate: frames reaching the screen
    logstrip::ProcessorLoad load;
    constexpr int kMemoryReportAfter = 30;
    int memory_frames = 0;
    double viewer_mb = 0.0;
    bool viewer_mb_valid = false;
    ImageMode mode_row = ImageMode::LD;
    int geom_row = 0;
    int rate_row = 0;

    // Capture runs on its own thread, and has to: grab() blocks in
    // VIDIOC_DQBUF until a frame arrives, which at USB 2.0 rates is 200-333 ms
    // the window would neither repaint nor read input.
    std::mutex source_mutex;
    std::condition_variable source_cv;
    bool worker_running = true;    // cleared once, to stop the thread
    bool grab_allowed = true;      // cleared by the GUI around a reopen
    bool in_grab = false;          // set by the worker inside grab()

    std::mutex frame_mutex;
    cndcam::Frame latest;
    bool latest_ready = false;

    // Since when every grab has failed; 0 while they succeed. Written by the
    // worker, read by the GUI loop, which asks the bus whether the device is
    // still there once this has gone on for a while.
    std::atomic<int64_t> failing_since_ns{0};

    std::mutex sensor_mutex;
    SensorReading sensor_reading;   // under sensor_mutex

    capture::SaveWriter save_writer;
    struct SaveRun {
        bool active = false;
        int eye = 0;                       // frames: 0 left, 1 right, 2 both
        bool rectified = false;            // frames: L'/R' rather than L/R
        capture::DepthFormat format = capture::DepthFormat::Raw;   // depth
        capture::SaveTarget target;
        int done = 0;
    };
    std::mutex save_mutex;
    SaveRun frame_run, depth_run;          // under save_mutex
    int frame_eye_row = 0, depth_format_row = 0;
    std::string frame_name, depth_name;

    const auto serviceSaves = [&](const cndcam::Frame& frame) {
        SaveRun fr, dr;
        {
            std::lock_guard<std::mutex> lock(save_mutex);
            fr = frame_run;
            dr = depth_run;
            if (frame_run.active && ++frame_run.done >= frame_run.target.total)
                frame_run.active = false;
            if (depth_run.active && ++depth_run.done >= depth_run.target.total)
                depth_run.active = false;
        }
        if (fr.active) {
            if (fr.eye == 1 && frame.color_right.empty()) {
                CNDCAM_LOG_WARN("CND", "this mode has one eye; there is no right image to save");
                std::lock_guard<std::mutex> lock(save_mutex);
                frame_run.active = false;
            } else {
                cndcam::StereoFrame view;
                view.left = frame.color;
                view.right = frame.color_right;
                std::size_t bytes = 0;
                auto copy = std::make_shared<cndcam::StereoFrame>(
                    capture::copyForSave(view, fr.eye, false, &bytes));
                save_writer.push(bytes,
                                 [copy, fr] {
                                     capture::saveFrame(*copy, fr.eye, fr.target, fr.done,
                                                        capture::SaveFormat::Png,
                                                        fr.rectified ? "L_rect" : "L",
                                                        fr.rectified ? "R_rect" : "R");
                                 },
                                 "frame " + std::to_string(fr.done + 1) + " of " +
                                     std::to_string(fr.target.total));
            }
        }
        if (dr.active) {
            capture::DepthShot shot;
            if (!capture::takeHostDepthShot(frame, 0.0, shot)) {
                CNDCAM_LOG_WARN("CND", "this mode has no depth to save");
                std::lock_guard<std::mutex> lock(save_mutex);
                depth_run.active = false;
            } else {
                shot.target = dr.target;
                shot.index = dr.done;
                shot.format = dr.format;
                const std::size_t bytes = shot.z.total() * shot.z.elemSize();
                save_writer.push(bytes, [shot] { capture::writeDepthShot(shot); },
                                 "depth " + std::to_string(dr.done + 1) + " of " +
                                     std::to_string(dr.target.total));
            }
        }
    };

    const auto eyeLabels = [&]() -> std::vector<std::string> {
        switch (streaming_mode) {
            case ImageMode::LD:  return {"L'"};
            case ImageMode::LRD: return {"L'", "R'", "L'+R'"};
            case ImageMode::LR:  return {"L", "R", "L+R"};
        }
        return {};
    };
    const auto streamingHasDepth = [&] { return streaming && streaming_mode != ImageMode::LR; };

    const auto captureRows = [&] {
        std::vector<cndcam::viewer::OptionControl> rows;
        if (!streaming) return rows;
        std::vector<std::string> eyes = eyeLabels();
        if (eyes.size() > 1) {
            frame_eye_row = std::min(frame_eye_row, static_cast<int>(eyes.size()) - 1);
            rows.push_back({"Save Frame Eye", std::move(eyes), frame_eye_row,
                            [&](int row) { frame_eye_row = row; }, "Save Frame"});
        } else {
            frame_eye_row = 0;
        }
        if (streamingHasDepth()) {
            rows.push_back({"Depth Format", {"RAW", "CSV"}, depth_format_row,
                            [&](int row) { depth_format_row = row; }, "Save Depth"});
        }
        return rows;
    };

    const auto withSourceParked = [&](const std::function<void()>& fn) {
#if defined(_WIN32)
        auto_controls.pause();
#endif
        {
            std::unique_lock<std::mutex> lock(source_mutex);
            grab_allowed = false;
            source_cv.wait(lock, [&] { return !in_grab; });
        }
        fn();
        {
            std::lock_guard<std::mutex> lock(source_mutex);
            grab_allowed = true;
        }
        source_cv.notify_all();
#if defined(_WIN32)
        auto_controls.resume();
#endif
    };

#ifdef USB_VIEWER_RECALIBRATION
    // The Calibration tab, for a mode the chip rectifies with a pair (L'+R'+D):
    // the camera's IChipRectification bridged to LiveRectification. Rebuilt with every mode, since each mode has its own slot
    // and a restart reloads it.
    std::shared_ptr<cndcam::LiveRectification> chip_link;
    int chip_link_mode = -1;
    const auto dropChipLink = [&] {
        if (chip_link) chip_link->detach();
        chip_link.reset();
        chip_link_mode = -1;
    };
    const auto publishChipLink = [&](int mode_id) {
        if (chip_link && chip_link_mode == mode_id) return;   // the chip still runs what it set
        dropChipLink();
        auto* chip = cam ? cam->as<cndcam::IChipRectification>() : nullptr;
        cndcam::StereoRectifyParams base;
        if (!chip || !chip->chipRectifyParams(base)) return;
        auto correction = std::make_shared<cndcam::RectifyCorrection>();
        auto keep = cam;   // the link may outlive a reopen by a call already under way
        cndcam::LiveRectification::Hooks hooks;
        hooks.set_correction = [keep, chip, base, correction](const cndcam::RectifyCorrection& c) {
            const cndcam::StereoRectifyParams turned = cndcam::applyRectifyCorrection(base, c);
            if (!chip->setChipRightRotation(turned.R2)) return false;
            *correction = c;
            return true;
        };
        hooks.correction = [correction] { return *correction; };
        if (auto* store = cam->as<cndcam::IChipCorrectionStore>()) {
            // Written into the module's own slot. The camera puts the new slot on
            // the chip; this link's base is the slot as it was, so it is stale
            // from here on -- the stream must be reopened to measure against it.
            hooks.write_to_source = [keep, store](const cndcam::CalibrationCorrection& absolute,
                                                  const std::string& backup_dir, std::string& note) {
                std::string why;
                const bool ok = store->writeChipCorrectionToModule(absolute, backup_dir, &why);
                note = ok ? backup_dir : why;
                return ok;
            };
        }
        chip_link = std::make_shared<cndcam::LiveRectification>(base, std::move(hooks));
        chip_link_mode = mode_id;
        cndcam::publishLiveRectification(chip_link);
    };
#else
    const auto dropChipLink = [] {};
    const auto publishChipLink = [](int) {};
#endif

    const auto closeSource = [&] {
#if defined(_WIN32)
        auto_controls.clear();
#endif
        dropChipLink();
        if (cam) { cam->close(); cam.reset(); }
        if (raw) { raw->close(); raw.reset(); }
        streaming = false;
        gain_rows_pending = false;
        failing_since_ns = 0;
        {
            std::lock_guard<std::mutex> lock(sensor_mutex);
            sensor_reading = SensorReading{};
        }
        std::lock_guard<std::mutex> lock(frame_mutex);
        latest_ready = false;
    };

    // Sensor Options: Auto Exposure, Exposure(us) and Gain, one row each for
    // both sensors. Exposure and gain go to the sensors themselves once they
    // have been read: the UVC exposure control only holds what a host last
    // wrote (see SensorReading), and the CND110's firmware takes it as a
    // brightness to reach rather than a time. The same rows for either face,
    // the depth camera or the L+R stereo source.
    const auto usbHardwareControls = [&](auto& c) {
        cndcam::viewer::HardwareControls hw = cndcam::viewer::makeHardwareControls(c);
#if defined(_WIN32)
        // Poll Windows auto flags off the GUI thread while the source is open.
        using Auto = cndcam::viewer::AutoControlCache;
        auto_controls.configure({hw.get_auto_exposure, hw.get_auto_white_balance},
                                {hw.set_auto_exposure, hw.set_auto_white_balance});
        if (hw.get_auto_exposure)
            hw.get_auto_exposure = [&](bool& on) { return auto_controls.get(Auto::Exposure, on); };
        if (hw.set_auto_exposure)
            hw.set_auto_exposure = [&](bool on) { auto_controls.set(Auto::Exposure, on); };
        if (hw.get_auto_white_balance)
            hw.get_auto_white_balance = [&](bool& on) { return auto_controls.get(Auto::WhiteBalance, on); };
        if (hw.set_auto_white_balance)
            hw.set_auto_white_balance = [&](bool on) { auto_controls.set(Auto::WhiteBalance, on); };
#endif
        auto* exposure = c.template as<cndcam::IExposureControl>();
        auto* sensors = c.template as<cndcam::ISensorExposureControl>();
        std::size_t known = 0;
        {
            std::lock_guard<std::mutex> lock(sensor_mutex);
            known = sensor_reading.sensors.size();
        }
        if (sensors && known > 0) {
            hw.get_gain_range = [sensors](cndcam::viewer::HardwareControlRange& out) {
                double lo = 0.0, hi = 0.0;
                if (!sensors->getSensorGainRange(0, lo, hi)) return false;
                out = {static_cast<float>(lo * kGainPerX), static_cast<float>(hi * kGainPerX),
                       1.0f, static_cast<float>(lo * kGainPerX)};
                return true;
            };
            hw.get_gain = [&](int& gain) {
                std::lock_guard<std::mutex> lock(sensor_mutex);
                if (sensor_reading.sensors.empty()) return false;
                const cndcam::SensorExposure& s = sensor_reading.sensors.front();
                gain = static_cast<int>(std::lround(s.analog_gain * s.digital_gain * kGainPerX));
                return true;
            };
            hw.set_gain = [sensors, known](int gain) {
                for (std::size_t i = 0; i < known; ++i)
                    sensors->setSensorGain(static_cast<int>(i),
                                           static_cast<double>(gain) / kGainPerX);
            };
        }
        if (!exposure || !hw.set_exposure_us) return hw;
        hw.get_exposure_us_range = [exposure](cndcam::viewer::HardwareControlRange& out) {
            cndcam::ControlRange r;
            if (!exposure->getExposureRange(r)) return false;
            out = {r.min * kUvcExposureUs, r.max * kUvcExposureUs,
                   std::max(1.0f, r.step) * kUvcExposureUs, r.def * kUvcExposureUs};
            return true;
        };
        hw.set_exposure_us = [exposure](int us) {
            exposure->setExposure(std::max(1, (us + kUvcExposureUs / 2) / kUvcExposureUs));
        };
        const bool sensors_readable = sensors != nullptr;
        if (sensors_readable) hw.exposure_tracks_auto = true;
        hw.get_exposure_us = [&, exposure, sensors_readable](int& us) {
            if (sensors_readable) {
                std::lock_guard<std::mutex> lock(sensor_mutex);
                if (!sensor_reading.sensors.empty()) {
                    us = static_cast<int>(
                        std::lround(sensor_reading.sensors.front().exposure_ms * 1000.0));
                    return true;
                }
            }
            int units = 0;
            if (!exposure->getExposure(units)) return false;
            us = units * kUvcExposureUs;
            return true;
        };
        if (sensors && known > 0) {
            hw.get_exposure_us_range = [sensors, uvc_range = hw.get_exposure_us_range](
                                           cndcam::viewer::HardwareControlRange& out) {
                double lo = 0.0, hi = 0.0;
                if (!sensors->getSensorExposureRange(0, lo, hi)) return uvc_range(out);
                out = {static_cast<float>(lo * 1000.0), static_cast<float>(hi * 1000.0), 1.0f,
                       static_cast<float>(hi * 1000.0)};
                return true;
            };
            hw.set_exposure_us = [sensors, known](int us) {
                for (std::size_t i = 0; i < known; ++i)
                    sensors->setSensorExposure(static_cast<int>(i), us / 1000.0);
            };
        }
        return hw;
    };

    // Open the face the chosen image mode lives on and commit the mode: the
    // face is kept when it is already the right one, and the
    // mode is not rewritten when it is already the one running.
    const auto openChosen = [&]() -> bool {
        const auto geoms = table.geometries(mode_row);
        if (geoms.empty()) {
            CNDCAM_LOG_WARN("CND", "this device offers no " << imageModeLabel(mode_row) << " mode");
            return false;
        }
        const auto& g = geoms[std::min<size_t>(geom_row, geoms.size() - 1)];
        const auto rates = table.rates(mode_row, g.first, g.second);
        const int fps = rates.empty() ? 0 : rates[std::min<size_t>(rate_row, rates.size() - 1)];
        const ModeOption* chosen = table.find(mode_row, g.first, g.second, fps);
        if (!chosen) return false;

        cndcam::ICaptureModeControl* modes = nullptr;
        if (modeUsesStereoFace(mode_row)) {
            if (!raw) {
                closeSource();
                raw = cndcam::createStereoRawSource(backend);
                cndcam::StereoOpenParams params;
                params.left_serial = device_serial;
                const auto s = raw ? raw->openDevice(params) : cndcam::Status::Error(cndcam::StatusCode::BackendError, "Failed to create stereo raw source");
                if (!s.ok()) {
                    ctx.setStatus("Fail: " + s.toString());
                    raw.reset();
                    return false;
                }
            }
            modes = raw->as<cndcam::ICaptureModeControl>();
        } else {
            if (!cam) {
                closeSource();
                cam = cndcam::createDepthCamera(backend);
                cndcam::OpenParams params;
                params.serial = device_serial;
                const auto s = cam ? cam->openDevice(params) : cndcam::Status::Error(cndcam::StatusCode::BackendError, "Failed to create depth camera");
                if (!s.ok()) {
                    ctx.setStatus("Fail: " + s.toString());
                    cam.reset();
                    return false;
                }
            }
            modes = cam->as<cndcam::ICaptureModeControl>();
        }
        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            latest_ready = false;
        }
        int running = -1;
        const bool already_running =
            modes && modes->getCaptureMode(running) && running == chosen->id;
        if (modes && !already_running && !modes->setCaptureMode(chosen->id)) {
            CNDCAM_LOG_WARN("CND", "the device refused " << imageModeLabel(mode_row) << ' '
                      << geometryLabel(*chosen) << " @" << chosen->fps
                      << "; it keeps running what it had");
        }
        if (cam) viewer.setHardwareControls(usbHardwareControls(*cam));
        else if (raw) viewer.setHardwareControls(usbHardwareControls(*raw));
        viewer.setSparseModeControls(cam ? sparseControls(*cam, sparse_values_path)
                                         : cndcam::viewer::SparseModeControls{});
        gain_rows_pending = (cam && cam->as<cndcam::ISensorExposureControl>()) ||
                            (raw && raw->as<cndcam::ISensorExposureControl>());
        applied = std::string(imageModeLabel(mode_row)) + "  " + geometryLabel(*chosen) +
                  " @" + std::to_string(chosen->fps);
        streaming = true;
        streaming_mode = mode_row;
        {
            int now = -1;
            if (cam && mode_row == ImageMode::LRD && modes && modes->getCaptureMode(now) &&
                now == chosen->id)
                publishChipLink(now);
            else
                dropChipLink();
        }
        sensor_rate.reset();
        show_rate = logstrip::RateHz{};
        memory_frames = 0;
        viewer_mb_valid = false;
        std::cout << "[CND] " << applied << '\n';
        return true;
    };

    std::function<void()> rebuildModeRows = [&] {
        std::vector<cndcam::viewer::OptionControl> rows;

        std::vector<std::string> mode_labels;
        std::vector<int> mode_values;
        for (int i = 0; i < 3; ++i) {
            const auto m = static_cast<ImageMode>(i);
            if (table.empty(m)) continue;   // Not offered: leave it out rather than dead.
            mode_labels.push_back(imageModeLabel(m));
            mode_values.push_back(i);
        }
        if (mode_labels.empty()) {
            viewer.setOptions(captureRows());
            return;
        }
        int mode_index = 0;
        for (size_t i = 0; i < mode_values.size(); ++i)
            if (mode_values[i] == static_cast<int>(mode_row)) mode_index = static_cast<int>(i);
        rows.push_back({"Image Mode", std::move(mode_labels), mode_index,
                        [&, mode_values](int row) {
                            mode_row = static_cast<ImageMode>(mode_values[row]);
                            geom_row = 0;
                            rate_row = 0;
                            rebuildModeRows();
                        },
                        "Apply"});

        const auto geoms = table.geometries(mode_row);
        if (geom_row >= static_cast<int>(geoms.size())) geom_row = 0;
        std::vector<std::string> geom_labels;
        for (const auto& g : geoms)
            geom_labels.push_back(geometryLabel(ModeOption{0, g.first, g.second, 0,
                                                           mode_row != ImageMode::LD}));
        rows.push_back({"Resolution", std::move(geom_labels), geom_row,
                        [&](int row) {
                            geom_row = row;
                            rate_row = 0;
                            rebuildModeRows();
                        },
                        "Apply"});

        const auto& g = geoms[geom_row];
        const auto rates = table.rates(mode_row, g.first, g.second);
        if (rate_row >= static_cast<int>(rates.size())) rate_row = 0;
        std::vector<std::string> rate_labels;
        for (int r : rates) rate_labels.push_back(std::to_string(r) + " fps");
        rows.push_back({"Frame Rate", std::move(rate_labels), rate_row,
                        [&](int row) { rate_row = row; },
                        "Apply"});

        for (auto& row : captureRows()) rows.push_back(std::move(row));
        viewer.setOptions(std::move(rows));
    };

    // The mode a device opens in on its first Apply: L'+D 1280x720 at 30 fps. Where the device does not offer that (a USB 2.0
    // link tops out at 5 fps there), the fastest L'+D 1280x720 it has; failing
    // that the mode it is running, failing that the first it lists.
    constexpr int kDefaultWidth = 1280, kDefaultHeight = 720, kDefaultFps = 30;
    const auto pickStartRows = [&](int running) {
        mode_row = ImageMode::LD;
        geom_row = 0;
        rate_row = 0;
        const auto geoms = table.geometries(ImageMode::LD);
        const auto g = std::find(geoms.begin(), geoms.end(),
                                 std::make_pair(kDefaultWidth, kDefaultHeight));
        if (g != geoms.end()) {
            geom_row = static_cast<int>(g - geoms.begin());
            const auto rates = table.rates(ImageMode::LD, kDefaultWidth, kDefaultHeight);
            const auto r = std::find(rates.begin(), rates.end(), kDefaultFps);
            rate_row = r != rates.end() ? static_cast<int>(r - rates.begin()) : 0;   // highest first
            return;
        }
        if (table.empty(mode_row)) {
            for (int i = 0; i < 3; ++i)
                if (!table.empty(static_cast<ImageMode>(i))) { mode_row = static_cast<ImageMode>(i); break; }
        }
        if (running < 0) return;
        for (ImageMode kind : {ImageMode::LD, ImageMode::LRD}) {
            const auto& opts = table.options[static_cast<int>(kind)];
            const auto it = std::find_if(opts.begin(), opts.end(),
                                         [&](const ModeOption& o) { return o.id == running; });
            if (it == opts.end()) continue;
            mode_row = kind;
            const auto kgeoms = table.geometries(kind);
            geom_row = static_cast<int>(
                std::find(kgeoms.begin(), kgeoms.end(), std::make_pair(it->width, it->height)) -
                kgeoms.begin());
            const auto rates = table.rates(kind, it->width, it->height);
            rate_row = static_cast<int>(std::find(rates.begin(), rates.end(), it->fps) -
                                        rates.begin());
            break;
        }
    };

    // Open the candidate at `index`: the device picked in Devices, run from
    // Apply. Both faces are asked for their modes, one after the
    // other, and the device opens in the default mode (pickStartRows); the
    // rows then offer the rest, for the next Apply.
    const auto openDevice = [&](int index) -> bool {
        const auto& candidates = cndcam::knownUsbDeviceCandidates();
        if (index < 0 || static_cast<size_t>(index) >= candidates.size()) return false;
        const auto& candidate = candidates[index];
        bool opened = false;
        withSourceParked([&] {
            closeSource();
            viewer.setHardwareControls({});
            viewer.setSparseModeControls({});
            viewer.setOptions(captureRows());
            table = ModeTable{};
            backend.clear();
            device_serial.clear();
            opened_candidate = -1;

            // The module behind this row, by its serial. A row whose module is
            // not on the bus opens nothing: without this the backend would
            // take whichever module is there and show it under this row's name.
            const auto probed = cndcam::probeUsbDevices();
            const auto present = std::find_if(probed.begin(), probed.end(),
                [&](const cndcam::UsbDeviceInfo& d) {
                    return d.vid == candidate.vid && d.pid == candidate.pid;
                });
            if (present == probed.end()) {
                CNDCAM_LOG_ERROR("CND", cndcam::Status::Error(cndcam::StatusCode::DeviceNotFound,
                                     candidate.label + " is not connected").toString());
                return;
            }
            if (present->serial.empty()) {
                CNDCAM_LOG_WARN("CND", candidate.label << " reports no USB serial; with more than one "
                                "camera connected, the first one on the bus opens");
            }
            backend = candidate.backend;
            device_serial = present->serial;

            std::cout << "[CND] opening " << candidate.label
                      << (device_serial.empty() ? std::string() : " (serial " + device_serial + ")")
                      << '\n';
            if (linkSpeedMbps(candidate) > 480) {
                if (auto probe = cndcam::createStereoRawSource(backend)) {
                    cndcam::StereoOpenParams params;
                    params.left_serial = device_serial;
                    if (probe->openDevice(params).ok()) { collectModes(*probe, table); probe->close(); }
                }
            }
            cam = cndcam::createDepthCamera(backend);
            cndcam::OpenParams params;
            params.serial = device_serial;
            if (cam && cam->openDevice(params).ok()) collectModes(*cam, table);
            else cam.reset();

            restrictToUsb2Modes(table, candidate);
            {
                const auto model = candidate.pid == 0xd110 ? cndcam::DeviceModel::CND110
                                                           : cndcam::DeviceModel::CND100;
                const DepthDisplayRange range =
                    depthDisplayRange(cndcam::getProductProfile(model).baseline_m);
                viewer.setDepthRange(range.min_m, range.max_m);
                std::cout << "[CND] depth display range: " << range.min_m << " .. "
                          << range.max_m << " m\n";
            }

            int running = -1;
            auto* running_modes = cam ? cam->as<cndcam::ICaptureModeControl>() : nullptr;
            if (running_modes) running_modes->getCaptureMode(running);
            pickStartRows(running);
            rebuildModeRows();
            opened = openChosen();
            rebuildModeRows();
            if (!opened) {
                CNDCAM_LOG_WARN("CND", "failed to open " << candidate.label);
                closeSource();
                backend.clear();
                device_serial.clear();
                return;
            }
            opened_candidate = index;
            viewer.setWindowTitle(windowTitle(candidate));
            std::cout << "[CND] streaming " << candidate.label << '\n';
        });
        return opened;
    };

    // What Apply asked for, run once the frame it was pressed in is done: the
    // open blocks the GUI thread for the seconds the module takes to stream.
    enum class Job { None, OpenDevice, ApplyMode };
    Job job = Job::None;
    // The job waits one pass, so the frame that shows "Opening..." is drawn
    // before the open holds the GUI thread.
    bool job_shown = false;

    const auto candidateLabel = [](int index) {
        const auto& candidates = cndcam::knownUsbDeviceCandidates();
        return index >= 0 && static_cast<size_t>(index) < candidates.size()
                   ? candidates[index].label : std::string("device");
    };

    // The rows come from a bus scan in a fixed order, so the list keeps
    // following the bus after a pick: an unplug reads "(not connected)".
    cndcam::viewer::DeviceSelector devices{buildDeviceEntries, [&](int index) {
        picked_candidate = index;
        std::cout << "[CND] " << candidateLabel(index) << " selected (not applied yet)\n";
    }};
    devices.refresh_while_selected = true;
    viewer.setDeviceSelector(std::move(devices));

    viewer.setActions({
        {"Apply", [&] {
             if (job != Job::None) return;
             if (picked_candidate >= 0 && picked_candidate != opened_candidate) {
                 job = Job::OpenDevice;
             } else if (!backend.empty()) {
                 job = Job::ApplyMode;
             } else {
                 CNDCAM_LOG_WARN("CND", "pick a device before applying");
                 return;
             }
             job_shown = false;
             viewer.setOverlayText("Opening...");
         }},
        {"Save Frame", {}, "Capture",
         [&] { return streaming && viewer.currentView() != cndcam::viewer::ImageViewer::View::View3D; },
         "Color",
         [&](int count) {
             std::lock_guard<std::mutex> lock(save_mutex);
             frame_run = SaveRun{};
             frame_run.active = true;
             frame_run.eye = frame_eye_row;
             frame_run.rectified = streaming_mode != ImageMode::LR;
             frame_run.target = capture::saveTarget(frame_name, count);
         }},
        {"Save Depth", {}, "Capture",
         [&] {
             return streamingHasDepth() &&
                    viewer.currentView() != cndcam::viewer::ImageViewer::View::View3D;
         },
         "Depth",
         [&](int count) {
             std::lock_guard<std::mutex> lock(save_mutex);
             depth_run = SaveRun{};
             depth_run.active = true;
             depth_run.format = depth_format_row == 1 ? capture::DepthFormat::Csv
                                                      : capture::DepthFormat::Raw;
             depth_run.target = capture::saveTarget(depth_name, count);
         }},
    });
    viewer.setTextFields({
        {"Frame Name", "", "empty: frame_<time>_<eye>",
         [&](const std::string& text) { frame_name = text; }, "Save Frame"},
        {"Depth Name", "", "empty: frame_<time>_depth_<W>x<H>",
         [&](const std::string& text) { depth_name = text; }, "Save Depth"},
    });
    viewer.setOptions(captureRows());

    {
        cndcam::viewer::SessionBar tabs;
        tabs.tab_preview = true;
        tabs.tab_3d = true;
        tabs.tab_sparse = true;
#ifdef USB_VIEWER_RECALIBRATION
        tabs.tab_calibration = true;
#endif
        tabs.tab_validation = true;
        // CND shows every mode on 2D; Preview stays shut.
        tabs.preview_enabled = [] { return false; };
        tabs.view3d_enabled = [&] { return streamingHasDepth(); };
        ctx.setTabs(std::move(tabs));
    }
    const auto updateLog = [&] {
        cndcam::StereoStreamInfo stream;
        auto* stream_info = cam ? cam->as<cndcam::IStereoStreamInfo>()
                          : raw ? raw->as<cndcam::IStereoStreamInfo>() : nullptr;
        const bool have_stream = streaming && stream_info && stream_info->streamInfo(stream);
        load.sample();
        bool temperature_valid = false;
        double temperature_c = 0.0;
        {
            std::lock_guard<std::mutex> lock(sensor_mutex);
            temperature_valid = sensor_reading.temperature_valid;
            temperature_c = sensor_reading.temperature_c;
        }
        auto sections = infoPanel(have_stream, stream, sensor_rate, show_rate,
                                  viewer_mb_valid, viewer_mb, load,
                                  temperature_valid, temperature_c);
        viewer.setPreviewPanel(sections);
        viewer.setView2DPanel(std::move(sections));
        viewer.setModuleTemperature(temperature_valid ? temperature_c : std::numeric_limits<double>::quiet_NaN());
    };

    // The worker: block in grab(), publish the newest frame, repeat.
    std::thread worker([&] {
        cndcam::Frame f;
        cndcam::StereoFrame s;
        std::chrono::steady_clock::time_point sensors_read{};
        for (;;) {
            std::shared_ptr<cndcam::IDepthCamera> c;
            std::shared_ptr<cndcam::IStereoRawSource> r;
#ifdef USB_VIEWER_RECALIBRATION
            std::shared_ptr<cndcam::LiveRectification> link;
#endif
            {
                std::unique_lock<std::mutex> lock(source_mutex);
                source_cv.wait(lock, [&] {
                    return !worker_running || (grab_allowed && (cam || raw));
                });
                if (!worker_running) return;
                c = cam;
                r = raw;
#ifdef USB_VIEWER_RECALIBRATION
                link = chip_link;
#endif
                in_grab = true;
            }
            bool ok = false;
            cndcam::Status grab_status;
            cndcam::Frame published;
            if (c) {
                grab_status = c->grabFrame(f);
                ok = grab_status.ok();
                if (ok) published = std::move(f);
#ifdef USB_VIEWER_RECALIBRATION
                if (ok && link && link->wantsFrame() && !published.color_right.empty())
                    link->offer(published.color, published.color_right, link->correction());
#endif
            } else if (r) {
                grab_status = r->grabFrame(s);
                ok = grab_status.ok();
                if (ok) {
                    published.holder = s.holder;
                    published.copyCaptureMetaFrom(s);
                    published.color = s.left;
                    published.color_right = s.right;
                }
            }
            const auto now = std::chrono::steady_clock::now();
            if (ok && now - sensors_read >= std::chrono::seconds(1)) {
                SensorReading sensors = c ? readSensors(*c) : readSensors(*r);
                sensors_read = now;
                std::lock_guard<std::mutex> lock(sensor_mutex);
                sensor_reading = std::move(sensors);
            }
            {
                std::lock_guard<std::mutex> lock(source_mutex);
                in_grab = false;
            }
            source_cv.notify_all();
            if (!ok) {
                int64_t expected = 0;
                if (failing_since_ns.compare_exchange_strong(
                        expected, static_cast<int64_t>(logstrip::steadyNowNs())))
                    CNDCAM_LOG_WARN("CND", "grab failing: " << grab_status.toString());
                // Not straight back into a grab that has just failed: a device
                // that is gone fails at once, and this would spin.
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            failing_since_ns = 0;
            serviceSaves(published);
            {
                std::lock_guard<std::mutex> lock(frame_mutex);
                latest = std::move(published);
                latest_ready = true;
            }
            viewer.notifyFrame();
        }
    });

    // Grabs failing for this long send the GUI to the bus to ask whether the
    // device is still there. A stream start alone takes about 4 s to its
    // first frame, so failures are not a disconnect by themselves.
    constexpr int64_t kFailingCheckNs = 1'000'000'000;
    int64_t last_bus_check_ns = 0;

    SessionEnd end = SessionEnd::Switch;
    while (true) {
        cndcam::Frame show;
        bool have = false;
        {
            std::lock_guard<std::mutex> lock(frame_mutex);
            if (latest_ready) {
                show = std::move(latest);
                latest_ready = false;
                have = true;
            }
        }
        if (have) {
            sensor_rate.add(show);
            show_rate.tick(logstrip::steadyNowNs());
            viewer.update(show);
            if (++memory_frames == kMemoryReportAfter) {
                viewer_mb = logstrip::deviceMb(viewer.memoryUsage());
                viewer_mb_valid = true;
            }
        }
        updateLog();
        if (gain_rows_pending && (cam || raw)) {
            bool known = false;
            {
                std::lock_guard<std::mutex> lock(sensor_mutex);
                known = !sensor_reading.sensors.empty();
            }
            if (known) {
                viewer.setHardwareControls(cam ? usbHardwareControls(*cam) : usbHardwareControls(*raw));
                gain_rows_pending = false;
            }
        }

        // A device that keeps failing and is no longer on the bus is gone.
        const int64_t failing = failing_since_ns.load();
        const int64_t now_ns = static_cast<int64_t>(logstrip::steadyNowNs());
        if (streaming && failing != 0 && now_ns - failing > kFailingCheckNs &&
            now_ns - last_bus_check_ns > kFailingCheckNs) {
            last_bus_check_ns = now_ns;
            const auto& candidates = cndcam::knownUsbDeviceCandidates();
            bool present = false;
            if (opened_candidate >= 0 && static_cast<size_t>(opened_candidate) < candidates.size()) {
                const auto& want = candidates[opened_candidate];
                // The module that is open, not just one of its model.
                for (const auto& d : cndcam::probeUsbDevices())
                    if (d.vid == want.vid && d.pid == want.pid &&
                        (device_serial.empty() || d.serial == device_serial))
                        present = true;
            }
            if (!present) {
                CNDCAM_LOG_WARN("CND", candidateLabel(opened_candidate)
                          << " is no longer connected; closing it");
                withSourceParked([&] { closeSource(); });
                backend.clear();
                device_serial.clear();
                opened_candidate = -1;
                viewer.setHardwareControls({});
                viewer.setSparseModeControls({});
                viewer.setOptions(captureRows());
                viewer.setOverlayText("");
                ctx.setStatus("Not connected");
            }
        }
        ctx.streaming = streaming;
        // The About window's Device section: the module this session streams,
        // whichever face (depth camera or stereo source) has it open. Both read
        // their serial and firmware once, at open, so asking costs nothing.
        {
            std::vector<cndcam::viewer::InfoRow> rows;
            if (streaming) {
                cndcam::IDeviceInfo* info = cam ? cam->as<cndcam::IDeviceInfo>()
                                          : raw ? raw->as<cndcam::IDeviceInfo>() : nullptr;
                char serial[128] = {};
                char firmware[256] = {};
                if (!info || !info->getSerialNumber(serial, sizeof(serial))) serial[0] = '\0';
                if (!info || !info->getFirmwareVersion(firmware, sizeof(firmware))) firmware[0] = '\0';
                rows.push_back({"Camera", candidateLabel(opened_candidate), {}});
                rows.push_back({"Serial", serial, {}});
                rows.push_back({"Firmware", firmware, {}});
            }
            ctx.setDeviceInfo(std::move(rows));
        }

        if (!viewer.spinOnce()) { end = SessionEnd::WindowClosed; break; }
        if (ctx.switchRequested()) { end = SessionEnd::Switch; break; }

        if (job != Job::None && !job_shown) {
            job_shown = true;   // drawn by the next spinOnce(); open after it
        } else if (job != Job::None) {
            bool ok = false;
            if (job == Job::OpenDevice) {
                ok = openDevice(picked_candidate);
            } else {
                withSourceParked([&] {
                    ok = openChosen();
                    if (!ok) CNDCAM_LOG_WARN("CND", "could not apply that mode");
                    rebuildModeRows();
                });
            }
            ctx.setStatus(ok ? std::string() : std::string("Fail"));
            if (ok) {
                // Up until the new stream's first frame; one of the old stream
                // still waiting here would take it down early.
                {
                    std::lock_guard<std::mutex> lock(frame_mutex);
                    latest_ready = false;
                }
                viewer.hideOverlayOnFrame();
            } else {
                viewer.setOverlayText("");
            }
            job = Job::None;
        }
    }

    {
        std::lock_guard<std::mutex> lock(source_mutex);
        worker_running = false;
    }
    source_cv.notify_all();
    worker.join();

    // Hand the module back the way the next user expects to find it: AE on,
    // whatever exposure and gain were set by hand here.
    if (cam) {
        if (auto* e = cam->as<cndcam::IExposureControl>()) e->setAutoExposure(true);
    } else if (raw) {
        if (auto* e = raw->as<cndcam::IExposureControl>()) e->setAutoExposure(true);
    }
    // The panel's callbacks point into the camera about to go.
    viewer.setSparseModeControls({});
    closeSource();
    ctx.streaming = false;
    return end;
}

} // namespace cndcam_viewer
