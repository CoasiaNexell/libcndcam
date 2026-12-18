// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam-viewer's CNS session: a CNS stereo module over GMSL (or a saved image
// pair), rectified and given depth on the host.
// [physical camera / image pair] -> [cndcam::Rectifier] -> [cndcam::ICalcDepth] -> [cndcam::viewer::ImageViewer]
//
// See runCnsSession() for how it runs. ISP presets with older root names still
// load; ISP keys that moved to the module profile are read and dropped, with a
// warning.
#include "cndcam/logging.hpp"
#include "session.hpp"

#include "cndcam/build_config.hpp"
#if CNDCAM_WITH_SWISP
#include "cndcam/isp_config_io.hpp"
#endif
#include "cndcam/calc_depth_factory.hpp"
#include "cndcam/calib_store.hpp"
#include "cndcam/gmsl_device_probe.hpp"
#include "cndcam/rectify.hpp"
#include "cndcam/rectify_params.hpp"
#include "cndcam/factory.hpp"
#include "cndcam/stereo_pipeline.hpp"
#include "cndcam/image_viewer.hpp"
#include "cndcam/stereo_capabilities.hpp"
#include "cndcam/v4l2_device_probe.hpp"
#include "capture_save.hpp"
#include "view_helpers.hpp"
#include "file_replay_source.hpp"
#ifdef CNDCAM_VIEWER_WITH_SWISP
#include "nexell/swisp/session.hpp"
#endif

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#if defined(CNDCAM_DEMO_PROFILE_CUDA) || defined(CNDCAM_VIEWER_CNS_CUDA)
#include <cuda_runtime_api.h>
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <charconv>
#include <condition_variable>
#include <deque>
#include <functional>
#include <initializer_list>
#include <memory>
#include <fstream>
#include <iostream>
#include <limits>
#include <mutex>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <unistd.h>

// The Capture section's saves (names, writers, the writer thread) live in
// capture_save.hpp, shared with the CND session.
using namespace capture;
// The Log strip's smoothing, processor load and value format, shared with
// the CND session in view_helpers.hpp.
using namespace logstrip;

namespace {

// Stage times from the stamps in StereoCaptureMeta (capture thread) and Frame
// (pipeline), plus this loop's hand-off to the viewer.
//
// Per-eye stages are the LEFT eye's, not the two summed. The eyes are captured
// by a thread each and their work overlaps, so adding the two would count the
// same wall clock twice; the right eye is doing the same work at the same
// time, within microseconds of the same exposure.
//
// The rate is the one that says something on its own: how often a result
// reaches the screen.
struct PreviewTiming {
    // isp covers the whole GPU pass for one eye -- upload, the kernel and the
    // read back. They were three numbers while the upload was 12 ms; with a
    // zero-copy input it is 0 and the read back is optional, so one number for
    // "what the capture did with the frame" says as much and reads faster.
    StageMs isp;
    // Two ends, because the two views are fed from different places: Preview
    // gets the raw pair from the pipeline worker as soon as it is captured,
    // while 2D waits for the depth engine and goes out from the GUI loop.
    StageMs rectify, depth, show, preview_total, total;
    RateHz pair_rate;    // Pairs handed to the GUI loop: what Preview shows.
    RateHz depth_rate;   // Depth results handed to the GUI loop: what 2D shows.
};

#ifdef CNDCAM_DEMO_PROFILE
// Travels with one frame through both workers and the latest-frame mailbox.
struct FrameProfile {
    double grab_ms = 0.0, rectify_ms = 0.0, queue_ms = 0.0, depth_ms = 0.0, gpu_wait_ms = 0.0;
    uint64_t queued_ns = 0;
    bool cuda = false;
};
#endif

// The buffers each part allocated, for the Log strip's Memory Usage: GPU
// (device) memory per part. On Jetson that comes out of the same DRAM as the
// host. Only the pipeline's own buffers -- not the process total: TensorRT's
// weights and activations, library code and the CUDA and GL drivers' own
// memory are not in it.
struct MemoryMb {
    bool source_valid = false, pipeline_valid = false;
    double source = 0.0, rectify = 0.0, depth = 0.0, viewer = 0.0;
};

void measureSource(cndcam::IStereoRawSource* source, MemoryMb& m) {
    auto* report = source ? source->as<cndcam::IMemoryReport>() : nullptr;
    m.source = report ? deviceMb(report->memoryUsage()) : 0.0;
    m.source_valid = true;
}

void measurePipeline(const cndcam::StereoPipeline& pipeline,
                     const cndcam::viewer::ImageViewer& viewer, MemoryMb& m) {
    m.rectify = m.depth = 0.0;
    for (const cndcam::MemoryItem& item : pipeline.memoryUsage()) {
        if (item.host) continue;
        (item.name.rfind("rectify", 0) == 0 ? m.rectify : m.depth) +=
            static_cast<double>(item.bytes) / kMb;
    }
    m.viewer = deviceMb(viewer.memoryUsage());
    m.pipeline_valid = true;
}

// Sensor: what the stream was opened as, and the rate the sensor actually
// delivers. The rate comes from the driver's own stamps -- frames counted by
// the V4L2 sequence over the time between their timestamps -- so a frame the
// pipeline was too busy to pick up still counts, and the number is the
// sensor's rather than this loop's. Over a second at a time; the timestamps
// are on the VI's own clock, which is fine for a difference.
struct SensorInfo {
    bool have_stream = false;
    cndcam::StereoStreamInfo stream;
    double fps = -1.0;   // -1 until a second has gone by.
    // The camera board's temperature (IStereoBoardTemperature), read once a
    // second while pairs arrive: a CS board has the sensor, an ES board none.
    bool   temperature_valid = false;
    double temperature_c = 0.0;
    std::chrono::steady_clock::time_point temperature_read{};
    cndcam::StatusCode temperature_failure = cndcam::StatusCode::Ok;   // the last one logged

    void reset() { *this = SensorInfo{}; }

    // A read failing other than for want of a sensor is logged once, and
    // again only when the reason changes.
    void readTemperature(cndcam::IStereoRawSource* source) {
        const auto now = std::chrono::steady_clock::now();
        if (now - temperature_read < std::chrono::seconds(1)) return;
        temperature_read = now;
        auto* t = source ? source->as<cndcam::IStereoBoardTemperature>() : nullptr;
        if (!t) {
            temperature_valid = false;
            return;
        }
        const cndcam::Result<double> r = t->boardTemperature();
        temperature_valid = r.ok();
        if (r.ok()) {
            temperature_c = r.value();
            temperature_failure = cndcam::StatusCode::Ok;
        } else if (r.code() != temperature_failure) {
            temperature_failure = r.code();
            if (r.code() != cndcam::StatusCode::NotSupported)
                CNDCAM_LOG_WARN("CNS", "Board temperature: " << r.message());
        }
    }

    void add(const cndcam::StereoCaptureMeta& c) {
        if (!c.valid || c.left_timestamp_ns == 0) return;
        // A sequence going backwards is a reopened stream; a gap of seconds is
        // one that stalled. Either way the window starts again.
        if (start_ts_ == 0 || c.left_sequence < start_seq_ ||
            c.left_timestamp_ns <= start_ts_ ||
            c.left_timestamp_ns - start_ts_ > 5'000'000'000ull) {
            start_ts_ = c.left_timestamp_ns;
            start_seq_ = c.left_sequence;
            return;
        }
        const double seconds = (c.left_timestamp_ns - start_ts_) / 1e9;
        if (seconds < 1.0) return;
        fps = static_cast<double>(c.left_sequence - start_seq_) / seconds;
        start_ts_ = c.left_timestamp_ns;
        start_seq_ = c.left_sequence;
    }

private:
    uint64_t start_ts_ = 0;
    uint64_t start_seq_ = 0;
};

double stampMs(uint64_t from_ns, uint64_t to_ns) {
    return (static_cast<double>(to_ns) - static_cast<double>(from_ns)) / 1e6;
}

// The Log strip for one view: each shows the stages its own image went
// through and the total for that image, so the number on screen is about the
// picture on screen.
//
// The total starts where the capture began waiting for the buffer, so it
// carries the wait for the sensor as well as the work. At 30 fps with room to
// spare the Preview total therefore sits near the frame period, and the 2D one
// adds rectification and the depth engine on top of it. The wait has no row
// of its own: the capture runs on its own thread, so it is idle time that
// grows as everything else gets faster rather than part of what a frame costs.
//
// The rows are there from the start with "-" until they have a number, so the
// strip does not reshuffle as the stream settles.
std::vector<cndcam::viewer::InfoSection> infoPanel(const SensorInfo& sensor,
                                                   const PreviewTiming& t, const MemoryMb& mem,
                                                   const ProcessorLoad& load, bool for_preview) {
    using cndcam::viewer::InfoRow;
    std::string resolution = "-";
    std::string pixel_format = "-";
    if (sensor.have_stream) {
        resolution = std::to_string(sensor.stream.width) + "x" + std::to_string(sensor.stream.height);
        if (!sensor.stream.pixel_format.empty()) pixel_format = sensor.stream.pixel_format;
    }

    // Named for what happens, not for what the code calls it: "kernel" and
    // "download" mean nothing to someone reading the screen.
    // isp: demosaic, black level, shading, statistics, and any copy.
    std::vector<InfoRow> stages = {{"ISP", infoValue(t.isp), {}}};
    if (!for_preview) {
        stages.push_back({"Rectify", infoValue(t.rectify), {}});
        stages.push_back({"Depth", infoValue(t.depth), {}});
    }
    const StageMs& total = for_preview ? t.preview_total : t.total;
    const RateHz& rate = for_preview ? t.pair_rate : t.depth_rate;

    std::vector<InfoRow> memory = {{"Source", infoValue(mem.source_valid, mem.source, "MB"), {}}};
    if (!for_preview) {
        memory.push_back({"Rectify", infoValue(mem.pipeline_valid, mem.rectify, "MB"), {}});
        memory.push_back({"Depth", infoValue(mem.pipeline_valid, mem.depth, "MB"), {}});
        memory.push_back({"Viewer", infoValue(mem.pipeline_valid, mem.viewer, "MB"), {}});
    }

    return {
        {"Sensor",
         {{"FPS", infoValue(sensor.fps >= 0.0, sensor.fps, "fps"), {}},
          {"Resolution", resolution, {}},
          {"Pixel Format", pixel_format, {}}}},
        {"Temperature",
         {{"", infoValue(sensor.temperature_valid, sensor.temperature_c, "C"), {}}}},
        {"Performance",
         {{"Total", infoValue(total), std::move(stages)},
          {"Framerate", infoValue(rate.primed(), rate.primed() ? rate.hz() : 0.0, "fps"), {}}}},
        {"Memory Usage", std::move(memory)},
        {"Processor Usage",
         {{"CPU", infoValue(load.cpu() >= 0.0, load.cpu(), "%"), {}},
          {"GPU", infoValue(load.gpu() >= 0.0, load.gpu(), "%"), {}}}},
    };
}

// The depth copy for a save: from the device on the zero-copy path, which only
// StereoPipeline can do. Everything else about saves is in capture_save.hpp.
bool takeDepthShot(const cndcam::Frame& frame, double baseline_m, DepthShot& shot) {
    if (!cndcam::StereoPipeline::copyDepthToHost(frame, shot.z) || shot.z.empty()) return false;
    describeDepthShot(frame, baseline_m, shot);
    return true;
}

bool nodeExists(const cv::FileNode& n) {
    return !n.empty() && !n.isNone();
}

// The capture nodes the CNS driver creates. A CND on the same board is a UVC
// camera with /dev/video nodes of its own, which this session cannot open.
constexpr int kCnsVideoNodes[] = {100, 101};

std::vector<cndcam::V4l2DeviceInfo> probeCnsCaptureNodes() {
    auto nodes = cndcam::probeV4l2CaptureDevices();
    nodes.erase(std::remove_if(nodes.begin(), nodes.end(),
                               [](const cndcam::V4l2DeviceInfo& d) {
                                   return std::find(std::begin(kCnsVideoNodes),
                                                    std::end(kCnsVideoNodes),
                                                    d.index) == std::end(kCnsVideoNodes);
                               }),
                nodes.end());
    return nodes;
}

// Backs the "Left Camera"/"Right Camera" pickers: GMSL/CSI nodes carry no
// USB VID:PID, so this just lists the CNS capture nodes by /dev path --
// which one is physically left or right is left to the user to know.
std::vector<cndcam::viewer::DeviceEntry> buildCameraDeviceEntries(int selected_device) {
    std::vector<cndcam::viewer::DeviceEntry> entries;
    for (const auto& dev : probeCnsCaptureNodes()) {
        std::string label = dev.path;
        if (!dev.card.empty()) label += " (" + dev.card + ")";
        entries.push_back({label, dev.index == selected_device});
    }
    return entries;
}

void printHelp(const char*) {
    std::cout
        << "Cameras and image pairs are picked in the Controls panel (Source: Device |\n"
        << "Image Pair), and so is the calibration (Calibration: EEPROM | File; an image\n"
        << "pair needs a file), and so is the depth engine (Depth Engine: SGBM | NSDNet,\n"
        << "with the SGBM matcher rows under it while SGBM is picked). Apply opens them.\n"
        << "\n"
        << "Tuning is cndcam_config.yaml (--config above for where it is looked for):\n"
        << "the NSDNet engine per baseline and rectified size, and the ISP preset per\n"
        << "baseline, if any. To tune, edit it.\n";
}

// The GMSL family's defaults: every ISP stage and loop as the module ships,
// from CnsGmslAdapter. open() starts from the source's own defaultOpenParams();
// these are the same values asked of the family, for the range checks, which run before there is a source to ask.
const cndcam::StereoOpenParams& sourceDefaults() {
    static const cndcam::StereoOpenParams defaults =
        cndcam::defaultStereoOpenParams(cndcam::DeviceFamily::CNS);
    return defaults;
}

#if CNDCAM_WITH_SWISP
// Linear light as an 8-bit sRGB value, and back: isp.ae.target is given the way
// a picture is looked at, the loop works in linear light. 0 stays 0.
int srgb8(float linear) {
    if (linear <= 0.0f) return 0;
    const double v = linear <= 0.0031308 ? 12.92 * linear
                                         : 1.055 * std::pow(linear, 1.0 / 2.4) - 0.055;
    return static_cast<int>(std::lround(std::min(v, 1.0) * 255.0));
}
float linearFromSrgb8(int value) {
    const double v = value / 255.0;
    return static_cast<float>(v <= 0.04045 ? v / 12.92 : std::pow((v + 0.055) / 1.055, 2.4));
}
#endif

// Every option the demo takes. The source, depth and viewer settings are held
// here with the demo's defaults; the sensor's loops and the ISP are held as
// changes to the source's own open parameters (open_edits). The Controls panel
// sets the depth engine and SGBM; an ISP preset adds open edits.
// The lens-distortion correction alone (LDC), for Preview: the calibration's
// own camera models with no rectifying rotation and the same matrix out as in,
// so what is straight in the scene comes out straight while each eye stays
// where its camera points. It is a Rectifier with R = I and P = K, which keeps
// the device path and the output slots the rectification already has.
//
// Built for the frame Preview is shown at, which need not be the window the
// calibration mode reads: the camera may run another sensor mode. The
// driver's windows are centred crops of one sensor frame at one scale (s5k3lu
// driver 1.6.2), so the same model holds with the principal
// point moved from the mode's read window to the frame's. A frame larger than
// the calibration's sensor frame is at another scale -- the unbinned 4000x3000
// -- and gets no model rather than a wrong one.
bool ldcParamsFor(const cndcam::StereoRectifyParams& calib, int sensor_w, int sensor_h,
                  int width, int height, cndcam::StereoRectifyParams& out) {
    if (width <= 0 || height <= 0 || calib.left.width <= 0 || calib.left.height <= 0) return false;
    if (sensor_w <= 0 || sensor_h <= 0) { sensor_w = calib.left.width; sensor_h = calib.left.height; }
    if (width > sensor_w || height > sensor_h) return false;
    // Where each window sits in the sensor frame: the mode's own read window,
    // and the centred one the frame came from.
    const bool have_read = calib.read[2] > 0 && calib.read[3] > 0;
    const double read_x = have_read ? calib.read[0] : (sensor_w - calib.left.width) * 0.5;
    const double read_y = have_read ? calib.read[1] : (sensor_h - calib.left.height) * 0.5;
    const double frame_x = (sensor_w - width) * 0.5;
    const double frame_y = (sensor_h - height) * 0.5;
    const auto moved = [&](cndcam::CameraIntrinsics c) {
        c.cx += read_x - frame_x;
        c.cy += read_y - frame_y;
        c.width = width;
        c.height = height;
        return c;
    };
    cndcam::StereoRectifyParams p;
    p.left = moved(calib.left);
    p.right = moved(calib.right);
    for (const auto* c : {&p.left, &p.right})
        if (c->cx <= 0.0 || c->cx >= width || c->cy <= 0.0 || c->cy >= height) return false;
    const auto setIdentity = [](double* m) {
        for (int i = 0; i < 9; ++i) m[i] = (i % 4 == 0) ? 1.0 : 0.0;
    };
    const auto setProjection = [](double* P, const cndcam::CameraIntrinsics& c) {
        for (int i = 0; i < 12; ++i) P[i] = 0.0;
        P[0] = c.fx; P[2] = c.cx; P[5] = c.fy; P[6] = c.cy; P[10] = 1.0;
    };
    setIdentity(p.R1);
    setIdentity(p.R2);
    setProjection(p.P1, p.left);
    setProjection(p.P2, p.right);
    p.distortion_model = calib.distortion_model;
    p.baseline_m = calib.baseline_m;
    out = p;
    return true;
}

// The calibration a CNS module's own EEPROM holds, when it holds a usable one.
// False with `why` set otherwise: no EEPROM node, a blank part, or text that is
// not a calibration in the current format. A module has one calibration
// EEPROM; CameraSide::Left opens it.
// The module serial in one side's calibration EEPROM header, or empty when the
// part cannot be read or holds nothing valid. The header only: cheap.
std::string moduleSerial(cndcam::CameraSide side) {
    cndcam::CalibEeprom part;
    cndcam::CalibEepromInfo info;
    std::string why;
    if (!part.open(side, why) || !part.info(info) || !info.valid) return {};
    return info.serial;
}

cndcam::Status readModuleCalibration(cndcam::StereoCalibration& out, std::string& where) {
    cndcam::GmslEepromStore store;
    if (cndcam::Status st = store.openStore(cndcam::CameraSide::Left); !st.ok()) return st;
    std::string text;
    if (cndcam::Status st = store.loadDocument(text, out); !st.ok()) return st;
    where = store.location();
    return cndcam::Status::Ok();
}

struct DemoConfig {
    // source
    // The calibration file to use, the module's EEPROM not asked. Empty: the
    // module's EEPROM, and nothing else.
    std::string calib;
    cndcam::DeviceModel model = cndcam::DeviceModel::CNS100;
    // "auto": image_pair when both files are given, the model's own backend
    // when a camera is, synthetic otherwise. Anything else outranks the
    // backend --cam implies: the same two nodes can be driven by different
    // capture stacks.
    std::string stereo_backend = "auto";
    std::string left_file;
    std::string right_file;
    int cam_left = -1;
    int cam_right = -1;
    cndcam::StereoPipeline::ReferenceView rectify_reference =
        cndcam::StereoPipeline::ReferenceView::Left;
    bool swap_lr = false;

    // [left, right]; negative leaves that eye's sensor where it is. Gain as a
    // multiple of x1, exposure in us. Not open parameters: the demo writes
    // them to the sensors once the source is open.
    float gain_x[2] = {-1.0f, -1.0f};
    int exposure_us[2] = {-1, -1};

    // The sensor's loops and the ISP are not held here. open() starts from the
    // source's own defaultOpenParams(), and these are the changes the presets
    // and the command line made to them, in the order they were given -- so a
    // later layer wins, and a key no layer names stays as the source ships it,
    // including any stage the source gains later. applyOpenEdits() runs them.
    std::vector<std::function<void(cndcam::StereoOpenParams&)>> open_edits;
    // Whether isp.awb was given. A file asked for is passed on as it
    // is; the source's default one turns itself off where it cannot work.
    bool awb_set = false;

    // depth: the engine and everything it is configured with, except the
    // geometry, which comes from the calibration.
    std::string depth_backend = "nsdnet";
    cndcam::StereoParams stereo;

    // viewer
    // Preview shows the pair with the lens distortion corrected; this shows it
    // as the ISP delivered it instead.
    bool preview_raw = false;
};

using OpenEdit = std::function<void(cndcam::StereoOpenParams&)>;

// `base` with every change the presets and the command line made to it.
cndcam::StereoOpenParams applyOpenEdits(const DemoConfig& c, cndcam::StereoOpenParams base) {
    for (const OpenEdit& edit : c.open_edits) edit(base);
    return base;
}

// Preset reading. A key that is absent leaves the value alone, so a preset
// only has to say what it changes. A key that is not known is an error rather
// than skipped: a misspelt key would otherwise silently leave its default in
// place, which is the one mistake a preset file cannot show.
struct PresetReader {
    std::string path;
    bool ok = true;

    void fail(const std::string& what) {
        CNDCAM_LOG_WARN("CNS", path << ": " << what);
        ok = false;
    }

    // Unknown keys in `section`, which is named `name` for the message.
    void checkKeys(const cv::FileNode& section, const std::string& name,
                   std::initializer_list<const char*> known) {
        if (!nodeExists(section)) return;
        if (!section.isMap()) {
            fail("'" + name + "' must be a map");
            return;
        }
        for (auto it = section.begin(); it != section.end(); ++it) {
            const std::string key = (*it).name();
            if (std::find_if(known.begin(), known.end(),
                             [&](const char* k) { return key == k; }) == known.end())
                fail("unknown key '" + name + "." + key + "'");
        }
    }

    static bool has(const cv::FileNode& n, const char* key) {
        return nodeExists(n) && n.isMap() && nodeExists(n[key]);
    }
    // OpenCV's YAML reader keeps a trailing comment as part of an unquoted
    // string -- `disp_filter: none  # off` reads as "none  # off" -- which a
    // free-form key would then carry into the pipeline unnoticed. YAML's own
    // rule applies: a '#' after whitespace starts a comment.
    static std::string str(const cv::FileNode& v) {
        std::string s = (std::string)v;
        for (size_t i = 1; i < s.size(); ++i) {
            if (s[i] == '#' && std::isspace(static_cast<unsigned char>(s[i - 1]))) {
                s.erase(i);
                break;
            }
        }
        while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.pop_back();
        return s;
    }
    void get(const cv::FileNode& n, const char* key, int& out) {
        if (has(n, key)) out = (int)n[key];
    }
    void get(const cv::FileNode& n, const char* key, float& out) {
        if (has(n, key)) out = (float)n[key];
    }
    void get(const cv::FileNode& n, const char* key, double& out) {
        if (has(n, key)) out = (double)n[key];
    }
    void get(const cv::FileNode& n, const char* key, std::string& out) {
        if (has(n, key)) out = str(n[key]);
    }
    // 0/1 as the older presets write it, or on/off, true/false, yes/no.
    void get(const cv::FileNode& n, const char* key, bool& out) {
        if (!has(n, key)) return;
        const cv::FileNode v = n[key];
        if (!v.isString()) {
            out = (int)v != 0;
            return;
        }
        std::string s = str(v);
        std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return std::tolower(c); });
        if (s == "1" || s == "on" || s == "true" || s == "yes") out = true;
        else if (s == "0" || s == "off" || s == "false" || s == "no") out = false;
        else fail(std::string("'") + key + "' must be on or off, not '" + s + "'");
    }
    // A string that has to be one of two words, stored as a bool.
    void getChoice(const cv::FileNode& n, const char* key, const char* when_true,
                   const char* when_false, bool& out) {
        if (!has(n, key)) return;
        const std::string s = str(n[key]);
        if (s == when_true) out = true;
        else if (s == when_false) out = false;
        else fail(std::string("'") + key + "' must be " + when_true + " or " + when_false +
                  ", not '" + s + "'");
    }
    // A key the file has becomes a change to the open parameters, `set(p, v)`;
    // a key it does not have leaves them as they are.
    template <typename T, typename Set>
    void edit(const cv::FileNode& n, const char* key, std::vector<OpenEdit>& edits, Set set) {
        if (!has(n, key)) return;
        T v{};
        get(n, key, v);
        edits.push_back([v, set](cndcam::StereoOpenParams& p) { set(p, v); });
    }
    // The same for a two-word choice stored as a bool.
    template <typename Set>
    void editChoice(const cv::FileNode& n, const char* key, const char* when_true,
                    const char* when_false, std::vector<OpenEdit>& edits, Set set) {
        if (!has(n, key)) return;
        bool v = false;
        getChoice(n, key, when_true, when_false, v);
        edits.push_back([v, set](cndcam::StereoOpenParams& p) { set(p, v); });
    }
};

// An ISP preset (cndcam_config.yaml isp_presets): its `isp` section. Loads
// into `c` only if the whole file reads cleanly, so a preset that fails
// halfway leaves nothing of itself behind.
bool loadDemoPreset(const std::string& path, DemoConfig& c) {
    cv::FileStorage fs;
    try {
        fs.open(path, cv::FileStorage::READ);
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_WARN("CNS", path << ": " << e.what());
        return false;
    }
    if (!fs.isOpened()) return false;

    // cndcam_preset; gmsl_demo_preset, stereo_pipeline_preset and
    // stereo_params read the same.
    cv::FileNode root = fs["cndcam_preset"];
    if (!nodeExists(root)) root = fs["gmsl_demo_preset"];
    if (!nodeExists(root)) root = fs["stereo_pipeline_preset"];
    if (!nodeExists(root)) root = fs["stereo_params"];
    if (!nodeExists(root)) {
        CNDCAM_LOG_WARN("CNS", path << ": no cndcam_preset section");
        return false;
    }

    DemoConfig out = c;
    PresetReader r{path};
    // The sensor's keys used to be a section of their own; said plainly
    // rather than as an unknown key, since the fix is to move them.
    if (nodeExists(root["sensor"])) r.fail("'sensor' is now part of 'isp'; move its keys there");
    r.checkKeys(root, "cndcam_preset", {"sensor", "isp"});

    // The sensor's loops and controls sit in isp with the rest of the
    // picture's settings. gain/exposure set both eyes and the _l/_r keys then
    // one each, whatever order they are written in.
    const cv::FileNode isp = root["isp"];
    r.checkKeys(isp, "isp",
                {"auto_exposure", "auto_white_balance", "gain", "gain_l", "gain_r",
                 "exposure", "exposure_l", "exposure_r", "ae", "denoise", "fpn", "shading", "tone",
                 "sharpen", "ccm", "awb"});
    // Gain and exposure are the demo's, written to the sensors after open().
    // Everything else below is a change to the source's open parameters, made
    // only for the keys the file has.
    const cv::FileNode& sen = isp;
    if (PresetReader::has(sen, "gain")) out.gain_x[0] = out.gain_x[1] = (float)sen["gain"];
    r.get(sen, "gain_l", out.gain_x[0]);
    r.get(sen, "gain_r", out.gain_x[1]);
    if (PresetReader::has(sen, "exposure")) out.exposure_us[0] = out.exposure_us[1] = (int)sen["exposure"];
    r.get(sen, "exposure_l", out.exposure_us[0]);
    r.get(sen, "exposure_r", out.exposure_us[1]);

#if CNDCAM_WITH_SWISP
    using P = cndcam::StereoOpenParams;
    std::vector<OpenEdit>& E = out.open_edits;
    r.edit<bool>(sen, "auto_exposure", E, [](P& p, bool v) { p.isp.ae.enabled = v; });
    r.edit<bool>(sen, "auto_white_balance", E, [](P& p, bool v) { p.isp.awb.enabled = v; });

    // Keys that have no IspConfig field any more. Still read without error so
    // an older preset loads; said once each, and ignored.
    const auto moved = [&](const std::string& key, const char* where) {
        std::cerr << "[Demo] " << path << ": " << key << " is now the profile's (" << where
                  << "); ignored\n";
    };

    // The exposure loop's tuning. The target is an 8-bit sRGB value, as a
    // person reads it.
    const cv::FileNode ae = isp["ae"];
    r.checkKeys(ae, "isp.ae",
                {"target", "dark_ref", "dark_slope", "highlight_max", "clip_limit", "max_exposure",
                 "flicker", "ev", "speed", "roi"});
    const cv::FileNode roi = ae["roi"];
    r.checkKeys(roi, "isp.ae.roi", {"x", "y", "w", "h"});
    const auto aeInRange = [&r, &ae](const char* key, float lo, float hi) {
        if (!PresetReader::has(ae, key)) return;
        const float v = (float)ae[key];
        if (!(v >= lo && v <= hi)) {
            r.fail(std::string("'isp.ae.") + key + "' must be " + std::to_string(lo) + " .. " +
                   std::to_string(hi));
        }
    };
    aeInRange("target", 1.0f, 254.0f);
    // Keys of the exposure loop that was removed (2026-11-09). Still read
    // without error so an older preset loads; said once each, and ignored.
    for (const char* gone : {"dark_ref", "dark_slope", "highlight_max", "clip_limit"}) {
        if (PresetReader::has(ae, gone)) {
            std::cerr << "[Demo] " << path << ": isp.ae." << gone
                      << " belonged to the removed exposure loop; ignored\n";
        }
    }
    if (PresetReader::has(ae, "flicker")) {
        const int hz = (int)ae["flicker"];
        if (hz != 0 && hz != 50 && hz != 60) r.fail("'isp.ae.flicker' must be 0, 50 or 60");
    }
    // A value that rounds to the target already set leaves it exactly as it is
    // rather than at its 8-bit rounding.
    r.edit<int>(ae, "target", E, [](P& p, int v) {
        if (v != srgb8(p.isp.ae.target)) p.isp.ae.target = linearFromSrgb8(v);
    });
    // -1 is "the whole frame time the device allows": a ceiling above any
    // device's, which the device's own then applies under. 0 keeps the default.
    r.edit<int>(ae, "max_exposure", E, [](P& p, int v) {
        if (v != 0) p.isp.ae.exposure_max_us = v < 0 ? 1000000 : v;
    });
    r.edit<int>(ae, "flicker", E, [](P& p, int v) { p.isp.ae.flicker_hz = v; });
    // Ranges are the ISP's own to check (checkIspConfig), which says what it
    // changed when the source opens.
    r.edit<float>(ae, "ev", E, [](P& p, float v) { p.isp.ae.ev_stops = v; });
    r.edit<float>(ae, "speed", E, [](P& p, float v) { p.isp.ae.speed = v; });
    r.edit<float>(roi, "x", E, [](P& p, float v) { p.isp.ae.roi.x = v; });
    r.edit<float>(roi, "y", E, [](P& p, float v) { p.isp.ae.roi.y = v; });
    r.edit<float>(roi, "w", E, [](P& p, float v) { p.isp.ae.roi.w = v; });
    r.edit<float>(roi, "h", E, [](P& p, float v) { p.isp.ae.roi.h = v; });

    // One switch for the colour and the luma denoise.
    const cv::FileNode dn = isp["denoise"];
    r.checkKeys(dn, "isp.denoise",
                {"enabled", "luma", "strength", "radius", "chroma_strength", "chroma_radius",
                 "chroma_coarse"});
    r.edit<bool>(dn, "enabled", E, [](P& p, bool v) {
        p.isp.luma_nr.enabled = v;
        p.isp.chroma_nr.enabled = v;
    });
    r.editChoice(dn, "luma", "nlm", "bilateral", E, [](P& p, bool nlm) {
        p.isp.luma_nr.method = nlm ? cndcam::LumaNrMethod::Nlm : cndcam::LumaNrMethod::Bilateral;
    });
    r.edit<float>(dn, "strength", E, [](P& p, float v) { p.isp.luma_nr.strength = v; });
    r.edit<int>(dn, "radius", E, [](P& p, int v) { p.isp.luma_nr.radius = v; });
    r.edit<float>(dn, "chroma_strength", E, [](P& p, float v) { p.isp.chroma_nr.strength = v; });
    r.edit<int>(dn, "chroma_radius", E, [](P& p, int v) { p.isp.chroma_nr.radius = v; });
    r.edit<int>(dn, "chroma_coarse", E, [](P& p, int v) { p.isp.chroma_nr.coarse_radius = v; });
    if (nodeExists(isp["fpn"]))
        std::cerr << "[Demo] " << path << ": isp.fpn went with the FPN correction; ignored\n";

    // Lens shading: how much of the module's lens curve, and how far it may
    // lift a pixel (the curve itself is the module profile's).
    const cv::FileNode sh = isp["shading"];
    r.checkKeys(sh, "isp.shading",
                {"strength", "gain_limit", "high_gain_limit", "high_gain_from_x", "enabled", "limit"});
    r.edit<float>(sh, "strength", E, [](P& p, float v) { p.isp.shading.strength = v; });
    r.edit<float>(sh, "gain_limit", E, [](P& p, float v) { p.isp.shading.gain_limit = v; });
    r.edit<float>(sh, "high_gain_limit", E, [](P& p, float v) { p.isp.shading.high_gain_limit = v; });
    r.edit<float>(sh, "high_gain_from_x", E, [](P& p, float v) { p.isp.shading.high_gain_from_x = v; });
    // The keys of the shading before it moved to the profiles: said, not taken.
    if (PresetReader::has(sh, "enabled"))
        std::cerr << "[Demo] " << path << ": isp.shading.enabled is gone (strength 0 or gain_limit 1 "
                     "turns it off); ignored\n";
    if (PresetReader::has(sh, "limit"))
        std::cerr << "[Demo] " << path << ": isp.shading.limit is now isp.shading.gain_limit; ignored\n";

    const cv::FileNode tone = isp["tone"];
    r.checkKeys(tone, "isp.tone", {"curve", "gamma", "lift", "contrast", "toe_sigmas"});
    // A gamma with no curve named asks for the gamma curve;
    // a curve named, in either order, wins.
    r.edit<float>(tone, "gamma", E, [](P& p, float v) {
        p.isp.tone.gamma = v;
        p.isp.tone.curve = cndcam::ToneCurve::Gamma;
    });
    r.editChoice(tone, "curve", "srgb", "gamma", E, [](P& p, bool srgb) {
        p.isp.tone.curve = srgb ? cndcam::ToneCurve::Srgb : cndcam::ToneCurve::Gamma;
    });
    r.edit<float>(tone, "lift", E, [](P& p, float v) { p.isp.tone.lift = v; });
    r.edit<float>(tone, "contrast", E, [](P& p, float v) { p.isp.tone.contrast = v; });
    r.edit<float>(tone, "toe_sigmas", E, [](P& p, float v) { p.isp.tone.toe_sigmas = v; });

    const cv::FileNode shp = isp["sharpen"];
    r.checkKeys(shp, "isp.sharpen", {"profile", "strength", "gain_floor"});
    if (PresetReader::has(shp, "profile")) {
        const std::string v = PresetReader::str(shp["profile"]);
        if (v == "off") E.push_back([](P& p) { p.isp.sharpen.profile = cndcam::SharpenProfile::Off; });
        else if (v == "natural") E.push_back([](P& p) { p.isp.sharpen.profile = cndcam::SharpenProfile::Natural; });
        else if (v == "crisp") E.push_back([](P& p) { p.isp.sharpen.profile = cndcam::SharpenProfile::Crisp; });
        else r.fail("'isp.sharpen.profile' must be off, natural or crisp, not '" + v + "'");
    }
    r.edit<float>(shp, "strength", E, [](P& p, float v) { p.isp.sharpen.strength = v; });
    r.edit<float>(shp, "gain_floor", E, [](P& p, float v) { p.isp.sharpen.gain_floor = v; });

    // A calibration file to use instead of the module profile's, or off for
    // no white balance and no colour matrix.
    if (PresetReader::has(isp, "awb")) {
        const std::string v = PresetReader::str(isp["awb"]);
        if (v == "off") {
            E.push_back([](P& p) {
                p.isp.awb.enabled = false;
                p.isp.ccm.mode = cndcam::CcmMode::Off;
            });
        } else {
            E.push_back([v](P& p) { p.white_balance_calibration = v; });
        }
        out.awb_set = true;
    }
    const cv::FileNode ccm = isp["ccm"];
    r.checkKeys(ccm, "isp.ccm", {"mode", "matrix"});
    const char* kOwnMatrix = "awb_calibration -- a matrix of one's own is no longer taken";
    if (PresetReader::has(ccm, "mode")) {
        const std::string mode = PresetReader::str(ccm["mode"]);
        if (mode == "on") E.push_back([](P& p) { p.isp.ccm.mode = cndcam::CcmMode::Sensor; });
        else if (mode == "off") E.push_back([](P& p) { p.isp.ccm.mode = cndcam::CcmMode::Off; });
        else if (mode == "custom") moved("isp.ccm.mode custom", kOwnMatrix);
        else r.fail("'isp.ccm.mode' must be off or on, not '" + mode + "'");
    }
    if (PresetReader::has(ccm, "matrix")) moved("isp.ccm.matrix", kOwnMatrix);
#else
    // No SW ISP in this build: the ISP's keys have nothing to set. Said once,
    // so a preset written for a Jetson still loads.
    for (const char* key : {"auto_exposure", "auto_white_balance", "ae", "denoise", "fpn",
                            "shading", "tone", "sharpen", "ccm", "awb"}) {
        if (nodeExists(isp[key])) {
            std::cerr << "[Demo] " << path
                      << ": isp settings other than gain/exposure need the Nexell SW ISP, "
                         "which this build does not have; ignored\n";
            break;
        }
    }
#endif

    if (!r.ok) return false;
    c = out;
    return true;
}

// cndcam_config.yaml: which NSDNet engine and ISP preset each case uses. Only
// names files; what they set stays in them. See the comments
// in apps/config/cndcam_config.yaml.
struct ViewerConfig {
    struct Engine {
        int width = 0, height = 0;
        std::string file;
    };
    struct EngineGroup {
        double baseline_mm = 0.0;
        std::vector<Engine> sizes;
    };
    struct IspPreset {
        double baseline_mm = 0.0;
        std::string file;
    };
    std::string path;               // empty: no cndcam_config.yaml was found
    std::vector<EngineGroup> engines;
    std::vector<IspPreset> isp_presets;
};

// Groups more than this far from the calibration's baseline are not a match:
// an engine trained for another module gives wrong disparity, not a warning.
constexpr double kBaselineMatchMm = 15.0;

// The nearest group by baseline, or nullptr.
template <typename T>
const T* nearestBaseline(const std::vector<T>& groups, double baseline_m) {
    const T* best = nullptr;
    double best_d = kBaselineMatchMm;
    for (const T& g : groups) {
        const double d = std::fabs(g.baseline_mm - baseline_m * 1000.0);
        if (d <= best_d) { best = &g; best_d = d; }
    }
    return best;
}

// Reads `path` into `out`. False, with the reason printed, if it cannot be read
// or has a key it does not know; `out` is then left as it was.
bool loadViewerConfig(const std::string& path, ViewerConfig& out) {
    namespace fs = std::filesystem;
    cv::FileStorage fs_;
    try {
        fs_.open(path, cv::FileStorage::READ);
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_WARN("CNS", path << ": " << e.what());
        return false;
    }
    if (!fs_.isOpened()) {
        CNDCAM_LOG_WARN("CNS", path << ": cannot be read");
        return false;
    }
    const cv::FileNode root = fs_["cndcam_viewer_config"];
    if (!nodeExists(root)) {
        CNDCAM_LOG_WARN("CNS", path << ": no cndcam_viewer_config section");
        return false;
    }
    const fs::path dir = fs::path(path).parent_path();
    // Relative to the config's folder; empty stays empty (none).
    const auto resolve = [&dir](const std::string& file) -> std::string {
        if (file.empty()) return file;
        const fs::path f(file);
        return (f.is_absolute() ? f : (dir / f)).lexically_normal().string();
    };

    ViewerConfig c;
    c.path = path;
    PresetReader r{path};
    r.checkKeys(root, "cndcam_viewer_config",
                {"version", "startup", "depth_engines", "isp_presets"});
    int version = 1;
    r.get(root, "version", version);
    if (version != 1) r.fail("version " + std::to_string(version) + " is not known (1 is)");

    const cv::FileNode de = root["depth_engines"];
    r.checkKeys(de, "depth_engines", {"nsdnet"});
    const cv::FileNode ns = de["nsdnet"];
    r.checkKeys(ns, "depth_engines.nsdnet", {"engines"});

    const cv::FileNode groups = ns["engines"];
    if (nodeExists(groups) && !groups.isSeq()) r.fail("'depth_engines.nsdnet.engines' must be a list");
    else if (nodeExists(groups)) {
        for (const cv::FileNode& g : groups) {
            r.checkKeys(g, "depth_engines.nsdnet.engines[]", {"baseline_mm", "sizes"});
            ViewerConfig::EngineGroup group;
            r.get(g, "baseline_mm", group.baseline_mm);
            if (group.baseline_mm <= 0.0) r.fail("an engines entry needs baseline_mm");
            const cv::FileNode sizes = g["sizes"];
            if (!sizes.isSeq()) {
                r.fail("'sizes' must be a list");
                continue;
            }
            for (const cv::FileNode& e : sizes) {
                r.checkKeys(e, "sizes[]", {"width", "height", "file"});
                ViewerConfig::Engine engine;
                r.get(e, "width", engine.width);
                r.get(e, "height", engine.height);
                r.get(e, "file", engine.file);
                if (engine.width <= 0 || engine.height <= 0 || engine.file.empty()) {
                    r.fail("a sizes entry needs width, height and file");
                    continue;
                }
                engine.file = resolve(engine.file);
                group.sizes.push_back(std::move(engine));
            }
            c.engines.push_back(std::move(group));
        }
    }

    const cv::FileNode isp = root["isp_presets"];
    if (nodeExists(isp) && !isp.isSeq()) r.fail("'isp_presets' must be a list");
    else if (nodeExists(isp)) {
        for (const cv::FileNode& e : isp) {
            r.checkKeys(e, "isp_presets[]", {"baseline_mm", "file"});
            ViewerConfig::IspPreset entry;
            r.get(e, "baseline_mm", entry.baseline_mm);
            r.get(e, "file", entry.file);
            if (entry.baseline_mm <= 0.0 || entry.file.empty()) {
                r.fail("an isp_presets entry needs baseline_mm and file");
                continue;
            }
            entry.file = resolve(entry.file);
            c.isp_presets.push_back(std::move(entry));
        }
    }

    if (!r.ok) return false;
    out = std::move(c);
    return true;
}

#ifdef CNDCAM_DEMO_PRINT_SETTINGS
// Every key loadDemoPreset() reads, with its value in `c`, or for the sensor's
// loops and the ISP in `o` -- the open parameters the run would use. Booleans
// go out as 0/1, which is how cndcam_config.yaml spells them.
void writeSettings(cv::FileStorage& fs, const DemoConfig& c, const cndcam::StereoOpenParams& o) {
    const cndcam::StereoParams& p = c.stereo;
    const auto b = [](bool v) { return v ? 1 : 0; };

    fs << "cndcam_preset" << "{";
    fs << "source" << "{"
       << "model" << std::string(cndcam::toString(c.model))
       << "calib" << c.calib
       << "left" << c.left_file
       << "right" << c.right_file
       << "cam_left" << c.cam_left
       << "cam_right" << c.cam_right
       << "rectify_reference"
       << std::string(c.rectify_reference == cndcam::StereoPipeline::ReferenceView::Right
                          ? "right" : "left")
       << "swap" << b(c.swap_lr)
       << "}";
    fs << "isp" << "{";
#if CNDCAM_WITH_SWISP
    const cndcam::IspConfig& isp = o.isp;
    fs << "auto_exposure" << b(isp.ae.enabled)
       << "auto_white_balance" << b(isp.awb.enabled);
#endif
    fs << "gain_l" << c.gain_x[0]
       << "gain_r" << c.gain_x[1]
       << "exposure_l" << c.exposure_us[0]
       << "exposure_r" << c.exposure_us[1];
#if !CNDCAM_WITH_SWISP
    (void)o;   // The open parameters hold nothing else to write without an ISP.
#else
    fs << "ae" << "{"
       << "target" << srgb8(isp.ae.target)
       << "max_exposure" << isp.ae.exposure_max_us
       << "flicker" << isp.ae.flicker_hz
       << "ev" << isp.ae.ev_stops
       << "speed" << isp.ae.speed
       << "roi" << "{"
       << "x" << isp.ae.roi.x << "y" << isp.ae.roi.y
       << "w" << isp.ae.roi.w << "h" << isp.ae.roi.h
       << "}"
       << "}";
    // One switch for both, as it is read; the luma's stands for the pair.
    fs << "denoise" << "{"
       << "enabled" << b(isp.luma_nr.enabled)
       << "luma" << std::string(isp.luma_nr.method == cndcam::LumaNrMethod::Nlm ? "nlm" : "bilateral")
       << "strength" << isp.luma_nr.strength
       << "radius" << isp.luma_nr.radius
       << "chroma_strength" << isp.chroma_nr.strength
       << "chroma_radius" << isp.chroma_nr.radius
       << "chroma_coarse" << isp.chroma_nr.coarse_radius
       << "}";
    fs << "shading" << "{"
       << "strength" << isp.shading.strength
       << "gain_limit" << isp.shading.gain_limit
       << "high_gain_limit" << isp.shading.high_gain_limit
       << "high_gain_from_x" << isp.shading.high_gain_from_x
       << "}";
    fs << "tone" << "{"
       << "curve" << std::string(isp.tone.curve == cndcam::ToneCurve::Srgb ? "srgb" : "gamma")
       << "gamma" << isp.tone.gamma
       << "lift" << isp.tone.lift
       << "contrast" << isp.tone.contrast
       << "toe_sigmas" << isp.tone.toe_sigmas
       << "}";
    fs << "sharpen" << "{"
       << "profile" << std::string(isp.sharpen.profile == cndcam::SharpenProfile::Crisp     ? "crisp"
                                   : isp.sharpen.profile == cndcam::SharpenProfile::Natural ? "natural"
                                                                                            : "off")
       << "strength" << isp.sharpen.strength
       << "gain_floor" << isp.sharpen.gain_floor
       << "}";
    fs << "ccm" << "{"
       << "mode" << std::string(isp.ccm.mode == cndcam::CcmMode::Sensor ? "on" : "off")
       << "}";
    // Only a file given instead of the module profile's.
    if (!o.white_balance_calibration.empty()) fs << "awb" << o.white_balance_calibration;
#endif
    fs << "}";
    fs << "depth" << "{"
       << "backend" << c.depth_backend
       << "engine" << p.model_path
       << "model_input" << std::string(p.model_input_rgb ? "rgb" : "bgr")
       << "model_fit" << std::string(p.model_letterbox ? "letterbox" : "stretch")
       << "}";
    fs << "matcher" << "{"
       << "min_disparity" << p.min_disparity
       << "num_disparities" << p.num_disparities
       << "block_size" << p.block_size
       << "sgbm_mode" << p.sgbm_mode
       << "downscale" << p.downscale
       << "uniqueness_ratio" << p.uniqueness_ratio
       << "speckle_window_size" << p.speckle_window_size
       << "speckle_range" << p.speckle_range
       << "disp12_max_diff" << p.disp12_max_diff
       << "pre_filter_cap" << p.pre_filter_cap
       << "crop" << b(p.crop)
       << "disp_filter" << p.disp_filter
       << "wls_lambda" << p.wls_lambda
       << "wls_sigma" << p.wls_sigma
       << "conf_threshold" << p.conf_threshold
       << "}";
    fs << "}";
}

// Build with -DCNDCAM_DEMO_PRINT_SETTINGS=ON. What the source and the depth engine
// are about to be opened with: the preset keys, then what only a run decides.
void printSettings(const DemoConfig& c, const cndcam::StereoOpenParams& o,
                   const cndcam::StereoParams& p) {
    cv::FileStorage fs(".yml", cv::FileStorage::WRITE | cv::FileStorage::MEMORY);
    writeSettings(fs, c, o);
    std::cout << "[CNS] ---- settings ----\n" << fs.releaseAndGetString()
              << "open: " << o.width << "x" << o.height << " @" << o.fps
              << " sensor_mode " << o.sensor_mode
              << " left '" << o.left_serial << "' right '" << o.right_serial << "'"
              << " swap " << o.swap_lr << "\n"
              << "depth: " << p.width << "x" << p.height << " baseline " << p.baseline_m
              << " m fx " << p.left_intrinsics.fx << " fy " << p.left_intrinsics.fy
              << " cx " << p.left_intrinsics.cx << " cy " << p.left_intrinsics.cy << "\n"
              << "[CNS] ------------------\n";
}
#endif

// The range checks, run once on the merged result so a value from a preset is
// held to the same limits as one typed on the line. Checked before the
// calibration file and the depth engine are loaded, so a typo is reported
// rather than hidden behind whatever fails to load first.
//
// Refused rather than clamped. Silently correcting a number the user typed
// hides the typo and leaves them reading a picture they did not ask for, and
// these are hard to tell apart by eye once applied.
//
// `o` is the open parameters the presets and the line came to, over the
// source's defaults: the ISP's ranges are checked there, where they live.
bool validateConfig(const DemoConfig& c, const cndcam::StereoOpenParams& o) {
    bool ok = true;
    const auto check = [&](bool good, const char* what) {
        if (!good) {
            CNDCAM_LOG_ERROR("CNS", "Error: " << what);
            ok = false;
        }
    };
    // Negative is "not given" for gain and exposure; anything else is checked.
    // Both eyes under one message: isp.gain puts the same bad value in each.
    bool gain_ok = true;
    bool exposure_ok = true;
    for (int e = 0; e < 2; ++e) {
        if (c.gain_x[e] >= 0.0f && !(c.gain_x[e] >= 1.0f && c.gain_x[e] <= 64.0f)) gain_ok = false;
        if (c.exposure_us[e] == 0) exposure_ok = false;
    }
    check(gain_ok, "isp.gain must be 1 .. 64 (a multiple of x1).");
    check(exposure_ok, "isp.exposure must be a positive time in us.");
#if CNDCAM_WITH_SWISP
    // The source clamps out-of-range IspConfig values and says so; the demo
    // refuses them instead, so a typo is not quietly corrected.
    const cndcam::IspConfig& isp = o.isp;
    check(isp.luma_nr.strength >= 0.0f && isp.luma_nr.strength <= 3.0f,
          "isp.denoise.strength must be 0 .. 3.");
    check(isp.chroma_nr.strength >= 0.0f && isp.chroma_nr.strength <= 3.0f,
          "isp.denoise.chroma_strength must be 0 .. 3.");
    check(isp.tone.gamma >= 1.0f && isp.tone.gamma <= 3.0f,
          "isp.tone.gamma must be between 1.0 and 3.0.");
    check(isp.tone.lift >= 0.0f && isp.tone.lift <= 0.12f,
          "isp.tone.lift must be between 0.0 and 0.12.");
    check(isp.tone.contrast >= 0.0f && isp.tone.contrast <= 1.0f,
          "isp.tone.contrast must be between 0.0 and 1.0.");
#else
    (void)o;   // Nothing of the ISP's to check without one.
#endif
    return ok;
}

} // namespace


// The calibration's mode for what is about to be opened: the sensor mode and
// the size the rectifier will be fed, which is the camera's frame. Both, as the
// calibration tool matches them: a sensor mode alone would pick the full-window
// mode for a stream opened at another size, and that frame would then be fed
// to a model of another window. With no output size asked for, a read
// window that carries both its native mode and wide-read modes resolves to the
// native one -- if exactly one is native. Never a nearest match, and never the
// first of several: a calibration for another window looks right in the image
// and is not.
int pickCalibrationMode(const cndcam::StereoCalibration& cal, int sensor_mode,
                        int read_w, int read_h, int out_w, int out_h, std::string& why) {
    cndcam::CalibrationModeQuery q;
    q.sensor_mode = sensor_mode;
    if (read_w > 0 && read_h > 0) { q.read_w = read_w; q.read_h = read_h; }
    q.out_w = out_w; q.out_h = out_h;
    int index = cndcam::findCalibrationMode(cal, q);
    if (index == cndcam::kAmbiguousCalibrationMode && out_w <= 0) {
        int native = cndcam::kNoCalibrationMode;
        int natives = 0;
        for (std::size_t i = 0; i < cal.modes.size(); ++i) {
            cndcam::CalibrationModeQuery one = q;
            one.out_w = cal.modes[i].read[2];
            one.out_h = cal.modes[i].read[3];
            if (cal.modes[i].rect_width == one.out_w && cal.modes[i].rect_height == one.out_h &&
                cndcam::findCalibrationMode(cal, one) == static_cast<int>(i)) {
                native = static_cast<int>(i);
                ++natives;
            }
        }
        // Several native modes are a real ambiguity once the stream is known:
        // two windows of one size, and nothing to tell which the camera reads.
        // With nothing known at all -- a synthetic source names no sensor mode
        // and no size -- there is nothing to match against either way, and the
        // file's first native mode is as good an answer as any. Said, so it is
        // not mistaken for a match.
        const bool nothing_known = sensor_mode < 0 && (read_w <= 0 || read_h <= 0);
        if (natives == 1) {
            index = native;
        } else if (natives > 1 && nothing_known) {
            for (std::size_t i = 0; i < cal.modes.size(); ++i) {
                if (cal.modes[i].rect_width == cal.modes[i].read[2] &&
                    cal.modes[i].rect_height == cal.modes[i].read[3]) {
                    index = static_cast<int>(i);
                    break;
                }
            }
            std::cout << "[CNS] No sensor mode or size to match the calibration against; using"
                         " its first native mode\n";
        } else {
            index = natives > 1 ? cndcam::kAmbiguousCalibrationMode : cndcam::kNoCalibrationMode;
        }
    }
    // A file made before the sensor mode was recorded says -1 for it. Matching
    // such a mode by size alone is what the file can support, and only then.
    if (index == cndcam::kNoCalibrationMode && sensor_mode >= 0 && read_w > 0) {
        bool unknown_only = !cal.modes.empty();
        for (const auto& m : cal.modes) unknown_only = unknown_only && m.sensor_mode < 0;
        if (unknown_only) return pickCalibrationMode(cal, -1, read_w, read_h, out_w, out_h, why);
    }
    if (index < 0) {
        std::ostringstream m;
        m << (index == cndcam::kAmbiguousCalibrationMode ? "more than one mode fits"
                                                         : "no mode fits")
          << " sensor mode " << sensor_mode << ", " << read_w << "x" << read_h;
        if (out_w > 0) m << " -> " << out_w << "x" << out_h;
        m << ". The calibration carries: " << cndcam::describeCalibrationModes(cal);
        why = m.str();
    }
    return index;
}

namespace cndcam_viewer {

void printCnsHelp(const char* argv0) { printHelp(argv0); }


// The CNS session.
//   - the viewer is the shell's; the depth range is set on it from the
//     calibration's baseline;
//   - startup.cns in cndcam_config.yaml selects defaults and automatic opening;
//     Apply opens or reopens the panel's choices (reopenGmslSource, reopenFilePair);
//   - there are no command-line options: the panel picks the cameras, the
//     sensor mode, the calibration (EEPROM | File), the depth engine and, for
//     an image pair, the files and the Input Stage; cndcam_config.yaml names
//     the NSDNet engine per baseline and size and the ISP presets, if any;
//   - the model is cns100. It picks only the capture backend, which CNS100
//     and CNS101 share, and the product profile's fallback calibration; the
//     two modules are told apart by the baseline the calibration carries
//     (the NSDNet engine, the depth range);
//   - Apply reopens on the pass after the one it was pressed in, so
//     "Opening..." is drawn first, and the window waits on it; a failure
//     leaves "Fail" in the status line;
//   - capture failing for 5 s reads "Not connected", and the session closes
//     the camera;
//   - the session returns when another session is picked or the window
//     closes, its workers joined and its camera closed.
SessionEnd runCnsSession(SessionContext& ctx) {

    // The built-in defaults (see DemoConfig), then the Controls panel's depth
    // engine and SGBM rows on each Apply. There are no command-line options: tuning is cndcam_config.yaml.
    DemoConfig cfg;
    const auto& startup = ctx.startup.cns;
    cfg.depth_backend = startup.depth_engine;
    std::cout << "[CNS] Startup defaults: left_camera=" << startup.left_camera
              << " right_camera=" << startup.right_camera << " depth_engine=" << startup.depth_engine
              << " sensor_mode=" << startup.sensor_mode << " size=" << startup.width << 'x'
              << startup.height << " fps=" << startup.fps
              << " auto_apply=" << (startup.auto_apply ? "on" : "off") << '\n';
    cfg.open_edits.push_back([startup](cndcam::StereoOpenParams& p) {
        p.sensor_mode = startup.sensor_mode;
        p.width = startup.width;
        p.height = startup.height;
        p.fps = startup.fps;
    });

    // cndcam_config.yaml: the NSDNet engine and ISP preset for each case. A broken one is an error, as a broken preset is: what it names
    // would otherwise quietly not be used.
    ViewerConfig viewer_config;
    if (const std::string& config_path = ctx.viewer_config_path; !config_path.empty()) {
        if (!loadViewerConfig(config_path, viewer_config)) return SessionEnd::Failed;
        std::cout << "[CNS] Config: " << config_path << "\n";
    } else {
        std::cout << "[CNS] Config: none (no --config, no $CNDCAM_CONFIG, and no cndcam_config.yaml "
                     "beside the executable, in <prefix>/etc/cndcam or in the source tree)\n";
    }
    // The depth settings before the SGBM rows, which each Apply starts again
    // from so that switching engines does not carry SGBM values into NSDNet.
    const cndcam::StereoParams stereo_base = cfg.stereo;
    // The Image Pair fields; nothing opens until Apply, as for a camera.
    std::string pair_left;
    std::string pair_right;
    bool file_replay = false;
    // The image pair is already rectified (Input Stage: After Rectify): it
    // goes straight to depth, and Preview shows it as it is.
    bool replay_rectified = false;
    // What the presets and the line come to over the GMSL family's defaults --
    // the same ones the source starts from at open(), asked of the family
    // because there is no source yet. Checked and written from here.
    const cndcam::StereoOpenParams resolved_open = applyOpenEdits(cfg, sourceDefaults());
    if (!validateConfig(cfg, resolved_open)) return SessionEnd::Failed;

    const auto isNsdnet = [](const std::string& b) {
        return b == "nsdnet" || b == "ai" || b == "external";
    };

    // SGBM settings (the SGBM rows of the Controls panel, shown while SGBM is
    // picked). Each row is a choice of values; the first entry of each table
    // marked default is the start. Taken on Apply with the engine.
    static const char* const kSgbmModes[] = {"3way", "hh4", "sgbm"};
    static const double kSgbmDownscale[] = {1.0, 0.5};
    static const int kSgbmUniqueness[] = {5, 10, 12, 15};
    static const int kSgbmDisp12[] = {-1, 1, 2, 4};
    static const double kSgbmLambda[] = {4000.0, 8000.0, 9000.0, 16000.0};
    static const double kSgbmSigma[] = {1.0, 1.5, 1.6, 2.0};
    int sgbm_mode_row = 0;      // 3way
    int sgbm_downscale_row = 0; // 1
    int sgbm_uniq_row = 1;      // 10
    int sgbm_disp12_row = 1;    // 1
    int sgbm_wls_row = 0;       // on
    int sgbm_lambda_row = 1;    // 8000
    int sgbm_sigma_row = 1;     // 1.5
    // SGBM runs on the GPU in a build with the CUDA SGBM path, on the CPU
    // otherwise; the CUDA matcher has no WLS, so its rows go there.
    const bool sgbm_on_gpu = cndcam::sgbmCudaAvailable();
    // The SGBM matcher for the rows above, over the values the rows do not
    // offer, which are fixed.
    const auto applySgbmSettings = [&](cndcam::StereoParams& p) {
        p.min_disparity = 0;
        p.num_disparities = 96;
        p.block_size = 5;
        p.speckle_window_size = 100;
        p.speckle_range = 32;
        p.pre_filter_cap = 63;
        p.crop = true;
        p.conf_threshold = 0.0;
        p.sgbm_mode = kSgbmModes[sgbm_mode_row];
        p.downscale = kSgbmDownscale[sgbm_downscale_row];
        p.uniqueness_ratio = kSgbmUniqueness[sgbm_uniq_row];
        p.disp12_max_diff = kSgbmDisp12[sgbm_disp12_row];
        p.disp_filter = sgbm_wls_row == 0 ? "wls" : "none";
        p.wls_lambda = kSgbmLambda[sgbm_lambda_row];
        p.wls_sigma = kSgbmSigma[sgbm_sigma_row];
    };
    if (!isNsdnet(cfg.depth_backend)) applySgbmSettings(cfg.stereo);   // startup on SGBM


    // 1. Where the camera model comes from.
    //
    //    A CNS module that carries its own calibration is the authority for
    //    itself: it is the only arrangement where swapping cameras does not
    //    mean remembering to swap a file with them, so with no file named it is
    //    the camera about to be opened that is asked. A file named -- --calib, a preset's calib -- is
    //    used as it is and the module is not asked: naming one is choosing it.
    //
    //    The module is only asked when one is being opened. Saved image pairs
    //    or synthetic frames did not come from whatever happens to be plugged
    //    in, and its calibration would describe the wrong camera.
    //
    //    Read again on every reopen from the Controls panel, not just here: a
    //    different module carries its own calibration, and the file may have
    //    been rewritten since the last open.
    const bool opens_cns_camera = [&cfg] {
        if (!cfg.left_file.empty() && !cfg.right_file.empty()) return false;
        if (cfg.stereo_backend == "auto") return cfg.cam_left >= 0;
        return cfg.stereo_backend == "cns100" || cfg.stereo_backend == "cns101" ||
               cfg.stereo_backend == "cns_gmsl";
    }();
    //    There is no stand-in. A module whose EEPROM holds no usable
    //    calibration is an error, not a cue to take some other unit's: depth
    //    from another unit's calibration looks right and is wrong by that
    //    unit's difference, and nothing on screen would say so. A file is
    //    used only when one is named (--calib, Calibration: File).
    //
    //    Says why when there is none to use and logs nothing itself: the
    //    caller knows whether that ends what it was doing.
    const auto loadCalibration = [&cfg](bool cns_camera,
                                        cndcam::StereoCalibration& out) -> cndcam::Status {
        out = cndcam::StereoCalibration{};
        const std::string& path = cfg.calib;
        if (path.empty()) {
            if (!cns_camera)
                return cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                    "no calibration file named; images carry no calibration of their own, "
                    "so name the one they were taken with (Calibration File, or --calib)");
            std::string where;
            if (const cndcam::Status st = readModuleCalibration(out, where); !st.ok())
                return cndcam::Status::Error(st.code(),
                    "no usable calibration in the module's EEPROM (" + st.message() +
                    "); write one to the module, or set Calibration to File and name one",
                    st.systemCode());
            std::cout << "[CNS] Calibration from the module's own EEPROM (" << where
                      << "), serial " << out.identity.serial_num << "\n";
            return cndcam::Status::Ok();
        }

        std::error_code ec;
        if (!std::filesystem::is_regular_file(path, ec))
            return cndcam::Status::Error(cndcam::StatusCode::IoError,
                                         "no such calibration file '" + path + "'");
        std::string why;
        if (!cndcam::loadStereoCalibrationYaml(path, out, &why))
            return cndcam::Status::Error(cndcam::StatusCode::CalibError,
                                         "cannot load '" + path + "': " + why);
        // A file that says it is an estimate -- another unit's calibration
        // standing in -- keeps saying so.
        if (out.identity.source != cndcam::CalibrationSource::Estimated)
            out.identity.source = cndcam::CalibrationSource::HostFile;
        std::cout << "[CNS] Calibration loaded: " << path << "\n";
        return cndcam::Status::Ok();
    };
    cndcam::StereoCalibration calibration;
    // With nothing to open yet, a calibration that cannot be had here is not
    // the end: the camera applied later is asked again, its own EEPROM first.
    const bool opens_now = file_replay || !(cfg.stereo_backend == "auto");
    const cndcam::Status calibration_status = loadCalibration(opens_cns_camera, calibration);
    const bool have_calibration = calibration_status.ok();
    if (!have_calibration && (opens_now || opens_cns_camera || !cfg.calib.empty()))
        CNDCAM_LOG_ERROR("CNS", "Calibration: " << calibration_status.toString());
    if (!have_calibration && opens_now) return SessionEnd::Failed;

    const std::string& depth_backend = cfg.depth_backend;

    // 2. Build the stereo software-depth pipeline for one mode of the
    // calibration. The matcher, filter and nsdnet settings come from the
    // config as they are; only the geometry is the calibration's.
    //
    // Built here for the mode about to be opened, and again by every reopen
    // from the Controls panel: the pipeline refuses frames of any other size,
    // so a sensor mode switched without it left 2D and 3D on their last frame
    // while Preview carried on. The engine is rebuilt with it, since an engine
    // is made for one input size -- one file serves every mode today, but an
    // engine per resolution is coming.
    cndcam::StereoRectifyParams rectify_params;
    cndcam::StereoParams params;
    cndcam::StereoPipeline pipeline;
    pipeline.setReferenceView(cfg.rectify_reference);
    // The last buildPipeline() found no NSDNet engine for its mode: the camera
    // still opens, but Apply reports Fail, since the depth asked for is not there.
    bool engine_missing = false;
    const auto buildPipeline = [&](const cndcam::StereoCalibration& cal, int sensor_mode,
                                   int read_w, int read_h) {
        std::string why;
        cndcam::StereoRectifyParams rp;
        // The mode whose output is what it reads; a wide-read mode (a larger
        // read rectified to a smaller output) is not offered.
        const int mode = pickCalibrationMode(cal, sensor_mode, read_w, read_h, 0, 0, why);
        if (mode < 0 || !cndcam::expandCalibrationMode(cal, mode, rp)) {
            CNDCAM_LOG_ERROR("CNS", "Error: " << why);
            return false;
        }
        if (&cal != &calibration) calibration = cal;
        rectify_params = rp;

        // A mode the producer's QC failed, or never measured, still opens: whether
        // to refuse it is a product decision. Saying so is not optional.
        if (!rectify_params.qc.present)
            std::cout << "[CNS] Warning: this mode carries no QC result\n";
        else if (!rectify_params.qc.pass) {
            std::cout << "[CNS] Warning: this mode FAILED its QC";
            for (std::size_t i = 0; i < rectify_params.qc.failed.size(); ++i)
                std::cout << (i ? ", " : " (") << rectify_params.qc.failed[i];
            std::cout << (rectify_params.qc.failed.empty() ? "" : ")") << "\n";
        }

        // Say which model is in use and where it came from. The same fx from two
        // sources means different things, and a mismatch between the calibration
        // and the camera in front of it is invisible in the images.
        std::cout << "[CNS] Camera model: mode " << rectify_params.sensor_mode << ", reads "
                  << rectify_params.left.width << "x" << rectify_params.left.height << " at "
                  << rectify_params.read[0] << "," << rectify_params.read[1] << ", rectifies to "
                  << rectify_params.outputWidth() << "x" << rectify_params.outputHeight() << " fx "
                  << rectify_params.P1[0] << " baseline " << rectify_params.baseline_m << " m, from "
                  << cndcam::toString(rectify_params.identity.source) << "\n";

        params = cfg.stereo;
        const bool nsdnet_backend = isNsdnet(depth_backend);
        if (nsdnet_backend) {
            params.model_confidence_threshold = startup.depth_threshold;
            // The 3D viewer consumes the same Z16 depth frame as the 2D viewer.
            params.model_disparity_output = false;
            params.model_cuda_disparity_output = false;
        }
        // NSDNet's engine: cndcam_config.yaml's for this calibration's baseline and
        // this mode's rectified size, exactly.
        engine_missing = false;
        if (nsdnet_backend && params.model_path.empty()) {
            engine_missing = true;
            const int ow = rectify_params.outputWidth(), oh = rectify_params.outputHeight();
            const double mm = rectify_params.baseline_m * 1000.0;
            const auto* group = nearestBaseline(viewer_config.engines, rectify_params.baseline_m);
            const ViewerConfig::Engine* hit = nullptr;
            if (group)
                for (const auto& e : group->sizes)
                    if (e.width == ow && e.height == oh) hit = &e;
            if (!hit) {
                CNDCAM_LOG_ERROR("CNS", "Error: no NSDNet engine for " << ow << 'x' << oh << " at a "
                          << mm << " mm baseline"
                          << (viewer_config.path.empty() ? std::string(" (no cndcam_config.yaml)")
                              : !group ? " in " + viewer_config.path + " (no group within " +
                                             std::to_string(static_cast<int>(kBaselineMatchMm)) + " mm)"
                                       : " in " + viewer_config.path)
                          << "; add one there");
                return false;
            }
            std::error_code ec;
            if (!std::filesystem::is_regular_file(hit->file, ec)) {
                CNDCAM_LOG_ERROR("CNS", "Error: the engine cndcam_config.yaml names for " << ow << 'x' << oh
                          << " is not there: " << hit->file);
                return false;
            }
            params.model_path = hit->file;
            engine_missing = false;
            std::cout << "[CNS] Engine (cndcam_config.yaml, " << group->baseline_mm << " mm, " << ow << 'x'
                      << oh << "): " << hit->file << "\n";
        }
        if (nsdnet_backend) {
            // Match tutorial_stereo: normalize RGB input as (pixel/255 - mean) / std.
            params.model_mean_std_en = true;
            params.model_input_rgb = true;
            const double mean[] = {0.485, 0.456, 0.406};
            const double stddev[] = {0.229, 0.224, 0.225};
            for (int c = 0; c < 3; ++c) {
                params.model_mean[c] = mean[c];
                params.model_std[c] = stddev[c];
            }
        }
        params.width = rectify_params.outputWidth();
        params.height = rectify_params.outputHeight();
        params.baseline_m = rectify_params.baseline_m;
        params.left_intrinsics.fx = (rectify_params.P1[0] > 0) ? rectify_params.P1[0] : rectify_params.left.fx;
        params.left_intrinsics.fy = (rectify_params.P1[5] > 0) ? rectify_params.P1[5] : rectify_params.left.fy;
        params.left_intrinsics.cx = (rectify_params.P1[2] > 0) ? rectify_params.P1[2] : rectify_params.left.cx;
        params.left_intrinsics.cy = (rectify_params.P1[6] > 0) ? rectify_params.P1[6] : rectify_params.left.cy;

        auto depth_engine = cndcam::createCalcDepth(depth_backend);
        if (!depth_engine) {
            CNDCAM_LOG_ERROR("CNS", "Error: Depth backend '" << depth_backend
                      << "' is unavailable.");
            return false;
        }
        if (const auto pst = pipeline.openWithStatus(rectify_params, params, std::move(depth_engine)); !pst.ok()) {
            CNDCAM_LOG_ERROR("CNS", "Stereo pipeline init failed: " << pst.toString());
            return false;
        }
        std::cout << "[CNS] Stereo pipeline ready (baseline: " << pipeline.baseline() << " m)\n";
        // NSDNet depth has no holes (V4: fill 1.000), so Hole Fill has nothing to do.
        ctx.viewer.setHoleFillUnavailable(isNsdnet(depth_backend)
                                              ? "Off for NSDNet: its depth has no holes to fill."
                                              : "");
        std::cout << "[CNS] Rectify reference: "
                  << (cfg.rectify_reference == cndcam::StereoPipeline::ReferenceView::Right ? "right" : "left")
                  << '\n';
        std::cout << "[CNS] Depth Engine '" << depth_backend << "' initialized ("
                  << params.width << "x" << params.height
                  << ", num_disp=" << params.num_disparities << ", disp_filter=" << params.disp_filter << ")\n";
        return true;
    };

    // The mode for what is about to be opened. The rectifier is fed the frame
    // as captured, so its input is the open size.
    const int read_w = resolved_open.width;
    const int read_h = resolved_open.height;
    if (have_calibration && !buildPipeline(calibration, resolved_open.sensor_mode, read_w, read_h) &&
        opens_now)
        return SessionEnd::Failed;

    // 4. Configure stereo input entirely through IStereoRawSource. Cameras can
    // come from --cam at startup or be picked at runtime from the Left/Right
    // Camera lists in the Controls panel (see reopenGmslSource below).
    const cndcam::DeviceModel stereo_model = cfg.model;
    std::string stereo_backend = cfg.stereo_backend;
    if (!cfg.left_file.empty() && !cfg.right_file.empty()) {
        stereo_backend = "image_pair";
    } else if (stereo_backend == "auto") {
        // Nothing until a camera is picked in the panel and applied.
        stereo_backend.clear();
    }

    std::shared_ptr<cndcam::IStereoRawSource> stereo_source = file_replay
        ? makeFileReplaySource(false, std::string())
        : stereo_backend.empty() ? nullptr
        : (stereo_backend == "cns100" || stereo_backend == "cns101")
            ? cndcam::createStereoRawSource(stereo_model)
            : cndcam::createStereoRawSource(stereo_backend);
    if (!stereo_source && !stereo_backend.empty()) {
        CNDCAM_LOG_WARN("CNS", "Stereo backend '" << stereo_backend << "' is unavailable.");
        return SessionEnd::Failed;
    }
    // Whether stereo_source is a camera rather than saved images or a test
    // pattern, for the About window's Device section.
    bool source_is_camera = stereo_source && !file_replay &&
        (stereo_backend == "cns100" || stereo_backend == "cns101" || stereo_backend == "cns_gmsl");

    // The source's own defaults, then only what a preset or the command line
    // changed. Anything neither names -- including a stage the source adds
    // later -- stays as this source ships it. Run again when a camera picked
    // in the Controls panel replaces the source the demo started with: one
    // started without --cam is synthetic, whose defaults leave every stage
    // off.
    const float* gain_x = cfg.gain_x;
    const int* exposure_us = cfg.exposure_us;
    const bool manual_exposure = exposure_us[0] > 0 || exposure_us[1] > 0;
    const bool manual_gain = gain_x[0] > 0.0f || gain_x[1] > 0.0f;
    const auto resolveOpenParams = [&cfg, manual_exposure, manual_gain](
                                       const cndcam::IStereoRawSource& source,
                                       const std::string& usage = std::string()) {
        // The module profile installed with the SW ISP (an empty name; the
        // SW ISP lays /var/lib/nexell_swisp/overrides.yaml over it), and the
        // usage profile's isp_config over that: empty usage is the module's
        // own (module.yaml usage_profile).
        const cndcam::StereoOpenParams source_defaults =
            source.defaultOpenParamsFor(std::string(), usage);
        cndcam::StereoOpenParams p = applyOpenEdits(cfg, source_defaults);

        // What the demo decides on top of the presets and the line.
        //
        // A gain or exposure from the command line only stays if the exposure
        // loop leaves it alone, and it owns both while it runs: either one turns
        // the loop off.
#if CNDCAM_WITH_SWISP
        if ((manual_exposure || manual_gain) && p.isp.ae.enabled) {
            p.isp.ae.enabled = false;
            std::cout << "[CNS] " << (manual_exposure ? "exposure" : "gain")
                      << " given: auto exposure off\n";
        }
#endif
        // A calibration file given instead of the module profile's has to be
        // here; the source falls back to the profile's when none is given.
        if (!p.white_balance_calibration.empty() &&
            !std::ifstream(p.white_balance_calibration).good()) {
            std::cout << "[CNS] no " << p.white_balance_calibration
                      << " here (run from the repository root); using the module profile's\n";
            p.white_balance_calibration.clear();
        }
#if CNDCAM_WITH_SWISP
        if (p.isp.ae.target != source_defaults.isp.ae.target) {
            std::cout << "[CNS] auto exposure target " << srgb8(p.isp.ae.target)
                      << "/255 sRGB = linear " << p.isp.ae.target << "\n";
        }
#endif
        return p;
    };
    // With no source yet, the family's defaults; the first camera applied
    // replaces them with its own (sp_from_camera).
    cndcam::StereoOpenParams sp = stereo_source ? resolveOpenParams(*stereo_source)
                                                : applyOpenEdits(cfg, sourceDefaults());
    // Whether sp's stages came from a camera's defaults. Once they have, a
    // reopen keeps them, with whatever the Sensor Options boxes changed.
    bool sp_from_camera = stereo_backend == "cns100" || stereo_backend == "cns101";
    sp.model = stereo_model;
    sp.width = 0;    // the calibration's mode, below, or the backend's default
    sp.height = 0;
    sp.fps = 30;
    sp.left_serial = !cfg.left_file.empty() ? cfg.left_file
                   : (cfg.cam_left >= 0 ? std::to_string(cfg.cam_left) : "");
    sp.right_serial = !cfg.right_file.empty() ? cfg.right_file
                    : (cfg.cam_right >= 0 ? std::to_string(cfg.cam_right) : "");
    sp.swap_lr = cfg.swap_lr;
    // Always colour, whatever the depth backend would rather have. sgbm matches
    // on luma and asking the source for gray8 does save a demosaic pass, but it
    // also turns Preview and 2D Color grey, and looking at the scene is most of
    // what those views are for. The backend converts on input, so the depth
    // result is the same either way.
    sp.preferred_format = cndcam::PixelFormat::BGR8;


    // The calibration's mode says which sensor mode it was made for. Ask for
    // that mode rather than for a size: this sensor picks its readout by mode
    // number, and a size alone left it in mode 3 -- 1920x1080 frames reaching a
    // rectifier built for 2000x1500, which drops every one of them.
    if (rectify_params.sensor_mode >= 0 && stereo_source &&
        stereo_source->as<cndcam::IStereoSensorModes>()) {
        sp.sensor_mode = rectify_params.sensor_mode;
        sp.width = rectify_params.read[2];
        sp.height = rectify_params.read[3];
    } else if (sp.width <= 0 && sp.height <= 0) {
        // A source with no sensor modes -- synthetic, say -- told no size makes
        // frames of its own default size, which the rectifier refuses. Ask it
        // for the window the calibration mode describes instead.
        sp.width = rectify_params.left.width;
        sp.height = rectify_params.left.height;
    }

#ifdef CNDCAM_DEMO_PRINT_SETTINGS
    printSettings(cfg, sp, params);
#endif

    if (file_replay) {
        sp.sensor_mode = rectify_params.sensor_mode;
        std::cout << "[CNS] File replay: before_rectify, " << sp.width << 'x'
                  << sp.height << "; files loaded once, fixed pair replayed at " << sp.fps << " fps\n";
    }
    const cndcam::Status open_status = stereo_source ? stereo_source->openDevice(sp) : cndcam::Status::Ok();
    if (!open_status.ok()) {
        CNDCAM_LOG_ERROR("CNS", "Failed to open stereo source backend '" << stereo_backend << "': "
                                    << open_status.toString());
        return SessionEnd::Failed;
    }
    if (stereo_source) pipeline.setSource(stereo_source);

    // The calibration names the window its mode was made for; the driver says
    // which window the mode it actually opened reads. If they differ the
    // calibration is off by the difference, which shows as a few pixels of
    // disparity and nothing else -- or, for a different mode altogether, as a
    // rectifier that silently drops every frame.
    if (auto* modes = stereo_source ? stereo_source->as<cndcam::IStereoSensorModes>() : nullptr) {
        const int opened = modes->currentSensorMode();
        if (opened >= 0 && rectify_params.sensor_mode >= 0 && opened != rectify_params.sensor_mode) {
            CNDCAM_LOG_ERROR("CNS", "Error: the camera opened sensor mode " << opened
                      << ", but the calibration mode in use is for sensor mode "
                      << rectify_params.sensor_mode << ".");
            return SessionEnd::Failed;
        }
        // The size is checked even where the window origin is not known: a
        // calibration written before the driver renumbered its modes names
        // the old number, and that now opens a mode of another size.
        for (const auto& m : modes->sensorModes()) {
            if (m.index != opened || rectify_params.sensor_mode < 0) continue;
            const bool size_differs =
                m.width != rectify_params.read[2] || m.height != rectify_params.read[3];
            const bool origin_differs = m.read_x >= 0 && (m.read_x != rectify_params.read[0] ||
                                                          m.read_y != rectify_params.read[1]);
            if (size_differs || origin_differs) {
                CNDCAM_LOG_ERROR("CNS", "Error: sensor mode " << m.index << " reads " << m.width
                          << "x" << m.height << " at " << m.read_x << "," << m.read_y
                          << ", but the calibration was made for " << rectify_params.read[2]
                          << "x" << rectify_params.read[3] << " at " << rectify_params.read[0]
                          << "," << rectify_params.read[1] << ".");
                return SessionEnd::Failed;
            }
        }
    }

    // 5. The shell's viewer. Its depth range follows the baseline
    // (view_helpers.hpp), reset by every camera applied later.
    cndcam::viewer::ImageViewer& viewer = ctx.viewer;
    // From the calibration's own baseline, not rectify_params': that is left
    // at its default (0) when the calibration has no mode for the stream, and
    // at startup when no calibration has been read yet -- a default launch
    // reads the module's EEPROM only when the camera opens. 0 picked the
    // 20 mm range for a 60 mm module. Says which baseline and from where.
    const auto applyDepthRange = [&](double calibration_baseline_m, const std::string& source) {
        const double baseline_m = depthRangeBaseline(
            calibration_baseline_m, cndcam::getProductProfile(cfg.model).baseline_m);
        const DepthDisplayRange r = depthDisplayRange(baseline_m);
        viewer.setDepthRange(r.min_m, r.max_m);
        std::cout << "[CNS] Depth display range: " << r.min_m << " .. " << r.max_m << " m (baseline "
                  << baseline_m << " m, "
                  << (calibration_baseline_m > 0.0
                          ? "calibration, " + source
                          : "product profile " + std::string(cndcam::toString(cfg.model)) +
                                ": no calibration read yet")
                  << ")\n";
    };
    applyDepthRange(have_calibration ? calibration.baseline_m : 0.0,
                    cndcam::toString(calibration.identity.source));

    // The capture downloads every frame to host memory, which costs a copy per
    // eye. Nothing reads it when the depth engine takes the pair on the device
    // and the viewer uploads from there, so in that case tell the source to
    // stop. Re-asked after a reopen: a different camera can land on a size the
    // rectification does not match, which puts the pipeline back on the host
    // pair.
    // What applyHostFrameNeed() settled on, so a PNG save that turns the host
    // pair on for its frames can put it back to that, rather than to "off",
    // when it is done -- the source may have been reopened in between.
    std::atomic<bool> host_frames_wanted{true};
    auto applyHostFrameNeed = [&] {
        auto* host_frames = stereo_source
            ? stereo_source->as<cndcam::IStereoHostFrames>() : nullptr;
        if (!host_frames) return;
        // The size the source settled on, not the one that was asked for: a
        // Tegra sensor mode has a geometry of its own, and a request of
        // 1280x960 lands on 1920x1440. Asking about the wrong size would drop
        // the host pair for a pipeline that then needs it.
        const cndcam::StereoIntrinsics intr = stereo_source->intrinsics();
        const bool on_device = pipeline.prefersCudaInput(intr.left.width, intr.left.height);
        // A size the calibration does not describe is refused by the
        // rectifier, host pair or not, so then only the viewer reads the
        // frame -- Preview of a 4000x3000 mode under a 1920x1080 calibration.
        // The download it skips is two 36 MB copies a frame there, of
        // memory bandwidth the GPU shares with the ISP.
        const bool pipeline_takes = intr.left.width == rectify_params.left.width &&
                                    intr.left.height == rectify_params.left.height;
        const bool device_only = (on_device || !pipeline_takes) && viewer.cudaUploadAvailable();
        host_frames_wanted = !device_only;
        host_frames->setHostFrames(!device_only);
        std::cout << "[CNS] host frames " << (device_only ? "off" : "on") << " at "
                  << intr.left.width << 'x' << intr.left.height
                  << " (device path " << (on_device ? "yes" : "no")
                  << ", viewer CUDA-GL " << (viewer.cudaUploadAvailable() ? "yes" : "no") << ")\n";
    };
    applyHostFrameNeed();

    // 6. Keep depth processing off the GLFW/OpenGL thread. Only the newest
    // completed frame is retained so slow WLS processing cannot build lag.
    std::atomic<bool> pipeline_running{true};
    std::atomic<bool> pipeline_finished{false};
    // Raised by the rectify worker when capture has failed for 5 s; the GUI
    // loop closes the camera and says "Not connected".
    std::atomic<bool> capture_lost{false};
    std::mutex latest_frame_mutex;
    cndcam::Frame latest_frame;
#ifdef CNDCAM_DEMO_PROFILE
    FrameProfile latest_profile;
#endif
    cndcam::StereoFrame latest_stereo;   // Raw pair, for the Preview view.
    bool latest_frame_ready = false;
    // Which eye the Controls button asked for: -1 nothing pending, otherwise
    // the row the selector is on. Acted on by the worker, which is the thread
    // that holds the pair Preview was handed.
    std::atomic<int> save_frame_request{-1};
    int save_eye_row = 0;
    // Which of the two things "Save Frame" writes. Set from the panel on the
    // GUI thread and read by the worker, so atomic rather than a plain bool --
    // the flag the capture path actually reads is a separate one the worker
    // owns, and this is only the request to raise it.
    //
    // PNG at startup: it needs nothing of the capture, where RAW costs the save
    // one extra turn of the loop and writes about 4 MB per eye.
    std::atomic<bool> save_raw{false};
    int save_format_row = 0;
    // "Save Depth" on the 2D view. Acted on by the depth worker, the thread
    // that has the engine's output in hand before the next frame overwrites it.
    // How many depths are still to be saved; the run's name and length sit
    // under save_target_mutex beside it. Atomic so the rectify worker can ask
    // whether one is wanted without the lock.
    std::atomic<int> save_depth_remaining{0};
    // "Save Frame" on the 2D view: the rectified reference eye the depth was
    // computed from -- L', or R' with source.rectify_reference right -- taken by
    // the depth worker beside the depth, so the two line up pixel for pixel.
    // Counted and named like the depth, under save_target_mutex.
    std::atomic<int> save_rect_remaining{0};
    SaveTarget rect_target;
    std::string rect_name;   // GUI thread
    const bool rect_is_right =
        cfg.rectify_reference == cndcam::StereoPipeline::ReferenceView::Right;
    // RAW or CSV. The row is the GUI thread's; the press copies it into the
    // run, under save_target_mutex with the rest of it.
    int depth_format_row = 0;
    DepthFormat depth_format = DepthFormat::Raw;
    // Every save's files are written here. Declared ahead of the workers, so
    // it is destroyed after they are joined and still writes what they queued.
    SaveWriter save_writer;
    // The Capture name fields, one per save. What they say now is only
    // touched on the GUI thread; a button turns it into a SaveTarget as it is
    // pressed and leaves that for its worker, so the files carry the name and
    // time of the press, not whatever was typed after it.
    std::string frame_name, depth_name;
    std::mutex save_target_mutex;
    SaveTarget frame_target_pending, depth_target;
    bool latest_stereo_ready = false;   // The pair alone, when depth was skipped.
    // Worker -> GUI loop, for the overlay only: how long the raw pair took from
    // its buffer being dequeued to Preview being handed it.
    std::atomic<double> preview_total_ms{0.0};

    // Grab the raw pair explicitly instead of pipeline.grab(), so the untouched
    // left/right images are available for Preview alongside the processed Frame.
    // Rectification and depth overlap using two hand-off slots, including NSDNet.
    // Drop a captured pair when both slots are occupied by depth work.
    struct Stage {
        cndcam::RectifiedFrame rect;
        cndcam::StereoFrame stereo;
        bool full = false;
#ifdef CNDCAM_DEMO_PROFILE
        FrameProfile profile;
#endif
    };
    Stage stages[2];
    int stage_write = 0, stage_read = 0;
    std::mutex stage_mutex;
    std::condition_variable stage_cv;

    auto runRectifyWorker = [&] {
        // A raw-armed save takes two turns of this loop, and both of them run
        // here: the mosaic has to be copied out of the V4L2 mapping during the
        // grab, so the frame already in hand when the button was pressed cannot
        // gain one. Turn 1 arms the source; turn 2 saves and disarms.
        //
        // Deliberately thread-local to this worker. The flag is read inside the
        // capture path, so setting it from the GUI thread -- which is where the
        // button runs -- would race a grab in flight. The GUI raises an atomic
        // request and this thread does the rest, which needs no lock of its own.
        //
        // A run of N frames keeps the source armed until the last one is
        // written, so each frame of it carries its own mosaic.
        struct Run {
            int eye = -1;          // -1: no run
            SaveTarget target;
            int done = 0;
            SaveFormat format = SaveFormat::Png;
            bool armed = false;    // this run raised the source's raw flag
            // This run turned the host pair on: the device path does without
            // it, and a PNG is written from it. Like the raw flag, only for the
            // length of the run -- one download per eye per frame, which is
            // what turning it off saved.
            bool host_armed = false;
        } run;
        // Frames to wait for the mosaic (or the host pair) once armed. Generous because the number
        // that can be in flight depends on the capture depth, and cheap because
        // waiting costs nothing until a save is pending; a source that cannot
        // produce one at all is reported rather than waited on forever.
        constexpr int kArmedFrameBudget = 30;
        int armed_waited = 0;
        constexpr uint64_t kCaptureLostNs = 5'000'000'000ull;
        uint64_t failing_since_ns = 0;

        // Preview with the lens distortion corrected (see ldcParamsFor). Only
        // while Preview is on screen: rectification and depth are skipped then,
        // so the extra remap takes nothing from them. The corrector is rebuilt
        // when the frame size changes -- a camera picked or a sensor mode
        // switched at runtime -- and a frame it cannot model is shown raw,
        // said once. Synthetic frames came from no lens and are never corrected.
        std::unique_ptr<cndcam::Rectifier> preview_ldc;
        int preview_ldc_w = 0, preview_ldc_h = 0;
        bool preview_ldc_said = false;
        const bool preview_ldc_wanted = !cfg.preview_raw && stereo_backend != "synthetic";
        const auto previewPair = [&](const cndcam::StereoFrame& raw) -> cndcam::StereoFrame {
            if (!preview_ldc_wanted || (file_replay && replay_rectified) ||
                viewer.currentView() != cndcam::viewer::ImageViewer::View::Preview)
                return raw;
            const bool device = !raw.cuda_left.empty() && !raw.cuda_right.empty();
            const bool host = !raw.left.empty() && !raw.right.empty();
            const int w = device ? raw.cuda_left.width : raw.left.width;
            const int h = device ? raw.cuda_left.height : raw.left.height;
            if (!device && !host) return raw;
            if (!preview_ldc || w != preview_ldc_w || h != preview_ldc_h) {
                preview_ldc.reset();
                preview_ldc_w = w;
                preview_ldc_h = h;
                cndcam::StereoRectifyParams p;
                if (ldcParamsFor(rectify_params, calibration.sensor_width,
                                 calibration.sensor_height, w, h, p)) {
                    auto r = std::make_unique<cndcam::Rectifier>(p);
                    if (r->ready()) preview_ldc = std::move(r);
                }
                if (preview_ldc) {
                    std::cout << "[CNS] Preview: lens distortion corrected (LDC) at " << w << "x"
                              << h << ", from the " << rectify_params.left.width << "x"
                              << rectify_params.left.height << " calibration\n";
                    preview_ldc_said = false;
                } else if (!preview_ldc_said) {
                    std::cout << "[CNS] Preview: " << w << "x" << h << " is not a crop of the "
                              << calibration.sensor_width << "x" << calibration.sensor_height
                              << " sensor frame the calibration describes; showing it"
                                 " uncorrected\n";
                    preview_ldc_said = true;
                }
            }
            if (!preview_ldc) return raw;
            // One correction per frame. The viewer shows the device pair when
            // there is one, so that is the one corrected; the host pair, if
            // the source also delivers it, stays raw as the viewer's fallback
            // rather than being corrected for nobody.
            cndcam::StereoFrame shown = raw;
            if (device) {
                if (!preview_ldc->rectifyCuda(raw.cuda_left, raw.cuda_right)) return raw;
                shown.cuda_left = preview_ldc->leftRectCuda();
                shown.cuda_right = preview_ldc->rightRectCuda();
            } else {
                if (!preview_ldc->rectify(raw.left, raw.right)) return raw;
                shown.left = preview_ldc->leftRect();
                shown.right = preview_ldc->rightRect();
            }
            return shown;
        };

        while (pipeline_running.load()) {
            auto source = pipeline.source();
            cndcam::StereoFrame stereo;
            // Re-queried per turn: reopening a camera replaces the source, and
            // a stale pointer would arm one that is no longer being grabbed.
            auto* raw_planes = source ? source->as<cndcam::IStereoRawPlanes>() : nullptr;
            auto* host_frames = source ? source->as<cndcam::IStereoHostFrames>() : nullptr;
            // Ends a run: whatever it raised goes back down, the host pair to
            // what the demo wants rather than to "off".
            // The host pair only while something on this side reads it: the
            // rectification (any view but Preview, or a 2D save pending) or a
            // viewer that cannot upload from the device. On Preview it is two
            // copies of the full frame a pair for nothing -- at 4000x3000,
            // MEASURED 2026-11-10, 2 GB/s of the memory the ISP shares, its
            // kernels 40-65% slower and the pair below 28 fps once sharpened.
            const auto hostNeed = [&] {
                const bool rectifying =
                    viewer.currentView() != cndcam::viewer::ImageViewer::View::Preview ||
                    save_depth_remaining.load() > 0 || save_rect_remaining.load() > 0;
                return host_frames_wanted.load() && (rectifying || !viewer.cudaUploadAvailable());
            };
            const auto disarm = [&] {
                if (run.armed && raw_planes) raw_planes->setWantRaw(false);
                if (run.host_armed && host_frames) host_frames->setHostFrames(hostNeed());
            };
            // Followed each turn, so a view switch takes effect within the
            // frames already in flight; a PNG save holds it on until it is done.
            if (host_frames && !run.host_armed) {
                const bool need = hostNeed();
                if (need != host_frames->hostFrames()) host_frames->setHostFrames(need);
            }
#ifdef CNDCAM_DEMO_PROFILE
            const uint64_t grab_started_ns = steadyNowNs();
#endif
            const cndcam::Status grab_status = source ? source->grabFrame(stereo)
                : cndcam::Status::Error(cndcam::StatusCode::InvalidParam, "no source");
            const bool grabbed = grab_status.ok();
#ifdef CNDCAM_DEMO_PROFILE
            const double grab_ms = stampMs(grab_started_ns, steadyNowNs());
#endif
            if (!grabbed) {
                if (!pipeline_running.load()) break;
                // One failed grab is not a lost camera. Failing for 5 s is: a
                // GMSL link that has gone, or a sensor that stopped.
                const uint64_t now_ns = steadyNowNs();
                if (failing_since_ns == 0) failing_since_ns = now_ns;
                if (now_ns - failing_since_ns < kCaptureLostNs) {
                    std::this_thread::sleep_for(std::chrono::milliseconds(50));
                    continue;
                }
                CNDCAM_LOG_ERROR("CNS", "Capture failed for 5 s; the camera is taken as gone (last: "
                                            << grab_status.toString() << ")");
                capture_lost = true;
                break;
            }
            failing_since_ns = 0;
            // The Preview pair goes over straight from grab(): its device views
            // point at capture buffers that are recycled a few frames on, well
            // before the main loop would get to them. updateStereo copies what
            // it is given, so the LDC output slots need outlive only the call.
            viewer.updateStereo(previewPair(stereo));
            if (const int save_eye = save_frame_request.exchange(-1); save_eye >= 0) {
                // A new press replaces a run still going.
                disarm();
                run = Run{};
                run.eye = save_eye;
                {
                    std::lock_guard<std::mutex> lock(save_target_mutex);
                    run.target = frame_target_pending;
                }
                run.format = save_raw.load() ? SaveFormat::Raw : SaveFormat::Png;
                armed_waited = 0;
                if (run.format == SaveFormat::Raw && raw_planes && !raw_planes->wantRaw()) {
                    raw_planes->setWantRaw(true);
                    run.armed = true;
                }
                if (run.format == SaveFormat::Png && host_frames && !host_frames->hostFrames()) {
                    host_frames->setHostFrames(true);
                    run.host_armed = true;
                }
            }
            if (run.eye >= 0) {
                // Wait for the eyes this save will actually write, not just for
                // one more frame -- the mosaic for RAW, the host picture for a
                // PNG. The two eyes are independent captures with buffers
                // already in flight when the flag went up, so the frame after
                // arming can carry one eye, the other, or neither -- and saving
                // then is how a half-armed frame gets reported as a camera that
                // has nothing to give.
                const bool need_left = run.eye == 0 || run.eye == 2;
                const bool need_right = run.eye == 1 || run.eye == 2;
                const bool png = run.format == SaveFormat::Png;
                const cndcam::ImageBuffer& have_left = png ? stereo.left : stereo.raw_left;
                const cndcam::ImageBuffer& have_right = png ? stereo.right : stereo.raw_right;
                const bool ready = (!need_left || !have_left.empty()) &&
                                   (!need_right || !have_right.empty());
                bool finished = false;
                if (ready) {
                    // Only the copy here; the file is the writer's.
                    std::size_t bytes = 0;
                    auto copy = std::make_shared<cndcam::StereoFrame>(copyForSave(
                        stereo, run.eye, run.format == SaveFormat::Raw, &bytes));
                    save_writer.push(
                        bytes,
                        [copy, eye = run.eye, target = run.target, index = run.done,
                         format = run.format] {
                            saveFrame(*copy, eye, target, index, format);
                        },
                        "frame " + std::to_string(run.done + 1) + " of " +
                            std::to_string(run.target.total));
                    armed_waited = 0;
                    finished = ++run.done >= run.target.total;
                } else if (++armed_waited > kArmedFrameBudget) {
                    CNDCAM_LOG_WARN("CNS", "no " << (png ? "host picture" : "mosaic") << " after "
                              << kArmedFrameBudget
                              << " frames; this source does not appear to produce one. "
                              << run.done << " of " << run.target.total << " saved.");
                    finished = true;
                }
                if (finished) {
                    disarm();
                    run = Run{};
                }
            }
            // Measured on this thread, which is the one Preview is fed from;
            // the GUI loop never sees this hand-off. From when the capture
            // started waiting for the buffer rather than from the buffer
            // arriving, so the wait for the sensor is in it: at a healthy rate
            // this reads as the frame period.
            if (stereo.capture.left_wait_started_ns != 0) {
                preview_total_ms.store(
                    stampMs(stereo.capture.left_wait_started_ns, steadyNowNs()),
                    std::memory_order_relaxed);
            }

            // Depth is the expensive half of the loop and the Preview view does
            // not show it, so it is skipped while that view is the one on
            // screen. Switching back costs one frame, not a reload: the engine
            // stays where it is.
            // A pending 2D save needs one, whatever view is up by now.
            const bool want_depth =
                viewer.currentView() != cndcam::viewer::ImageViewer::View::Preview ||
                save_depth_remaining.load() > 0 || save_rect_remaining.load() > 0;
            if (!want_depth) {
                // The pair still goes over: the overlay reads the capture
                // metadata off it, and on Preview that is all there is.
                std::lock_guard<std::mutex> lock(latest_frame_mutex);
                latest_stereo = std::move(stereo);
                latest_stereo_ready = true;
                viewer.notifyFrame();
                continue;
            }

            int slot = -1;
            {
                std::lock_guard<std::mutex> lock(stage_mutex);
                if (!stages[stage_write].full) slot = stage_write;
            }
            if (slot < 0) continue;      // depth is still busy; drop this one

#ifdef CNDCAM_DEMO_PROFILE
            const uint64_t rectify_started_ns = steadyNowNs();
#endif
            if (!pipeline.rectifyStage(stereo, stages[slot].rect)) continue;
#ifdef CNDCAM_DEMO_PROFILE
            stages[slot].profile = FrameProfile{};
            stages[slot].profile.grab_ms = grab_ms;
            stages[slot].profile.rectify_ms = stampMs(rectify_started_ns, steadyNowNs());
            stages[slot].profile.cuda = stages[slot].rect.cuda;
#endif
            stages[slot].stereo = std::move(stereo);
            {
                std::lock_guard<std::mutex> lock(stage_mutex);
#ifdef CNDCAM_DEMO_PROFILE
                stages[slot].profile.queued_ns = steadyNowNs();
#endif
                stages[slot].full = true;
                stage_write ^= 1;
            }
            stage_cv.notify_one();
        }
        {
            std::lock_guard<std::mutex> lock(stage_mutex);
            pipeline_running = false;
        }
        stage_cv.notify_all();
        pipeline_finished = true;
    };

    bool depth_stage_warned = false;
    auto runDepthWorker = [&] {
#ifdef CNDCAM_DEMO_PROFILE
        uint64_t completed = 0, window_start_ns = 0;
        int window_frames = 0, borrowed_color_frames = 0;
        double processing_sum = 0.0, queue_sum = 0.0;
#endif
        while (pipeline_running.load()) {
            int slot = -1;
            {
                std::unique_lock<std::mutex> lock(stage_mutex);
                stage_cv.wait(lock, [&] {
                    return !pipeline_running.load() || stages[stage_read].full;
                });
                if (!pipeline_running.load()) break;
                slot = stage_read;
            }

            cndcam::Frame frame;
#ifdef CNDCAM_DEMO_PROFILE
            const uint64_t depth_started_ns = steadyNowNs();
            stages[slot].profile.queue_ms = stampMs(stages[slot].profile.queued_ns,
                                                   depth_started_ns);
#endif
            bool ok = pipeline.depthStage(stages[slot].rect, frame);
#ifdef CNDCAM_DEMO_PROFILE
            stages[slot].profile.depth_ms = stampMs(depth_started_ns, steadyNowNs());
#ifdef CNDCAM_DEMO_PROFILE_CUDA
            const uint64_t gpu_wait_started_ns = steadyNowNs();
            // Match tutorial_stereo: include completion on non-default streams.
            // This may also wait for concurrent ISP/Preview work on the device.
            if (ok && stages[slot].profile.cuda && cudaDeviceSynchronize() != cudaSuccess) {
                CNDCAM_LOG_WARN("timing", "GPU completion synchronization failed");
                ok = false;
            }
            stages[slot].profile.gpu_wait_ms = stampMs(gpu_wait_started_ns, steadyNowNs());
#endif
            if (ok) {
                const uint64_t now = steadyNowNs();
                if (++completed <= 30) {
                    window_start_ns = now;
                } else {
                    ++window_frames;
                    if (stages[slot].rect.cuda_lease &&
                        frame.cuda_color.data == stages[slot].rect.cuda_left.data)
                        ++borrowed_color_frames;
                    processing_sum += stages[slot].profile.rectify_ms +
                        stages[slot].profile.depth_ms + stages[slot].profile.gpu_wait_ms;
                    queue_sum += stages[slot].profile.queue_ms;
                    if (window_frames == 120) {
                        CNDCAM_LOGF(::cndcam::LogLevel::Warn, "throughput", "depth worker frames=%d fps=%.3f processing_mean_ms=%.3f queue_mean_ms=%.3f borrowed_color=%d/%d\n",
                            window_frames, window_frames * 1000.0 / stampMs(window_start_ns, now),
                            processing_sum / window_frames, queue_sum / window_frames,
                            borrowed_color_frames, window_frames);
                        window_start_ns = now;
                        window_frames = borrowed_color_frames = 0;
                        processing_sum = queue_sum = 0.0;
                    }
                }
            }
#endif
            // Here, before the frame is handed on: on the device path its
            // depth is the engine's buffer, and the next depthStage() rewrites
            // it. A failed frame leaves the request for the next one.
            if (ok && save_depth_remaining.load() > 0) {
                DepthShot shot;
                shot.index = -1;
                {
                    std::lock_guard<std::mutex> lock(save_target_mutex);
                    const int left = save_depth_remaining.load();
                    if (left > 0) {
                        shot.target = depth_target;
                        shot.format = depth_format;
                        shot.index = shot.target.total - left;
                        save_depth_remaining = left - 1;
                    }
                }
                if (shot.index >= 0) {
                    // Only the copy here; the file is the writer's.
                    if (takeDepthShot(frame, pipeline.baseline(), shot)) {
                        const std::size_t bytes = shot.z.total() * shot.z.elemSize();
                        const std::string what = "depth " + std::to_string(shot.index + 1) +
                                                 " of " + std::to_string(shot.target.total);
                        save_writer.push(bytes, [shot] { writeDepthShot(shot); }, what);
                    } else {
                        CNDCAM_LOG_WARN("CNS", "no depth to save in this frame");
                    }
                }
            }
            // The rectified eye of the same frame, the same way.
            if (ok && save_rect_remaining.load() > 0) {
                SaveTarget target;
                int index = -1;
                {
                    std::lock_guard<std::mutex> lock(save_target_mutex);
                    const int left = save_rect_remaining.load();
                    if (left > 0) {
                        target = rect_target;
                        index = target.total - left;
                        save_rect_remaining = left - 1;
                    }
                }
                cv::Mat bgr;
                if (index >= 0 && cndcam::StereoPipeline::copyColorToHost(frame, bgr)) {
                    const std::size_t bytes = bgr.total() * bgr.elemSize();
                    const std::string tag = rect_is_right ? "R_rect" : "L_rect";
                    save_writer.push(bytes,
                                     [bgr, target, index, tag] {
                                         savePicture(bgr, target, index, tag);
                                     },
                                     "rectified frame " + std::to_string(index + 1) + " of " +
                                         std::to_string(target.total));
                } else if (index >= 0) {
                    CNDCAM_LOG_WARN("CNS", "no rectified image to save in this frame");
                }
            }
            if (!ok && !depth_stage_warned) {
                // Said once, and it has to be said: before the split a failed
                // depth stopped the worker, so it announced itself. Dropping
                // the frame instead is the better behaviour -- one bad frame
                // must not end the stream -- but silence here reads as a
                // viewer that renders nothing, with no clue on the console.
                depth_stage_warned = true;
                CNDCAM_LOG_WARN("CNS", "Depth stage failed; the pair is still shown, "
                             "but no depth is being produced.");
            }
            {
                // The pair goes over whether or not depth ran. The 2D view
                // reads its capture metadata off it, and before the split it
                // was published on every frame -- withholding it on a depth
                // failure freezes the whole view, not just the depth.
                std::lock_guard<std::mutex> lock(latest_frame_mutex);
                if (ok) {
                    frame.copyCaptureMetaFrom(stages[slot].stereo);
                    frame.stereo_capture = stages[slot].stereo.capture;
#ifdef CNDCAM_DEMO_PROFILE
                    latest_profile = stages[slot].profile;
#endif
                    latest_frame = std::move(frame);
                    latest_frame_ready = true;
                }
                latest_stereo = std::move(stages[slot].stereo);
                latest_stereo_ready = true;
                viewer.notifyFrame();
            }
            {
                std::lock_guard<std::mutex> lock(stage_mutex);
                stages[slot].rect = {}; // Release inference's lease; Frame keeps color's lease.
                stages[slot].full = false;
                stage_read ^= 1;
            }
        }
    };

    std::thread pipeline_worker, depth_worker;
    if (stereo_source) {
        pipeline_worker = std::thread(runRectifyWorker);
        depth_worker = std::thread(runDepthWorker);
    } else {
        pipeline_running = false;
    }

    // Any early return past this point must still stop and join the worker: a
    // joinable std::thread destructor calls std::terminate, which turned a plain
    // "viewer init failed" into an abort with a core dump.
    struct WorkerGuard {
        std::atomic<bool>& running;
        std::thread& rectify_worker;
        std::thread& depth_worker;
        std::condition_variable& cv;
        std::shared_ptr<cndcam::IStereoRawSource>& source;
        ~WorkerGuard() {
            running = false;
            if (source) source->close();
            // The depth thread sleeps on the hand-off, so the flag alone will
            // not wake it.
            cv.notify_all();
            if (rectify_worker.joinable()) rectify_worker.join();
            if (depth_worker.joinable()) depth_worker.join();
        }
    } worker_guard{pipeline_running, pipeline_worker, depth_worker, stage_cv, stereo_source};

    // Left/Right camera pickers in the Controls panel. Applying stops the
    // worker, closes the current source, and reopens fresh with the current
    // Capture FPS setting. Two distinct nodes open one device per eye.
    int selected_left = cfg.cam_left >= 0 ? cfg.cam_left : startup.left_camera;
    int selected_right = cfg.cam_right >= 0 ? cfg.cam_right : startup.right_camera;
    // What Apply opens: 0 the cameras picked in the lists, 1 the image pair
    // named in the fields (Source in the Controls panel).
    int source_mode = (pair_left.empty() && pair_right.empty()) ? 0 : 1;
    // Where the calibration comes from (Calibration in the Controls panel).
    // A camera: 0 its module's EEPROM (then the product profile, when it has
    // none), 1 the file named. An image pair has no EEPROM: always the file,
    // and Apply refuses without one. A preset's source.calib fills the file.
    int calib_row = cfg.calib.empty() ? 0 : 1;
    std::string calib_file = cfg.calib;
    // Where an image pair enters the pipeline (Input Stage in the Controls
    // panel): 0 before rectification, as Save Frame writes it; 1 after, a
    // pair already rectified, which goes straight to depth.
    int pair_stage = 0;
    const auto pairStageRow = [&]() -> cndcam::viewer::OptionControl {
        return {"Input Stage", {"Before Rectify", "After Rectify"}, pair_stage,
                [&](int row) { pair_stage = row; }, "", [&] { return source_mode == 1; }};
    };
    const auto calibRow = [&]() -> cndcam::viewer::OptionControl {
        return {"Calibration", {"EEPROM", "File"}, calib_row, [&](int row) { calib_row = row; },
                "", [&] { return source_mode == 0; }};
    };
    // The depth engine (Depth Engine in the Controls panel): 0 SGBM, 1 NSDNet,
    // which runs cndcam_config.yaml's engine for the mode. Taken on Apply, as the
    // pipeline is rebuilt then. Starts on NSDNet.
    int depth_row = isNsdnet(cfg.depth_backend) ? 1 : 0;
    // The Controls panel's rows, rebuilt when a choice changes what they offer
    // (set further down; reopens call it too).
    std::function<void()> rebuildSensorModeOptions;
    const auto depthRow = [&]() -> cndcam::viewer::OptionControl {
        return {"Depth Engine", {"SGBM", "NSDNet"}, depth_row, [&](int row) { depth_row = row; }};
    };
    const auto sgbmRows = [&]() -> std::vector<cndcam::viewer::OptionControl> {
        const auto sgbm = [&] { return depth_row == 0; };
        // The CUDA matcher has no WLS, so its rows go while it is picked.
        const auto wls_row = [&] { return depth_row == 0 && !sgbm_on_gpu; };
        const auto wls = [&] { return depth_row == 0 && !sgbm_on_gpu && sgbm_wls_row == 0; };
        return {
            {"SGBM Mode", {"3way", "hh4", "sgbm"}, sgbm_mode_row, [&](int r) { sgbm_mode_row = r; }, "", sgbm},
            {"SGBM Downscale", {"1", "0.5"}, sgbm_downscale_row, [&](int r) { sgbm_downscale_row = r; }, "", sgbm},
            {"Uniqueness Ratio", {"5", "10", "12", "15"}, sgbm_uniq_row, [&](int r) { sgbm_uniq_row = r; }, "", sgbm},
            {"Disp12 Max Diff", {"off", "1", "2", "4"}, sgbm_disp12_row, [&](int r) { sgbm_disp12_row = r; }, "", sgbm},
            {"WLS", {"On", "Off"}, sgbm_wls_row, [&](int r) { sgbm_wls_row = r; }, "", wls_row},
            {"WLS Lambda", {"4000", "8000", "9000", "16000"}, sgbm_lambda_row, [&](int r) { sgbm_lambda_row = r; }, "", wls},
            {"WLS Sigma", {"1.0", "1.5", "1.6", "2.0"}, sgbm_sigma_row, [&](int r) { sgbm_sigma_row = r; }, "", wls},
        };
    };
    const auto takeDepthChoice = [&] {
        cfg.depth_backend = depth_row == 1 ? "nsdnet" : "sgbm";
        engine_missing = false;
        cfg.stereo = stereo_base;
        if (depth_row == 0) {
            applySgbmSettings(cfg.stereo);
            const auto& p = cfg.stereo;
            std::cout << "[CNS] SGBM: " << (sgbm_on_gpu ? "GPU" : "CPU") << ", mode " << p.sgbm_mode << ", downscale " << p.downscale
                      << ", uniqueness " << p.uniqueness_ratio << ", disp12_max_diff "
                      << p.disp12_max_diff << ", wls " << (p.disp_filter == "wls" ? "on" : "off");
            if (p.disp_filter == "wls") std::cout << " (lambda " << p.wls_lambda << ", sigma " << p.wls_sigma << ")";
            std::cout << "\n";
        }
        // Empty: cndcam_config.yaml's engine for the mode, chosen in buildPipeline.
        cfg.stereo.model_path.clear();
    };
    // cndcam_config.yaml's ISP preset for a camera with this baseline, onto `open`.
    const auto applyConfigIsp = [&](double baseline_m, cndcam::StereoOpenParams& open) {
        const auto* entry = nearestBaseline(viewer_config.isp_presets, baseline_m);
        if (!entry) {
            std::cout << "[CNS] ISP preset: none\n";
            return;
        }
        DemoConfig loaded;
        if (!loadDemoPreset(entry->file, loaded)) {
            CNDCAM_LOG_WARN("CNS", "Warning: could not load the ISP preset " << entry->file
                      << "; running without it");
            return;
        }
        open = applyOpenEdits(loaded, open);   // its isp section only
        std::cout << "[CNS] ISP preset (cndcam_config.yaml, " << entry->baseline_mm
                  << " mm): " << entry->file << "\n";
    };

    // Sensor-mode picker. A Tegra VI sensor takes its geometry from the
    // sensor_mode control rather than from VIDIOC_S_FMT, so both the
    // resolution and the frame rates on offer follow the mode. The source
    // reports which modes its driver actually defines; a camera with no such
    // control reports none and the drop-downs stay hidden, leaving the
    // backend's default size.
    std::vector<cndcam::StereoSensorMode> sensor_modes;
    int  selected_mode_row = 0;
    int  selected_fps_row = 0;
    bool sensor_mode_rows_synced = false;
    // Usage profile picker: the SW ISP's installed usage profiles (usage/
    // beside the module profile's directory), then the user's own
    // (/var/lib/nexell_swisp/usage). The module names one of them, the one
    // an empty usage opens with, so the list starts on that file instead of
    // offering it twice. Like the sensor mode, a pick waits for Apply, which
    // reopens the camera: the usage profile is read at open only.
    // usage_opened is what the source was last opened with, as a path in
    // the list's form ("" when the SW ISP names none).
    const auto usagePath = [](const std::string& file) -> std::string {
        if (file.empty()) return file;
        std::error_code ec;
        const auto p = std::filesystem::weakly_canonical(file, ec);
        return ec ? std::filesystem::path(file).lexically_normal().string() : p.string();
    };
    std::string module_usage;
#ifdef CNDCAM_VIEWER_WITH_SWISP
    module_usage = usagePath(nexell::swisp::IspSession::usageProfilePath());
#endif
    std::vector<std::string> usage_files;
    std::string usage_pick;   // the file the next Apply opens with
    std::string usage_opened = module_usage;
    const auto usageWanted = [&]() -> std::string {
        // The module's own file opens as an empty usage, the way the source
        // was first opened, so picking it reopens nothing.
        return usage_pick == module_usage ? std::string() : usage_pick;
    };
    std::function<void()> refreshHardwareControls;

    // A negative right index means one node carries both eyes.
    // The command line's gain and exposure, written through the same controls
    // the panel's sliders use. After every open, not just the first: a reopen
    // -- a sensor mode picked in the panel -- starts the sensor again from
    // whatever the driver hands it.
    //
    // Gain goes to the driver in its own units, 100 per x1 on this camera (the
    // device tree's gain_factor); both values are clamped to the range the
    // driver reports.
    constexpr float kGainUnitsPerX = 100.0f;
    auto applySensorFlags = [&] {
        if (!manual_gain && !manual_exposure) return;
        auto* sensor = stereo_source ? stereo_source->as<cndcam::IStereoSensorControl>() : nullptr;
        if (sensor == nullptr) {
            CNDCAM_LOG_WARN("CNS", "isp gain and exposure ignored: this source has no sensor controls");
            return;
        }
        cndcam::ControlRange gr, er;
        const bool have_gr = sensor->getGainRange(gr);
        const bool have_er = sensor->getExposureRange(er);
        const auto clampTo = [](int v, const cndcam::ControlRange& r, bool have) {
            return have ? std::max(static_cast<int>(r.min), std::min(v, static_cast<int>(r.max))) : v;
        };
        // A write can be refused -- a single I2C transaction the sensor turns
        // down, the same failure the exposure loop retries -- and the setters
        // cannot say so. So each value is read back and written again a frame
        // later until it holds. MEASURED: the left gain, written once just
        // after open, stayed on its previous value while the right took.
        const auto writeChecked = [](int want, const auto& set, const auto& get) {
            int got = -1;
            for (int attempt = 0; attempt < 5; ++attempt) {
                set(want);
                if (get(got) && got == want) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(35));
            }
            return got;
        };
        const auto report = [](const std::string& what, int want, int got, const std::string& shown) {
            if (got == want) std::cout << "[CNS] " << what << ' ' << shown << '\n';
            else CNDCAM_LOG_WARN("CNS", what << ": asked for " << want
                           << ", the sensor still reads " << got);
        };
        const char* names[2] = {"left", "right"};
        for (int e = 0; e < 2; ++e) {
            if (gain_x[e] > 0.0f) {
                const int units = clampTo(static_cast<int>(std::lround(gain_x[e] * kGainUnitsPerX)),
                                          gr, have_gr);
                const int got = e == 0
                    ? writeChecked(units, [&](int v) { sensor->setLeftGain(v); },
                                   [&](int& v) { return sensor->getLeftGain(v); })
                    : writeChecked(units, [&](int v) { sensor->setRightGain(v); },
                                   [&](int& v) { return sensor->getRightGain(v); });
                char shown[48];
                std::snprintf(shown, sizeof shown, "x%.2f (%d)", units / kGainUnitsPerX, units);
                report(std::string(names[e]) + " gain", units, got, shown);
            }
            if (exposure_us[e] > 0) {
                const int us = clampTo(exposure_us[e], er, have_er);
                const int got = e == 0
                    ? writeChecked(us, [&](int v) { sensor->setLeftExposure(v); },
                                   [&](int& v) { return sensor->getLeftExposure(v); })
                    : writeChecked(us, [&](int v) { sensor->setRightExposure(v); },
                                   [&](int& v) { return sensor->getRightExposure(v); });
                report(std::string(names[e]) + " exposure", us, got,
                       std::to_string(us) + " us" +
                           (us != exposure_us[e] ? " (clamped to the driver's range)" : ""));
            }
        }
    };

    bool reopen_ok = false;   // how the last reopenGmslSource() went
    auto reopenGmslSource = [&](int left_index, int right_index) {
        const std::string target = "left=/dev/video" + std::to_string(left_index) +
                                   " right=/dev/video" + std::to_string(right_index);

        std::cout << "[CNS] closing current stereo source\n";
        pipeline_running = false;
        stage_cv.notify_all();
        if (pipeline_worker.joinable()) pipeline_worker.join();
        if (depth_worker.joinable()) depth_worker.join();
        // The HW sliders call into the source that is about to be destroyed,
        // so drop them before it goes rather than on the way back out -- the
        // failure paths below return without ever reaching a refresh.
        viewer.setHardwareControls({});
        if (stereo_source) stereo_source->close();

        reopen_ok = false;
        capture_lost = false;
        stereo_source = cndcam::createStereoRawSource(stereo_model);
        source_is_camera = true;
        if (!stereo_source) {
            CNDCAM_LOG_WARN("CNS", "Stereo backend '" << cndcam::toString(stereo_model)
                      << "' is unavailable.");
            return;
        }

        // A different usage profile brings its own isp_config: the stages
        // start again from its defaults (the presets and the command line
        // over them), and what the panel's boxes changed goes with the old one.
        const std::string usage = usageWanted();
        const bool usage_changed = (usage.empty() ? module_usage : usage) != usage_opened;
        if (usage_changed && sp_from_camera) {
            std::cout << "[Demo] usage profile " << (usage.empty() ? module_usage : usage)
                      << ": ISP settings start again from its defaults\n";
        }
        if (!sp_from_camera || usage_changed) {
            // Started on another backend, or another usage: take this camera's
            // stages, keeping the capture settings the startup path chose.
            const cndcam::StereoOpenParams capture = sp;
            sp = resolveOpenParams(*stereo_source, usage);
            sp.model = capture.model;
            sp.width = capture.width;
            sp.height = capture.height;
            sp.fps = capture.fps;
            sp.swap_lr = capture.swap_lr;
            sp.preferred_format = capture.preferred_format;
            sp.sensor_mode = capture.sensor_mode;
            sp_from_camera = true;
        }
        sp.left_serial = std::to_string(left_index);
        sp.right_serial = std::to_string(right_index);

        if (!sensor_modes.empty()) {
            const auto& mode = sensor_modes[selected_mode_row];
            sp.sensor_mode = mode.index;
            sp.width = mode.width;
            sp.height = mode.height;
            if (selected_fps_row < static_cast<int>(mode.fps.size()))
                sp.fps = mode.fps[selected_fps_row];
            std::cout << "[CNS] sensor mode " << mode.index << " -> " << mode.width << 'x'
                      << mode.height << " @" << sp.fps << "fps\n";
        } else {
            // The first open takes startup.cns's width/height/fps, matched
            // against the modes this camera's driver lists; later Applies use
            // the panel, which lists the same modes once a camera is open. A
            // node that lists none (not an s5k3lu) opens with what was asked.
            sp.sensor_mode = startup.sensor_mode;
            sp.width = startup.width;
            sp.height = startup.height;
            sp.fps = startup.fps;
            const std::string node = "/dev/video" + std::to_string(left_index);
            const auto listed = cndcam::queryCnsSensorModes(node);
            if (!listed.empty()) {
                const cndcam::StereoSensorMode* mode =
                    cndcam::findSensorMode(listed, startup.width, startup.height, startup.fps);
                if (!mode || (startup.sensor_mode >= 0 && startup.sensor_mode != mode->index)) {
                    CNDCAM_LOG_ERROR("CNS", "Error: startup.cns in cndcam_config.yaml asks for ");
                    if (startup.sensor_mode >= 0)
                        CNDCAM_LOG_WARN("CndCam", "sensor mode " << startup.sensor_mode << " at ");
                    CNDCAM_LOG_WARN("CndCam", startup.width << 'x' << startup.height << " @" << startup.fps
                              << "fps, which " << node << " does not offer. It offers:");
                    for (const auto& m : listed) {
                        CNDCAM_LOG_WARN("CNS", "  mode " << m.index << ": " << m.width << 'x' << m.height
                                  << " @");
                        for (size_t i = 0; i < m.fps.size(); ++i)
                            CNDCAM_LOG_WARN("CndCam", (i ? "," : "") << m.fps[i]);
                        CNDCAM_LOG_WARN("CndCam", " fps");
                    }
                    stereo_source.reset();
                    return;
                }
                sp.sensor_mode = mode->index;
            }
            std::cout << "[CNS] startup sensor mode " << sp.sensor_mode << " -> " << sp.width << 'x'
                      << sp.height << " @" << sp.fps << "fps\n";
        }

        file_replay = false;
        pipeline.setSkipRectification(false);
        // The calibration and the engine follow what is about to be opened,
        // as at startup: the calibration read again -- a different module
        // carries its own -- and the pipeline rebuilt for its mode. With no
        // calibration at all the camera is not opened: the Apply fails and
        // says why. Without a mode for this stream it still opens, so Preview
        // shows it, but nothing rectifies until a mode the calibration has is
        // picked.
        double opened_baseline_m = 0.0;   // the calibration's, for the depth range
        std::string opened_calibration;
        {
            cfg.calib = calib_row == 1 ? calib_file : std::string();
            takeDepthChoice();
            cndcam::StereoCalibration next;
            if (const cndcam::Status st = loadCalibration(true, next); !st.ok()) {
                CNDCAM_LOG_ERROR("CNS", "Calibration: " << st.toString());
                stereo_source.reset();
                return;
            }
            opened_baseline_m = next.baseline_m;
            opened_calibration = cndcam::toString(next.identity.source);
            applyConfigIsp(next.baseline_m, sp);
            if (buildPipeline(next, sp.sensor_mode, sp.width, sp.height)) {
                if (sp.width <= 0 && sp.height <= 0) {
                    sp.width = rectify_params.left.width;
                    sp.height = rectify_params.left.height;
                }
            } else {
                CNDCAM_LOG_WARN("CNS", "Warning: no pipeline for sensor mode " << sp.sensor_mode
                          << " (" << sp.width << 'x' << sp.height
                          << "); 2D and 3D will not update until another mode is picked");
            }
        }

        std::cout << "[CNS] opening " << target << '\n';
        if (const cndcam::Status st = stereo_source->openDevice(sp); !st.ok()) {
            CNDCAM_LOG_ERROR("CNS", "failed to open " << target << ": " << st.toString());
            stereo_source.reset();
            return;
        }
        usage_opened = usage.empty() ? module_usage : usage;
        pipeline.setSource(stereo_source);
        applyHostFrameNeed();
        applySensorFlags();

        pipeline_finished = false;
        latest_frame_ready = false;
        pipeline_running = true;
        {
            std::lock_guard<std::mutex> lock(stage_mutex);
            stages[0].full = stages[1].full = false;
            stage_write = stage_read = 0;
        }
        pipeline_worker = std::thread(runRectifyWorker);
        depth_worker = std::thread(runDepthWorker);
        // A different camera can define a different set of modes, and its own
        // gain/exposure ranges.
        if (rebuildSensorModeOptions) rebuildSensorModeOptions();
        if (refreshHardwareControls) refreshHardwareControls();
        // The depth range follows the calibration the camera brought, also
        // when it has no mode for this stream.
        applyDepthRange(opened_baseline_m, opened_calibration);
        viewer.setWindowTitle(std::string("cndcam-viewer  -  CNS  -  ") +
                              std::string(cndcam::toString(stereo_model)) + "  -  " +
                              cfg.depth_backend);
        reopen_ok = true;
        std::cout << "[CNS] streaming " << target << '\n';
    };

    // An image pair, as Save Frame writes it (after the ISP, before
    // rectification), replayed through rectification and depth. The
    // calibration is the Calibration File -- a pair has no EEPROM -- and its
    // mode is the one for the images' size.
    auto reopenFilePair = [&](const std::string& left, const std::string& right) {
        std::cout << "[CNS] closing current stereo source\n";
        pipeline_running = false;
        stage_cv.notify_all();
        if (pipeline_worker.joinable()) pipeline_worker.join();
        if (depth_worker.joinable()) depth_worker.join();
        viewer.setHardwareControls({});
        if (stereo_source) stereo_source->close();
        stereo_source.reset();
        reopen_ok = false;
        capture_lost = false;
        file_replay = true;
        replay_rectified = pair_stage == 1;
        pipeline.setSkipRectification(replay_rectified);

        const cv::Mat probe = cv::imread(left, cv::IMREAD_UNCHANGED);
        if (probe.empty()) {
            CNDCAM_LOG_WARN("CNS", "cannot read the left image '" << left << "'");
            return;
        }
        cfg.calib = calib_file;   // never the EEPROM: there is no camera
        takeDepthChoice();
        cndcam::StereoCalibration next;
        if (const cndcam::Status st = loadCalibration(false, next); !st.ok()) {
            CNDCAM_LOG_ERROR("CNS", "Calibration: " << st.toString());
            return;
        }
        if (!buildPipeline(next, -1, probe.cols, probe.rows)) {
            CNDCAM_LOG_WARN("CNS", "no calibration mode for " << probe.cols << 'x' << probe.rows
                      << " images in " << calib_file
                      << "; pick the calibration they were taken with");
            return;
        }
        // Rectified images are the calibration's output size; the pipeline's
        // bypass reads them as its input, so the mode has to keep the size.
        if (replay_rectified && (rectify_params.left.width != rectify_params.outputWidth() ||
                                 rectify_params.left.height != rectify_params.outputHeight())) {
            CNDCAM_LOG_WARN("CNS", "After Rectify needs a calibration mode that keeps the size; "
                      << probe.cols << 'x' << probe.rows << " in " << calib_file
                      << " rectifies to " << rectify_params.outputWidth() << 'x'
                      << rectify_params.outputHeight());
            return;
        }

        stereo_source = makeFileReplaySource(false, std::string());
        source_is_camera = false;
        if (!stereo_source) {
            CNDCAM_LOG_WARN("CNS", "the image pair source is unavailable");
            return;
        }
        sp = resolveOpenParams(*stereo_source);
        sp_from_camera = false;   // the next camera takes its own stages again
        sp.model = stereo_model;
        sp.width = probe.cols;
        sp.height = probe.rows;
        sp.fps = 30;
        sp.sensor_mode = rectify_params.sensor_mode;
        sp.left_serial = left;
        sp.right_serial = right;
        sp.swap_lr = cfg.swap_lr;
        sp.preferred_format = cndcam::PixelFormat::BGR8;
        std::cout << "[CNS] opening image pair " << left << " + " << right << " (" << sp.width
                  << 'x' << sp.height << ")\n";
        if (const cndcam::Status st = stereo_source->openDevice(sp); !st.ok()) {
            CNDCAM_LOG_ERROR("CNS", "failed to open the image pair: " << st.toString());
            stereo_source.reset();
            return;
        }
        pipeline.setSource(stereo_source);
        applyHostFrameNeed();
        applySensorFlags();

        pipeline_finished = false;
        latest_frame_ready = false;
        pipeline_running = true;
        {
            std::lock_guard<std::mutex> lock(stage_mutex);
            stages[0].full = stages[1].full = false;
            stage_write = stage_read = 0;
        }
        pipeline_worker = std::thread(runRectifyWorker);
        depth_worker = std::thread(runDepthWorker);
        if (rebuildSensorModeOptions) rebuildSensorModeOptions();
        if (refreshHardwareControls) refreshHardwareControls();
        applyDepthRange(next.baseline_m, cndcam::toString(next.identity.source));
        viewer.setWindowTitle(std::string("cndcam-viewer  -  CNS  -  image pair  -  ") +
                              cfg.depth_backend);
        reopen_ok = true;
        std::cout << "[CNS] replaying the image pair, "
                  << (replay_rectified ? "after" : "before") << " rectification\n";
    };

    // Sensor gain/exposure, straight off the driver. There is no equivalent of
    // makeHardwareControls() for a stereo source: that one bridges an
    // IDepthCamera, and the two eyes here are separate sensors rather than one
    // device with one set of controls.
    refreshHardwareControls = [&] {
        auto* sensor =
            stereo_source ? stereo_source->as<cndcam::IStereoSensorControl>() : nullptr;
        if (!sensor) {
            viewer.setHardwareControls({});
            return;
        }

        const auto toViewerRange = [](const cndcam::ControlRange& src) {
            return cndcam::viewer::HardwareControlRange{src.min, src.max, src.step, src.def};
        };

        cndcam::viewer::HardwareControls hw;
        int value = 0;
        bool ae_on = false;
        if (sensor->getAutoExposure(ae_on)) {
            hw.get_auto_exposure = [sensor](bool& out) { return sensor->getAutoExposure(out); };
            hw.set_auto_exposure = [sensor, &sp](bool on) {
                sensor->setAutoExposure(on);
                // Carried into the next open: a sensor-mode change reopens the
                // source, and the box should not quietly revert when it does.
#if CNDCAM_WITH_SWISP
                sp.isp.ae.enabled = on;
#endif
            };
        }
        // Absent without a calibration (isp.awb off): there is no loop to turn on.
        // The viewer draws the box under Sensor Options; with no kelvin
        // setter beside it, off simply holds the balance the loop left.
        bool awb_on = false;
        if (sensor->getAutoWhiteBalance(awb_on)) {
            hw.get_auto_white_balance = [sensor](bool& out) {
                return sensor->getAutoWhiteBalance(out);
            };
            hw.set_auto_white_balance = [sensor, &sp](bool on) {
                sensor->setAutoWhiteBalance(on);
#if CNDCAM_WITH_SWISP
                sp.isp.awb.enabled = on;   // Survives a reopen, like the boxes above.
#endif
            };
        }
        if (sensor->getLeftExposure(value)) {
            hw.get_exposure_us = [sensor](int& out) { return sensor->getLeftExposure(out); };
            hw.set_exposure_us = [sensor](int us) { sensor->setLeftExposure(us); };
            hw.get_exposure_us_range = [sensor, toViewerRange](
                                           cndcam::viewer::HardwareControlRange& out) {
                cndcam::ControlRange src;
                if (!sensor->getExposureRange(src)) return false;
                out = toViewerRange(src);
                return true;
            };
        }
        if (sensor->getLeftGain(value)) {
            hw.get_gain = [sensor](int& out) { return sensor->getLeftGain(out); };
            hw.set_gain = [sensor](int gain) { sensor->setLeftGain(gain); };
            hw.get_gain_range = [sensor, toViewerRange](
                                    cndcam::viewer::HardwareControlRange& out) {
                cndcam::ControlRange src;
                if (!sensor->getGainRange(src)) return false;
                out = toViewerRange(src);
                return true;
            };
        }
        // Absent on a source with one set of controls: the panel then shows
        // one slider.
        if (sensor->getRightExposure(value)) {
            hw.get_right_exposure_us = [sensor](int& out) { return sensor->getRightExposure(out); };
            hw.set_right_exposure_us = [sensor](int us) { sensor->setRightExposure(us); };
        }
        if (sensor->getRightGain(value)) {
            hw.get_right_gain = [sensor](int& out) { return sensor->getRightGain(out); };
            hw.set_right_gain = [sensor](int gain) { sensor->setRightGain(gain); };
        }
        viewer.setHardwareControls(std::move(hw));
    };

    // Whether a sensor mode is offered on 2D and 3D: the calibration in use
    // has it, and cndcam_config.yaml has an NSDNet engine for its rectified size --
    // whichever Depth Engine is picked, so both engines offer the same modes.
    // With no calibration yet, or no engines in cndcam_config.yaml, there is nothing
    // to judge by and the check goes no further.
    const auto modeMakesDepth = [&](const cndcam::StereoSensorMode& m) {
        if (calibration.modes.empty()) return true;
        std::string why;
        const int index = pickCalibrationMode(calibration, m.index, m.width, m.height, 0, 0, why);
        cndcam::StereoRectifyParams rp;
        if (index < 0 || !cndcam::expandCalibrationMode(calibration, index, rp)) return false;
        if (viewer_config.engines.empty()) return true;
        const auto* group = nearestBaseline(viewer_config.engines, rp.baseline_m);
        if (!group) return false;
        for (const auto& e : group->sizes)
            if (e.width == rp.outputWidth() && e.height == rp.outputHeight()) return true;
        return false;
    };
    rebuildSensorModeOptions = [&] {
        // Which eye "Save Frame" writes. Drawn beside that button, below Apply,
        // because it belongs to the save rather than to the sensor above. In
        // Preview these are the raw eyes, L and R, before rectification; the
        // 2D view's own row names its rectified eye, L' or R'.
        cndcam::viewer::OptionControl save_eye{
            "Save Frame Eye", {"L", "R", "L+R"}, save_eye_row,
            [&](int row) { save_eye_row = row; }, "Save Frame"};

        // Beside it: which of the two things the save writes. Only offered when
        // the source can hand a mosaic over at all -- rebuilt on every reopen,
        // like the rows below, so switching to a camera that cannot do this
        // takes the row away rather than leaving a choice that does nothing.
        //
        // Having it here rather than on the command line is the point: it is a
        // decision made per capture, in front of the scene being captured, not
        // one taken before the program started.
        std::vector<cndcam::viewer::OptionControl> save_rows;
        save_rows.push_back(std::move(save_eye));
        // The 2D view's frame save has one eye to offer -- the rectified
        // reference -- and says which.
        save_rows.push_back({"Save Frame Eye##2d", {rect_is_right ? "R'" : "L'"}, 0,
                             [](int) {}, "Save Frame##2d"});
        // And in the 2D section, what "Save Depth" writes. Taken as the button
        // is pressed, like the name.
        save_rows.push_back({"Depth Format", {"RAW", "CSV"}, depth_format_row,
                             [&](int row) { depth_format_row = row; },
                             "Save Depth"});
        if (stereo_source && stereo_source->as<cndcam::IStereoRawPlanes>()) {
            save_rows.push_back({"Save Format", {"PNG", "RAW"}, save_format_row,
                                 [&](int row) {
                                     save_format_row = row;
                                     save_raw.store(row == 1);
                                 },
                                 "Save Frame"});
        }

        // Which usage profile the next Apply opens with: the files in usage/
        // beside the installed module profile's directory, then the user's
        // own in /var/lib/nexell_swisp/usage (marked "(user)"). The list is
        // read again on every rebuild, so a file added while the demo runs
        // shows.
        {
            usage_files.clear();
            std::vector<std::string> labels;
            std::string module;
#ifdef CNDCAM_VIEWER_WITH_SWISP
            module = nexell::swisp::IspSession::installedModuleProfile();
#endif
            const auto addDir = [&](const std::filesystem::path& dir, const char* suffix) {
                if (dir.empty()) return;
                std::error_code ec;
                std::vector<std::string> found;
                for (const auto& e : std::filesystem::directory_iterator(dir, ec))
                    if (e.path().extension() == ".yaml") found.push_back(e.path().string());
                std::sort(found.begin(), found.end());
                for (const auto& f : found) {
                    usage_files.push_back(usagePath(f));
                    labels.push_back(std::filesystem::path(f).stem().string() + suffix);
                }
            };
            addDir(module.empty()
                       ? std::filesystem::path()
                       : (std::filesystem::path(module).parent_path() / ".." / "usage").lexically_normal(),
                   "");
            if (!module.empty()) addDir("/var/lib/nexell_swisp/usage", " (user)");
            // The module's file somewhere else than usage/ still gets a row.
            if (!module_usage.empty() &&
                std::find(usage_files.begin(), usage_files.end(), module_usage) == usage_files.end()) {
                usage_files.insert(usage_files.begin(), module_usage);
                labels.insert(labels.begin(), std::filesystem::path(module_usage).stem().string());
            }
            // The pick stands across rebuilds (a sensor-mode pick rebuilds
            // the rows too); with none yet, or a file gone since, the row
            // shows what the source runs on.
            const auto rowOf = [&](const std::string& f) {
                return static_cast<int>(std::find(usage_files.begin(), usage_files.end(), f) -
                                        usage_files.begin());
            };
            int usage_row = rowOf(usage_pick);
            if (usage_row == static_cast<int>(usage_files.size())) usage_row = rowOf(usage_opened);
            if (usage_row == static_cast<int>(usage_files.size())) usage_row = 0;
            if (usage_files.empty()) {
                // No SW ISP usage profiles: the source opens with none.
                labels.push_back("none");
                usage_pick.clear();
            } else {
                usage_pick = usage_files[usage_row];
            }
            save_rows.push_back({"ISP Usage", std::move(labels), usage_row,
                                 [&](int row) {
                                     if (row < 0 || row >= static_cast<int>(usage_files.size()))
                                         return;
                                     usage_pick = usage_files[row];
                                     std::cout << "[Demo] usage profile " << usage_pick
                                               << " selected (not applied yet)\n";
                                 }});
        }

        auto* modes = stereo_source ? stereo_source->as<cndcam::IStereoSensorModes>() : nullptr;
        sensor_modes = modes ? modes->sensorModes() : std::vector<cndcam::StereoSensorMode>{};
        if (sensor_modes.empty()) {
            save_rows.push_back(pairStageRow());
            save_rows.push_back(calibRow());
            save_rows.push_back(depthRow());
            viewer.setOptions(std::move(save_rows));
            return;
        }

        // Start the rows on whatever the source was actually opened with, so
        // the panel agrees with the running stream instead of resetting it on
        // the first Apply.
        if (!sensor_mode_rows_synced) {
            const int current = modes->currentSensorMode();
            for (size_t i = 0; i < sensor_modes.size(); ++i) {
                if (sensor_modes[i].index != current) continue;
                selected_mode_row = static_cast<int>(i);
                break;
            }
            const auto& fps = sensor_modes[selected_mode_row].fps;
            const auto hit = std::find(fps.begin(), fps.end(), sp.fps);
            if (hit != fps.end())
                selected_fps_row = static_cast<int>(std::distance(fps.begin(), hit));
            sensor_mode_rows_synced = true;
        }

        selected_mode_row =
            std::min(std::max(selected_mode_row, 0), static_cast<int>(sensor_modes.size()) - 1);
        const auto& mode = sensor_modes[selected_mode_row];
        selected_fps_row =
            std::min(std::max(selected_fps_row, 0), static_cast<int>(mode.fps.size()) - 1);

        // The size only: the sensor mode number means nothing to someone
        // picking a resolution (the log still names it). Every s5k3lu mode
        // has a size of its own, so the size alone tells them apart.
        std::vector<std::string> mode_labels;
        for (const auto& entry : sensor_modes) {
            mode_labels.push_back(std::to_string(entry.width) + "x" +
                                  std::to_string(entry.height));
        }
        std::vector<std::string> fps_labels;
        for (int rate : mode.fps) fps_labels.push_back(std::to_string(rate) + " fps");

        const int keep_fps = mode.fps[selected_fps_row];
        // On 2D and 3D, only the modes modeMakesDepth() offers (cndcam_config.yaml's
        // engine sizes). The one running stays listed, marked, so the row does
        // not claim a mode that is not open. Preview lists them all.
        std::vector<std::string> depth_labels;
        std::vector<int> depth_rows;   // index into sensor_modes per entry
        int depth_selected = 0;
        for (size_t i = 0; i < sensor_modes.size(); ++i) {
            const bool ok = modeMakesDepth(sensor_modes[i]);
            const bool current = static_cast<int>(i) == selected_mode_row;
            if (!ok && !current) continue;
            if (current) depth_selected = static_cast<int>(depth_rows.size());
            depth_rows.push_back(static_cast<int>(i));
            depth_labels.push_back(mode_labels[i] + (ok ? "" : "  (no depth)"));
        }
        const auto onDepthView = [&] {
            return viewer.currentView() != cndcam::viewer::ImageViewer::View::Preview;
        };
        const auto pickMode = [&, keep_fps](int row) {
                 selected_mode_row = row;
                 // The new mode brings its own frame rates. Keep the one that
                 // was showing if it is still allowed, otherwise fall back to
                 // the fastest the mode offers.
                 const auto& next = sensor_modes[row].fps;
                 const auto hit = std::find(next.begin(), next.end(), keep_fps);
                 selected_fps_row = hit != next.end()
                                        ? static_cast<int>(std::distance(next.begin(), hit))
                                        : static_cast<int>(next.size()) - 1;
                 rebuildSensorModeOptions();
        };
        std::vector<cndcam::viewer::OptionControl> rows = std::move(save_rows);
        rows.insert(rows.end(), {
            {"Sensor Mode", std::move(mode_labels), selected_mode_row, pickMode, "",
             [&, onDepthView] { return source_mode == 0 && !onDepthView(); }},
            {"Sensor Mode", std::move(depth_labels), depth_selected,
             [pickMode, depth_rows](int row) { pickMode(depth_rows[row]); }, "",
             [&, onDepthView] { return source_mode == 0 && onDepthView(); }},
            {"Capture FPS", std::move(fps_labels), selected_fps_row,
             [&](int row) { selected_fps_row = row; }, "", [&] { return source_mode == 0; }},
        });
        rows.push_back(pairStageRow());
        rows.push_back(calibRow());
        rows.push_back(depthRow());
        for (auto& r : sgbmRows()) rows.push_back(std::move(r));
        viewer.setOptions(std::move(rows));
    };
    applySensorFlags();
    rebuildSensorModeOptions();
    refreshHardwareControls();

    // What Apply asked for, run once the frame it was pressed in is done: the
    // reopen blocks the GUI thread while it builds the pipeline and opens.
    bool pending_reopen = false;
    bool pending_files = false;
    // What the About window's Device section was last worked out for.
    bool about_streaming = false;
    const void* about_source = nullptr;
    // The reopen waits one pass, so the frame that shows "Opening..." is
    // drawn before the open holds the GUI thread.
    bool pending_shown = false;
    int pending_left = -1, pending_right = -1;

    viewer.setSourceSelector({"Source", {"Device", "Image Pair"}, source_mode,
                              [&](int index) { source_mode = index; }});

    // Clicking a row only records the choice; nothing is opened until Apply is
    // pressed. This keeps a mis-click from tearing down a working stream, and
    // lets both cameras plus the fps be settled before a single reopen.
    viewer.setDeviceSelectors({
        {[&] { return buildCameraDeviceEntries(selected_left); },
         [&](int index) {
             const auto nodes = probeCnsCaptureNodes();
             if (index < 0 || static_cast<size_t>(index) >= nodes.size()) return;
             selected_left = nodes[index].index;
             std::cout << "[CNS] left=/dev/video" << selected_left << " selected (not applied yet)\n";
         },
         "Left Camera", [&] { return source_mode == 0; }},
        {[&] { return buildCameraDeviceEntries(selected_right); },
         [&](int index) {
             const auto nodes = probeCnsCaptureNodes();
             if (index < 0 || static_cast<size_t>(index) >= nodes.size()) return;
             selected_right = nodes[index].index;
             std::cout << "[CNS] right=/dev/video" << selected_right << " selected (not applied yet)\n";
         },
         "Right Camera", [&] { return source_mode == 0; }},
    });
    // Startup and the Apply button share validation and the deferred open path.
    const auto requestApply = [&] {
        if (pending_reopen || pending_files) return;
        if (depth_row == 1) {
            // The engine is cndcam_config.yaml's for the mode, picked when the
            // pipeline is built.
            if (viewer_config.engines.empty()) {
                CNDCAM_LOG_WARN("CNS", "Depth Engine is NSDNet, but cndcam_config.yaml has no engines");
                ctx.setStatus("Fail");
                return;
            }
        }
        if (source_mode == 1) {
            std::error_code ec;
            if (pair_left.empty() || pair_right.empty()) {
                CNDCAM_LOG_WARN("CNS", "name both images of the pair before applying");
                ctx.setStatus("Fail");
                return;
            }
            if (!std::filesystem::is_regular_file(pair_left, ec) ||
                !std::filesystem::is_regular_file(pair_right, ec)) {
                CNDCAM_LOG_WARN("CNS", "no such image: "
                          << (std::filesystem::is_regular_file(pair_left, ec) ? pair_right : pair_left));
                ctx.setStatus("Fail");
                return;
            }
            if (calib_file.empty() || !std::filesystem::is_regular_file(calib_file, ec)) {
                CNDCAM_LOG_WARN("CNS", "an image pair needs a calibration file"
                          << (calib_file.empty() ? std::string() : ": no such file " + calib_file));
                ctx.setStatus("Fail");
                return;
            }
            pending_files = true;
            pending_shown = false;
            viewer.setOverlayText("Opening...");
            return;
        }
        if (calib_row == 1) {
            std::error_code ec;
            if (calib_file.empty() || !std::filesystem::is_regular_file(calib_file, ec)) {
                CNDCAM_LOG_WARN("CNS", "Calibration is File: "
                          << (calib_file.empty() ? std::string("name the file")
                                                 : "no such file " + calib_file));
                ctx.setStatus("Fail");
                return;
            }
        }
        // One device per eye: two distinct nodes. Each CNS sensor has its
        // own node, and one node cannot be opened twice at once.
        if (selected_left < 0 || selected_right < 0) {
            CNDCAM_LOG_ERROR("CNS", "pick a left and a right camera before applying");
            ctx.setStatus("Fail");
            return;
        }
        if (selected_left == selected_right) {
            CNDCAM_LOG_ERROR("CNS", "/dev/video" << selected_left
                      << " is picked as both left and right; pick a different camera for each eye");
            ctx.setStatus("Fail");
            return;
        }
        pending_left = selected_left;
        pending_right = selected_right;
        pending_reopen = true;
        pending_shown = false;
        viewer.setOverlayText("Opening...");
    };
    viewer.setActions({
        {"Apply", requestApply},
        {"Save Frame",
         {},
         // Last in the panel, under its own header: taking a frame is not one
         // more step in setting the camera up, which is what everything above
         // it is. One header for every save, split by what each view shows and
         // offered only on that view, so what is saved is what is on screen:
         // Preview the raw pair, 2D the rectified eye and its depth. 3D has
         // nothing of its own to save.
         "Capture",
         [&] { return viewer.currentView() == cndcam::viewer::ImageViewer::View::Preview; },
         "Preview",
         // The frame itself, not the window: the worker writes the pair it
         // just handed to Preview, at the capture's own resolution, and the
         // ones after it for a count above 1 -- see saveFrame() for the names.
         [&](int count) {
             {
                 std::lock_guard<std::mutex> lock(save_target_mutex);
                 frame_target_pending = saveTarget(frame_name, count);
             }
             save_frame_request = save_eye_row;
         }},
        {"Save Frame##2d", {}, "Capture",
         [&] { return viewer.currentView() == cndcam::viewer::ImageViewer::View::View2D; },
         "2D",
         // The next `count` rectified reference eyes, as PNG, beside the
         // depth the engine computed from them.
         [&](int count) {
             std::lock_guard<std::mutex> lock(save_target_mutex);
             rect_target = saveTarget(rect_name, count);
             save_rect_remaining = count;
         }},
        {"Save Depth", {}, "Capture",
         [&] { return viewer.currentView() == cndcam::viewer::ImageViewer::View::View2D; },
         "2D",
         // The next `count` depths the engine produces, as RAW or CSV -- see
         // DepthFormat.
         [&](int count) {
             std::lock_guard<std::mutex> lock(save_target_mutex);
             depth_target = saveTarget(depth_name, count);
             depth_format = depth_format_row == 1 ? DepthFormat::Csv : DepthFormat::Raw;
             save_depth_remaining = count;
         }},
    });
    // A name above each button, since one name shared by both would have the
    // pair and the depth write over each other. See SaveTarget for what is
    // done with each.
    const std::vector<std::string> kImageTypes = {".png", ".jpg", ".jpeg", ".bmp", ".tif", ".tiff"};
    viewer.setTextFields({
        // The pair Image Pair opens: what Save Frame writes, L and R.
        {"Left Image", pair_left, "the left eye, e.g. frame_..._left.png",
         [&](const std::string& text) { pair_left = text; }, "",
         [&] { return source_mode == 1; }, true, kImageTypes},
        {"Right Image", pair_right, "the right eye",
         [&](const std::string& text) { pair_right = text; }, "",
         [&] { return source_mode == 1; }, true, kImageTypes},
        // A camera's when Calibration is File; an image pair's always.
        {"Calibration File", calib_file, "the calibration YAML",
         [&](const std::string& text) { calib_file = text; }, "",
         [&] { return source_mode == 1 || calib_row == 1; }, true, {".yaml", ".yml"}},
        {"Frame Name", "", "empty: frame_<time>_<eye>",
         [&](const std::string& text) { frame_name = text; }, "Save Frame"},
        {"Frame Name##2d", "", rect_is_right ? "empty: frame_<time>_R_rect"
                                             : "empty: frame_<time>_L_rect",
         [&](const std::string& text) { rect_name = text; }, "Save Frame##2d"},
        {"Depth Name", "", "empty: frame_<time>_depth_<W>x<H>",
         [&](const std::string& text) { depth_name = text; }, "Save Depth"},
    });
    if (stereo_source) {
        viewer.setWindowTitle(std::string("cndcam-viewer  -  CNS  -  ") +
                              std::string(cndcam::toString(stereo_model)) + "  -  " +
                              cfg.depth_backend);
    }
    {
        cndcam::viewer::SessionBar tabs;
        tabs.tab_preview = true;
        tabs.tab_3d = true;
        tabs.tab_calibration = true;
        tabs.tab_validation = true;
        ctx.setTabs(std::move(tabs));
    }
    std::cout << "[CNS] Starting main loop. (Swap LR: " << (cfg.swap_lr ? "ON" : "OFF") << ")\n";
    // A dead worker (grab failure) no longer ends the demo: the viewer stays up
    // so the user can pick a different Left/Right pair and retry without
    // relaunching. Only closing the window ends the loop.
    bool reported_pipeline_stopped = false;
    SessionEnd session_end = SessionEnd::Switch;
    PreviewTiming timing;
#ifdef CNDCAM_DEMO_PROFILE
    uint64_t profile_frame = 0;
#endif
    // Once a stream has settled -- every stage it runs allocated, which the
    // first frames and the stages' first use do -- say what each part holds.
    // The source after its pairs, the rest after depth frames, since Preview
    // runs no depth. Again after a different source is opened.
    constexpr int kMemoryReportAfter = 30;
    const void* memory_source = nullptr;
    int memory_pairs = 0;
    int memory_frames = 0;
    MemoryMb memory;
    ProcessorLoad load;
    SensorInfo sensor;
    // Frames are handed to the viewer first and drawn by the spinOnce() that
    // ends the pass, so one that arrives while spinOnce() waits is on screen in
    // the same pass rather than the next. The workers wake that wait.
    // Open the default pair once; failures remain visible and can be retried
    // with Apply after changing the selection.
    if (startup.auto_apply && !stereo_source) requestApply();
    while (true) {
        cndcam::Frame frame;
        cndcam::StereoFrame stereo;
#ifdef CNDCAM_DEMO_PROFILE
        FrameProfile profile;
#endif
        bool have_frame = false;
        bool have_stereo = false;
        {
            std::lock_guard<std::mutex> lock(latest_frame_mutex);
            if (latest_frame_ready) {
                frame = std::move(latest_frame);
#ifdef CNDCAM_DEMO_PROFILE
                profile = latest_profile;
#endif
                latest_frame_ready = false;
                have_frame = true;
            }
            if (latest_stereo_ready) {
                stereo = std::move(latest_stereo);
                latest_stereo_ready = false;
                have_stereo = true;
            }
        }
        if (have_stereo) {
            const cndcam::StereoCaptureMeta& capture = stereo.capture;
            // Stage stamps only: the V4L2 buffer timestamps are on the Tegra
            // VI's own clock, 27.8 s off CLOCK_MONOTONIC, so the totals start
            // at the wait for a buffer rather than at the sensor.
            if (capture.left_dequeued_ns != 0 && capture.right_dequeued_ns != 0) {
                timing.isp.add(stampMs(capture.left_dequeued_ns, capture.left_downloaded_ns));
            }
            if (have_frame && frame.pipeline_depth_ns != 0) {
                timing.rectify.add(stampMs(frame.pipeline_started_ns, frame.pipeline_rectified_ns));
                timing.depth.add(stampMs(frame.pipeline_rectified_ns, frame.pipeline_depth_ns));
            }
            const uint64_t showing_ns = steadyNowNs();
            timing.pair_rate.tick(showing_ns);
            if (have_frame) timing.depth_rate.tick(showing_ns);
#ifdef CNDCAM_DEMO_PROFILE
            if (have_frame && ++profile_frame % 30 == 0) {
                CNDCAM_LOGF(::cndcam::LogLevel::Info, "timing", "frame %llu: measurement every 30 completed depth frames\n",
                             static_cast<unsigned long long>(profile_frame));
                const auto row = [](const char* name, double ms) {
                    CNDCAM_LOGF(::cndcam::LogLevel::Info, "timing", "%-52s %.3f ms\n", name, ms);
                };
                row("grab wait / delivery (ISP runs in SDK threads)", profile.grab_ms);
                row(profile.cuda ? "GPU rectification (device buffers)" : "Rectification (host path)",
                    profile.rectify_ms);
                row(profile.cuda ? "Depth calcCuda host elapsed (excludes global wait)" :
                                   "Depth calc (excludes queue)", profile.depth_ms);
                row("depth worker queue wait (excluded from compute)", profile.queue_ms);
                row("whole-device GPU completion wait", profile.gpu_wait_ms);
                row("processing sum (rectify + depth + GPU wait)",
                    profile.rectify_ms + profile.depth_ms + profile.gpu_wait_ms);
                const auto& c = frame.stereo_capture;
                if (c.left_dequeued_ns != 0 && c.left_downloaded_ns >= c.left_dequeued_ns)
                    CNDCAM_LOGF(::cndcam::LogLevel::Info, "capture timing", "SDK left ISP + optional readback %.3f ms\n",
                                 stampMs(c.left_dequeued_ns, c.left_downloaded_ns));
                CNDCAM_LOGF(::cndcam::LogLevel::Info, "capture timing", "SDK capture overlaps compute; do not sum. "
                                     "GPU completion may include concurrent ISP/Preview work.\n");
            }
#endif
            if (capture.left_dequeued_ns != 0 && capture.right_dequeued_ns != 0) {
                if (have_frame) {
                    // Same start as the Preview total: the wait for the buffer
                    // is part of what a frame costs end to end.
                    timing.total.add(stampMs(std::min(capture.left_wait_started_ns,
                                                      capture.right_wait_started_ns), showing_ns));
                }
                const double preview_ms = preview_total_ms.load(std::memory_order_relaxed);
                if (preview_ms > 0.0) timing.preview_total.add(preview_ms);
            }
            if (stereo_source.get() != memory_source) {
                memory_source = stereo_source.get();
                memory_pairs = memory_frames = 0;
                memory = MemoryMb{};
                sensor.reset();
            }
            sensor.add(capture);
            // Asked with every pair rather than once: a camera reopened from
            // the panel can come back in another mode on the same source.
            auto* stream_info = stereo_source
                ? stereo_source->as<cndcam::IStereoStreamInfo>() : nullptr;
            sensor.have_stream = stream_info && stream_info->streamInfo(sensor.stream);
            sensor.readTemperature(stereo_source.get());
            if (++memory_pairs == kMemoryReportAfter) measureSource(stereo_source.get(), memory);
            if (have_frame) {
                viewer.update(frame);
                timing.show.add(stampMs(showing_ns, steadyNowNs()));
                if (++memory_frames == kMemoryReportAfter)
                    measurePipeline(pipeline, viewer, memory);
            }
        }
        // Every pass rather than with a pair, so the load keeps moving when the
        // stream does not.
        load.sample();
        viewer.setPreviewPanel(infoPanel(sensor, timing, memory, load, true));
        viewer.setView2DPanel(infoPanel(sensor, timing, memory, load, false));
        viewer.setModuleTemperature(sensor.temperature_valid ? sensor.temperature_c : std::numeric_limits<double>::quiet_NaN());

        if (pipeline_finished.load()) {
            if (!reported_pipeline_stopped) {
                CNDCAM_LOG_WARN("CNS", "Streaming stopped; pick a camera in the Devices "
                             "panel to retry.");
                reported_pipeline_stopped = true;
            }
        } else {
            reported_pipeline_stopped = false;
        }

        if (capture_lost.exchange(false)) {
            viewer.setOverlayText("");
            std::cout << "[CNS] closing the camera that stopped delivering\n";
            pipeline_running = false;
            stage_cv.notify_all();
            if (pipeline_worker.joinable()) pipeline_worker.join();
            if (depth_worker.joinable()) depth_worker.join();
            viewer.setHardwareControls({});
            if (stereo_source) stereo_source->close();
            stereo_source.reset();
            ctx.setStatus("Not connected");
        }
        ctx.streaming = stereo_source && pipeline_running.load();
        // The About window's Device section, worked out again only when the
        // stream starts, stops or changes source: the module serials come from
        // the EEPROM headers. Those are found per side by the sensor driver, so
        // they are the module on the CNS ports, the one this session streams.
        if (ctx.streaming != about_streaming || stereo_source.get() != about_source) {
            about_streaming = ctx.streaming;
            about_source = stereo_source.get();
            std::vector<cndcam::viewer::InfoRow> rows;
            if (ctx.streaming && source_is_camera) {
                rows.push_back({"Camera", std::string(cndcam::toString(stereo_model)), {}});
                rows.push_back({"Calibration serial", moduleSerial(cndcam::CameraSide::Left), {}});
            } else if (ctx.streaming) {
                rows.push_back({"Camera", "None (saved images or test pattern)", {}});
            }
            ctx.setDeviceInfo(std::move(rows));
        }

        if (!viewer.spinOnce()) { session_end = SessionEnd::WindowClosed; break; }
        if (ctx.switchRequested()) { session_end = SessionEnd::Switch; break; }
        if ((pending_reopen || pending_files) && !pending_shown) {
            pending_shown = true;   // drawn by the next spinOnce(); open after it
        } else if (pending_reopen || pending_files) {
            if (pending_reopen) reopenGmslSource(pending_left, pending_right);
            else reopenFilePair(pair_left, pair_right);
            ctx.setStatus(reopen_ok && !engine_missing ? std::string() : std::string("Fail"));
            // Up until the new stream's first picture.
            if (reopen_ok) viewer.hideOverlayOnFrame();
            else viewer.setOverlayText("");
            pending_reopen = pending_files = false;
        }
    }

    // WorkerGuard also covers this, but stop the worker before the session
    // returns, so no frame is handed to the viewer after it.
    pipeline_running = false;
    if (stereo_source) stereo_source->close();
    stage_cv.notify_all();
    if (pipeline_worker.joinable()) pipeline_worker.join();
    if (depth_worker.joinable()) depth_worker.join();
#if defined(CNDCAM_VIEWER_CNS_CUDA)
    // Let every stream of the session finish (ISP, depth engine, viewer
    // uploads) before the engines and their memory are released, so no work
    // of this session is still on the device when the next one starts.
    if (const cudaError_t err = cudaDeviceSynchronize(); err != cudaSuccess) {
        CNDCAM_LOG_WARN("CNS", "GPU work of the session did not finish cleanly: "
                                   << cudaGetErrorString(err));
    }
#endif
    pipeline.close();
    ctx.streaming = false;

    std::cout << "[CNS] CNS session closed.\n";
    return session_end;
}

} // namespace cndcam_viewer
