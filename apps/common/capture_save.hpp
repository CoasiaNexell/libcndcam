// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// What the viewer's "Capture" section writes, and how: the file names a save
// is given, the PNG and RAW eye writers, depth as RAW or CSV with a .meta.txt
// beside it, and the thread every file is written on. Shared by the CND and CNS
// sessions so the two save the same way. Header-only.
//
// Everything here is the viewer's own, not a library API.

#include "cndcam/logging.hpp"
#include "cndcam/types.hpp"

#include <opencv2/core.hpp>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <charconv>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <ctime>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace capture {

// localtime_r is POSIX; Windows has the same call as localtime_s, arguments swapped.
inline std::tm localTime(std::time_t t) {
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    return tm;
}

// The CFA pattern, named the way the enum and a V4L2 fourcc name it: after the
// colour of the TOP-LEFT pixel.
//
// Also returns the cvtColor code's name, which is deliberately NOT the same
// word. OpenCV names a pattern after the second and third colours of the SECOND
// row, so this file's GBRG is cvtColor's BayerGR. Reading one as the other
// swaps red and blue and does not fail, so a saved mosaic's name carries the
// first spelling and the log line that announces it carries the second, rather
// than leaving the next reader to guess which convention a name is in.
struct BayerNames {
    const char* pattern;   // top-left-first, as the enum means it
    const char* opencv;    // the cv::COLOR_Bayer** code to decode it with
};

inline bool bayerNames(cndcam::PixelFormat f, BayerNames& out) {
    switch (f) {
        case cndcam::PixelFormat::BAYER_GRBG16: out = {"GRBG", "BayerGB"}; return true;
        case cndcam::PixelFormat::BAYER_RGGB16: out = {"RGGB", "BayerBG"}; return true;
        case cndcam::PixelFormat::BAYER_BGGR16: out = {"BGGR", "BayerRG"}; return true;
        case cndcam::PixelFormat::BAYER_GBRG16: out = {"GBRG", "BayerGR"}; return true;
        default: return false;
    }
}

// One eye, exactly as the capture produced it: full resolution, no scaling and
// no conversion. What Preview draws is this image fitted to a panel, so the
// file is the same picture at the size the matcher actually sees.
inline bool saveEye(const cndcam::ImageBuffer& eye, const std::string& path) {
    if (eye.empty() || eye.data == nullptr) return false;
    // A mosaic belongs to saveRawEye(). Taken as 8-bit colour it would write a
    // file of the right size full of nonsense rather than failing, so refuse it
    // by name instead of letting the type guess below run.
    BayerNames ignored{};
    if (bayerNames(eye.format, ignored)) {
        CNDCAM_LOG_WARN("Demo", path << ": a CFA mosaic is not an image; use saveRawEye");
        return false;
    }
    const int type = eye.format == cndcam::PixelFormat::GRAY8 ? CV_8UC1 : CV_8UC3;
    const cv::Mat view(eye.height, eye.width, type,
                       const_cast<void*>(static_cast<const void*>(eye.data)),
                       static_cast<size_t>(eye.stride));
    // The extension can come from a name typed into the panel, and imwrite
    // throws rather than failing on one it has no writer for. This runs on the
    // capture worker, where an escaped exception ends the program.
    try {
        return cv::imwrite(path, view);
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_WARN("Demo", e.what());
        return false;
    }
}

// One eye's mosaic, before the ISP, as a flat binary file.
//
// The rows are written TIGHTLY PACKED at width * 2 bytes, dropping whatever
// padding the capture's stride carried, so the file is exactly
// width * height * 2 bytes and a reader needs no stride of its own.
//
// Everything needed to read it back is in the NAME the caller built: geometry,
// CFA pattern and bit depth. What the name does not say is fixed by this
// writer and never varies -- little-endian samples, no padding, no header.
inline bool saveRawEye(const cndcam::ImageBuffer& eye, const std::string& path) {
    if (eye.empty() || eye.data == nullptr) return false;
    const std::size_t row_bytes = static_cast<std::size_t>(eye.width) * 2;
    if (eye.stride < static_cast<int>(row_bytes)) return false;

    std::ofstream raw(path, std::ios::binary | std::ios::trunc);
    if (!raw) return false;
    for (int y = 0; y < eye.height; ++y)
        raw.write(reinterpret_cast<const char*>(eye.data + static_cast<std::size_t>(y) * eye.stride),
                  static_cast<std::streamsize>(row_bytes));
    raw.close();
    // An ofstream reports a short write only when it is asked: checking after
    // close catches a full filesystem, which otherwise loses the frame while
    // printing that it saved one.
    if (!raw) {
        CNDCAM_LOG_WARN("Demo", "could not finish writing " << path);
        return false;
    }
    return true;
}

// Where one save puts its files and what it calls them, settled when the
// button is pressed so typing after the press changes nothing.
//
// Every file goes under capture/ in the working directory, made when it is
// not there yet.
//
// `name` is the file name field, and a typed name is used AS TYPED. A run of
// N > 1 puts _1, _2 ... _N in front of the extension; a save that writes two
// eyes puts the eyes' tags there too, as it has two files to make out of one
// name; and a name with no extension gets the format's own, which is the one
// thing added to it -- a PNG cannot be written without one.
//
//   test.png  x3, L      ->  test_1.png  test_2.png  test_3.png
//   test.png  x1, L+R    ->  test_L.png  test_R.png
//
// The tags are the panel's names for the eyes: L and R for a raw eye, before
// rectification, and L_rect and R_rect for a rectified one -- the panel's L'
// and R', spelled without the quote a shell would trip on.
//
// A typed name carries none of what a RAW reader needs, so the log line for
// each file says it: geometry, pattern, byte order.
//
// Left empty, names are built as before -- frame_<time of the press>, then the
// run's number, then the eye, the geometry and the format:
//
//   frame_20261022_153012_L.png
//   frame_20261022_153012_2_L_2000x1500_GBRG16.raw
//   frame_20261022_153012_L_rect.png
//   frame_20261022_153012_2_depth_2000x1500_Z16mm.raw
//
// Either way an existing file of the same name is replaced, and the log says so.
struct SaveTarget {
    std::string dir;
    std::string name;    // as typed; empty for built names
    std::string stamp;   // frame_<time>, for built names
    int total = 1;
};

inline SaveTarget saveTarget(const std::string& name, int total) {
    SaveTarget t;
    t.dir = "capture";
    t.name = name;
    t.total = std::max(1, total);
    const std::time_t now = std::time(nullptr);
    const std::tm tm = localTime(now);
    char stamp[32];
    std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%S", &tm);
    t.stamp = std::string("frame_") + stamp;
    return t;
}

// The path for shot `index` (0-based) of the run. `eye` is the eye's tag or
// empty; `typed_eye` says whether a typed name needs it, i.e. whether this
// save writes two files. `built_tail` is what a built name ends with after the
// eye -- geometry, format and extension.
inline std::string savePath(const SaveTarget& t, int index, const std::string& eye, bool typed_eye,
                     const std::string& built_tail, const char* default_ext) {
    const std::string shot = t.total > 1 ? "_" + std::to_string(index + 1) : std::string();
    std::filesystem::path path(t.dir);
    if (t.name.empty()) {
        path /= t.stamp + shot + (eye.empty() ? std::string() : "_" + eye) + built_tail;
    } else {
        const std::filesystem::path typed(t.name);
        std::string ext = typed.extension().string();
        if (ext.empty()) ext = default_ext;
        const std::string tag = shot + (typed_eye && !eye.empty() ? "_" + eye : std::string());
        path /= (typed.parent_path() / (typed.stem().string() + tag + ext));
    }
    std::error_code ec;
    std::filesystem::create_directories(path.parent_path(), ec);
    return path.string();
}

// Said once per file when a name lands on one that is already there.
inline bool fileExists(const std::string& path) {
    std::error_code ec;
    return std::filesystem::exists(path, ec);
}

// One picture already in host memory (BGR8), as a PNG named like the rest:
// `tag` is what a built name calls it, e.g. "L_rect". A typed name gets no
// tag -- this is one file per shot.
inline void savePicture(const cv::Mat& bgr, const SaveTarget& target, int index,
                        const std::string& tag) {
    const std::string path = savePath(target, index, tag, false, ".png", ".png");
    const bool existed = fileExists(path);
    bool ok = false;
    try {
        ok = cv::imwrite(path, bgr);
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_WARN("Demo", e.what());
    }
    if (ok) {
        std::cout << "[Demo] saved " << path << "  " << bgr.cols << 'x' << bgr.rows
                  << (existed ? "  (replaced the file that was there)" : "") << '\n';
    } else {
        CNDCAM_LOG_WARN("Demo", "could not write " << path);
    }
}

// Which of the two things a frame is gets written. They are alternatives
// rather than a pair: PNG is the finished picture, RAW is the CFA mosaic it was
// demosaiced from, and asking for the mosaic is asking for what the ISP has not
// touched. Writing both would mostly mean writing the same frame twice.
enum class SaveFormat { Png, Raw };

// `which`: 0 left, 1 right, 2 both. `index`: which shot of the run this is.
// Names: see SaveTarget.
//
// The pattern a built RAW name carries is the one this file's enum means: the
// colour of the TOP-LEFT pixel. OpenCV names the same pattern after the second
// row, so GBRG here is cv::COLOR_BayerGR2BGR -- feeding one spelling where the
// other belongs swaps red and blue without failing.
//
// `left_tag`/`right_tag` name the eyes in the files: L and R for the raw pair,
// L_rect and R_rect when what is handed over is rectified already.
inline void saveFrame(const cndcam::StereoFrame& stereo, int which, const SaveTarget& target,
               int index, SaveFormat format, const char* left_tag = "L",
               const char* right_tag = "R") {
    const bool raw = format == SaveFormat::Raw;
    const bool have_it = raw ? (!stereo.raw_left.empty() || !stereo.raw_right.empty())
                             : (!stereo.left.empty() || !stereo.right.empty());
    if (!have_it) {
        if (raw) {
            CNDCAM_LOG_WARN("Demo", "no mosaic in this frame: the source handed over a picture only."
                         " A YUV source has nothing before the ISP to give.");
        } else {
            CNDCAM_LOG_WARN("Demo", "nothing to save: this source is handing over device frames only.");
        }
        return;
    }
    const bool both = which == 2;

    const auto write = [&](const cndcam::ImageBuffer& eye, const char* eye_name) {
        // Silently skip an eye this source did not hand over, so a single-eye
        // frame does not report a failure it was never asked for.
        if (eye.empty()) return;
        const std::string path = savePath(target, index, eye_name, both, ".png", ".png");
        const bool existed = fileExists(path);
        if (saveEye(eye, path)) {
            std::cout << "[Demo] saved " << path << "  " << eye.width << 'x' << eye.height
                      << (existed ? "  (replaced the file that was there)" : "") << '\n';
        } else {
            CNDCAM_LOG_WARN("Demo", "could not write " << path);
        }
    };

    const auto writeRaw = [&](const cndcam::ImageBuffer& eye, const char* eye_name) {
        if (eye.empty()) return;
        BayerNames names{};
        if (!bayerNames(eye.format, names)) {
            CNDCAM_LOG_WARN("Demo", "not saving the " << eye_name
                      << " mosaic: it is not a 16-bit Bayer plane");
            return;
        }
        const std::string tail = "_" + std::to_string(eye.width) + "x" +
                                 std::to_string(eye.height) + "_" + names.pattern + "16.raw";
        const std::string path = savePath(target, index, eye_name, both, tail, ".raw");
        const bool existed = fileExists(path);
        if (saveRawEye(eye, path)) {
            std::cout << "[Demo] saved " << path << "  " << eye.width << 'x' << eye.height
                      << " 16-bit " << names.pattern
                      << " mosaic, little-endian, no padding  (decode with cv::COLOR_"
                      << names.opencv << "2BGR)"
                      << (existed ? "  (replaced the file that was there)" : "") << '\n';
        } else {
            CNDCAM_LOG_WARN("Demo", "could not write " << path);
        }
    };

    if (which == 0 || both) {
        if (raw) writeRaw(stereo.raw_left, left_tag); else write(stereo.left, left_tag);
    }
    if (which == 1 || both) {
        if (raw) writeRaw(stereo.raw_right, right_tag); else write(stereo.right, right_tag);
    }
}

// The two ways "Save Depth" writes a frame's depth.
//
//   RAW  uint16 Z, rows packed at width * 2 bytes, little-endian, no header --
//        the way saveRawEye() writes a mosaic.
//   CSV  the same values as a table the shape of the image: H lines of W
//        numbers, line y holding row y, and nothing else -- no header row,
//        no index column -- so it loads straight into a matrix of the
//        image's own size, np.loadtxt(f, delimiter=",") being (H, W).
//        Coordinates in the table would only repeat the row and column
//        numbers, and every numeric reader trips on the text they bring.
//
//        553,553,554,...
//        552,553,553,...
//
// Either way the value is the frame's Z in its own units -- mm when the depth
// scale is 0.001, which is what every stereo engine here produces -- and 0 is
// "no depth". It is `Frame::depth`, before the disparity filters and before
// anything the 2D view's own filters do to the picture on screen: what the
// engine produced, which is what an analysis wants to look at.
enum class DepthFormat { Raw, Csv };

// One depth taken off a frame, waiting to be written. A copy, since on the
// device path the frame's depth is the engine's own buffer and the next frame
// overwrites it.
struct DepthShot {
    cv::Mat z;   // CV_16UC1, owned
    double scale = 0.001;
    cndcam::Intrinsics intrinsics;
    double baseline_m = 0.0;
    uint64_t seq = 0;
    std::time_t taken = 0;
    SaveTarget target;
    int index = 0;
    DepthFormat format = DepthFormat::Raw;
};

// Everything about the frame a depth file's metadata says, once `shot.z`
// holds its copy of the depth -- which the caller makes, as it alone knows
// whether the depth is on the host or the device.
inline void describeDepthShot(const cndcam::Frame& frame, double baseline_m, DepthShot& shot) {
    shot.scale = frame.intrinsics.depth_scale > 0 ? frame.intrinsics.depth_scale : 0.001;
    shot.intrinsics = frame.intrinsics;
    shot.baseline_m = baseline_m;
    shot.seq = frame.seq;
    shot.taken = std::time(nullptr);
}

// A host frame's Z16 depth, copied. False when the frame has none on the host.
inline bool takeHostDepthShot(const cndcam::Frame& frame, double baseline_m, DepthShot& shot) {
    const cndcam::ImageBuffer& d = frame.depth;
    if (d.empty() || d.format != cndcam::PixelFormat::Z16) return false;
    cv::Mat(d.height, d.width, CV_16UC1, const_cast<uint8_t*>(d.data),
            static_cast<size_t>(d.stride)).copyTo(shot.z);
    describeDepthShot(frame, baseline_m, shot);
    return true;
}

inline bool writeDepthRaw(const cv::Mat& z, const std::string& path) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    const std::size_t row_bytes = static_cast<std::size_t>(z.cols) * sizeof(uint16_t);
    for (int y = 0; y < z.rows; ++y)
        out.write(reinterpret_cast<const char*>(z.ptr<uint16_t>(y)),
                  static_cast<std::streamsize>(row_bytes));
    out.close();
    // Checked after close: that is where a full filesystem shows up.
    return static_cast<bool>(out);
}

inline bool writeDepthCsv(const cv::Mat& z, const std::string& path) {
    std::ofstream out(path, std::ios::binary | std::ios::trunc);
    if (!out) return false;
    // One row at a time through to_chars: a 1280x960 frame is 1.2 million
    // numbers, and formatting them one stream insertion at a time costs
    // several times more than writing them.
    std::string line;
    line.reserve(static_cast<std::size_t>(z.cols) * 6 + 2);
    char number[16];
    const auto append = [&](unsigned value) {
        const auto r = std::to_chars(number, number + sizeof number, value);
        line.append(number, r.ptr);
    };
    for (int y = 0; y < z.rows; ++y) {
        line.clear();
        const uint16_t* row = z.ptr<uint16_t>(y);
        for (int x = 0; x < z.cols; ++x) {
            if (x) line += ',';
            append(row[x]);
        }
        line += '\n';
        out.write(line.data(), static_cast<std::streamsize>(line.size()));
    }
    out.close();
    return static_cast<bool>(out);
}

// Beside every depth file, <file without its extension>.meta.txt: what the
// file is and what it takes to use it. A typed name carries none of it, and
// fx and the baseline are what turn Z back into disparity, d = fx * B / Z, or
// into a point.
inline void writeDepthMeta(const DepthShot& shot, const std::string& path) {
    std::filesystem::path meta(path);
    meta.replace_extension(".meta.txt");
    std::ofstream out(meta);
    if (!out) return;
    const std::tm tm = localTime(shot.taken);
    char when[32];
    std::strftime(when, sizeof when, "%Y-%m-%d %H:%M:%S", &tm);
    out << "file: " << std::filesystem::path(path).filename().string() << '\n'
        << "format: "
        << (shot.format == DepthFormat::Csv
                ? "csv, height lines of width values, line y = row y; no header"
                : "raw uint16, little-endian, rows packed, no header")
        << '\n'
        << "width: " << shot.z.cols << '\n'
        << "height: " << shot.z.rows << '\n'
        << "unit: " << shot.scale * 1000.0 << " mm per count; 0 = no depth\n"
        << "values: Z (distance along the optical axis), before any filter\n"
        << "image: rectified left view\n"
        << "fx: " << shot.intrinsics.fx << '\n'
        << "fy: " << shot.intrinsics.fy << '\n'
        << "cx: " << shot.intrinsics.cx << '\n'
        << "cy: " << shot.intrinsics.cy << '\n';
    if (shot.baseline_m > 0.0) out << "baseline_mm: " << shot.baseline_m * 1000.0 << '\n';
    out
        << "seq: " << shot.seq << '\n'
        << "time: " << when << '\n';
}

inline void writeDepthShot(const DepthShot& shot) {
    const bool csv = shot.format == DepthFormat::Csv;
    const bool mm = std::abs(shot.scale - 0.001) < 1e-9;
    const std::string tail = "_" + std::to_string(shot.z.cols) + "x" +
                             std::to_string(shot.z.rows) + (mm ? "_Z16mm" : "_Z16") +
                             (csv ? ".csv" : ".raw");
    const std::string path =
        savePath(shot.target, shot.index, "depth", false, tail, csv ? ".csv" : ".raw");
    const bool existed = fileExists(path);
    if (!(csv ? writeDepthCsv(shot.z, path) : writeDepthRaw(shot.z, path))) {
        CNDCAM_LOG_WARN("Demo", "could not write " << path);
        return;
    }
    writeDepthMeta(shot, path);
    std::cout << "[Demo] saved " << path << "  " << shot.z.cols << 'x' << shot.z.rows
              << (csv ? " CSV table of Z" : " uint16 Z, little-endian, no padding") << ", "
              << shot.scale * 1000.0 << " mm per count, 0 = no depth"
              << (existed ? "  (replaced the file that was there)" : "") << '\n';
}

// Writes every save on a thread of its own -- frames and depth alike -- so a
// run of them costs the worker that took it a copy per frame and not a file.
// A PNG of 2000x1500 is tens of milliseconds of compression and a depth CSV
// about 13 MB of text; done inline, either held the capture or the depth
// stage for a frame or more each time, and a run came out with frames missing
// between its shots.
//
// Jobs queue in memory while the disk catches up, up to a limit past which they
// are dropped and said so rather than let grow without bound. Whatever is
// queued when the demo exits is still written.
class SaveWriter {
public:
    static constexpr std::size_t kMaxQueuedBytes = 1024u * 1024u * 1024u;

    SaveWriter() : thread_([this] { run(); }) {}
    ~SaveWriter() {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            stopping_ = true;
        }
        cv_.notify_all();
        thread_.join();
    }

    // `job` owns the pixels it writes; `bytes` is how much memory that is, and
    // `what` names it in the message when it does not fit.
    void push(std::size_t bytes, std::function<void()> job, const std::string& what) {
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (queued_bytes_ + bytes > kMaxQueuedBytes) {
                CNDCAM_LOG_WARN("Demo", what << " dropped: " << queue_.size()
                          << " saves are still waiting for the disk");
                return;
            }
            queued_bytes_ += bytes;
            queue_.push_back({bytes, std::move(job)});
        }
        cv_.notify_one();
    }

private:
    struct Job {
        std::size_t bytes = 0;
        std::function<void()> write;
    };

    void run() {
        for (;;) {
            Job job;
            {
                std::unique_lock<std::mutex> lock(mutex_);
                cv_.wait(lock, [&] { return stopping_ || !queue_.empty(); });
                if (queue_.empty()) return;   // stopping, and nothing left
                job = std::move(queue_.front());
                queue_.pop_front();
            }
            job.write();
            {
                std::lock_guard<std::mutex> lock(mutex_);
                queued_bytes_ -= job.bytes;
            }
        }
    }

    std::mutex mutex_;
    std::condition_variable cv_;
    std::deque<Job> queue_;
    std::size_t queued_bytes_ = 0;
    bool stopping_ = false;
    std::thread thread_;
};

// The planes of `stereo` one save will write, copied out of the capture: its
// views point at buffers the source hands back to the driver a few frames on,
// long before a queued save gets to them. Everything else is left empty, which
// saveFrame() already reads as "not handed over".
inline cndcam::StereoFrame copyForSave(const cndcam::StereoFrame& stereo, int which, bool raw,
                                std::size_t* bytes) {
    auto store = std::make_shared<std::vector<std::vector<uint8_t>>>();
    store->reserve(2);
    *bytes = 0;
    const auto copy = [&](const cndcam::ImageBuffer& in) {
        cndcam::ImageBuffer out;
        if (in.empty() || in.data == nullptr) return out;
        const std::size_t size = static_cast<std::size_t>(in.stride) * in.height;
        store->emplace_back(in.data, in.data + size);
        *bytes += size;
        out = in;
        out.data = store->back().data();
        return out;
    };
    cndcam::StereoFrame out;
    const bool left = which == 0 || which == 2;
    const bool right = which == 1 || which == 2;
    if (raw) {
        if (left) out.raw_left = copy(stereo.raw_left);
        if (right) out.raw_right = copy(stereo.raw_right);
    } else {
        if (left) out.left = copy(stereo.left);
        if (right) out.right = copy(stereo.right);
    }
    out.holder = store;
    return out;
}

} // namespace capture
