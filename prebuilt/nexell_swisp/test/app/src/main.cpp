// swisp_conform - conformance test for an installed Nexell SW ISP (libnexell-swisp).
//
// Runs each case of the kit through the public API only
// (IspSession::openRaw + setConfig + process, IspConfig from the case),
// saves the output, and compares it with the golden that came with the kit.
// Case format: CASE_FORMAT.md (swisp-conform-case/1).

#include "mini_json.hpp"
#include "png.hpp"
#include "sha256.hpp"

#include <nexell/swisp/isp_config.hpp>
#include <nexell/swisp/isp_config_io.hpp>
#include <nexell/swisp/log.hpp>
#include <nexell/swisp/session.hpp>
#include <nexell/swisp/status.hpp>
#include <nexell/swisp/types.hpp>
#include <nexell/swisp/version.hpp>

#include <algorithm>
#include <array>
#include <cctype>
#include <ctime>
#include <map>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <unistd.h>
#include <vector>

namespace fs = std::filesystem;
namespace sw = nexell::swisp;
using conform::Json;
using conform::jsonEscape;

namespace {

constexpr const char* kAppVersion = "1.0.0";
constexpr const char* kCaseFormat = "swisp-conform-case/1";
const char* const kEyeSuffix[2] = {"l", "r"};

// --- small helpers -----------------------------------------------------------

bool readFile(const fs::path& p, std::vector<uint8_t>& out, std::string& err) {
    std::ifstream f(p, std::ios::binary);
    if (!f) { err = "cannot open " + p.string(); return false; }
    f.seekg(0, std::ios::end);
    const std::streamoff n = f.tellg();
    f.seekg(0, std::ios::beg);
    out.resize(static_cast<size_t>(n));
    if (n > 0 && !f.read(reinterpret_cast<char*>(out.data()), n)) { err = "cannot read " + p.string(); return false; }
    return true;
}

bool readText(const fs::path& p, std::string& out) {
    std::ifstream f(p, std::ios::binary);
    if (!f) return false;
    std::ostringstream ss;
    ss << f.rdbuf();
    out = ss.str();
    return true;
}

bool writeFile(const fs::path& p, const void* data, size_t n) {
    std::ofstream f(p, std::ios::binary | std::ios::trunc);
    if (!f) return false;
    f.write(static_cast<const char*>(data), static_cast<std::streamsize>(n));
    return static_cast<bool>(f);
}

bool writeText(const fs::path& p, const std::string& s) { return writeFile(p, s.data(), s.size()); }

std::string fileSha256(const fs::path& p) {
    std::vector<uint8_t> d;
    std::string err;
    if (!readFile(p, d, err)) return "";
    return conform::Sha256::of(d.data(), d.size());
}

std::string fmt(const char* f, double v) {
    char b[64];
    std::snprintf(b, sizeof b, f, v);
    return b;
}

// The L4T release line and its major ("r36", "r39"), or empty off Jetson.
void l4tInfo(std::string& line, std::string& key) {
    line.clear();
    key.clear();
    std::ifstream f("/etc/nv_tegra_release");
    if (!f) return;
    std::getline(f, line);
    if (!line.empty() && line[0] == '#') line.erase(0, 1);
    while (!line.empty() && line[0] == ' ') line.erase(0, 1);
    // "R36 (release), REVISION: 4.4, ..."
    if (line.size() > 1 && line[0] == 'R') {
        size_t k = 1;
        while (k < line.size() && std::isdigit(static_cast<unsigned char>(line[k]))) ++k;
        key = "r" + line.substr(1, k - 1);
    }
}

std::string hostName() {
    char b[256] = {};
    if (gethostname(b, sizeof b - 1) != 0) return "";
    return b;
}

std::string nowIso() {
    std::time_t t = std::time(nullptr);
    char b[64];
    std::strftime(b, sizeof b, "%Y-%m-%dT%H:%M:%S%z", std::localtime(&t));
    return b;
}

// --- library log capture -------------------------------------------------------

std::mutex g_log_mutex;
std::string g_log;   // The current case's library messages.
bool g_echo = false;

const char* levelName(sw::LogLevel l) {
    switch (l) {
    case sw::LogLevel::Trace: return "T";
    case sw::LogLevel::Debug: return "D";
    case sw::LogLevel::Info: return "I";
    case sw::LogLevel::Warn: return "W";
    case sw::LogLevel::Error: return "E";
    case sw::LogLevel::Fatal: return "F";
    default: return "?";
    }
}

void installLogCapture() {
    sw::setLogCallback([](sw::LogLevel level, const char* tag, const char* msg) {
        std::lock_guard<std::mutex> lock(g_log_mutex);
        std::string line = std::string(levelName(level)) + " [" + (tag ? tag : "") + "] " + (msg ? msg : "");
        while (!line.empty() && line.back() == '\n') line.pop_back();
        g_log += line + "\n";
        if (g_echo) std::cerr << line << "\n";
    });
}

std::string takeLog() {
    std::lock_guard<std::mutex> lock(g_log_mutex);
    std::string s;
    s.swap(g_log);
    return s;
}

// --- case model ----------------------------------------------------------------

struct Tolerance {
    double max_abs = 0;
    double mean_abs = 0;
    double diff_fraction = 0;
};

struct Case {
    fs::path dir;
    std::string id, engine, kind = "image", title, description, source;
    std::vector<std::string> stages_on;
    int width = 0, height = 0, bits = 10;
    sw::BayerPattern pattern = sw::BayerPattern::Rggb;
    std::string pattern_name;
    sw::Eyes eyes = sw::Eyes::Mono;
    sw::PixelFormat output = sw::PixelFormat::Bgr8;
    int sensor_mode = -1;
    float shading_corner_field = 0.0f;
    std::vector<std::string> inputs;
    bool input_lsb = false;
    size_t input_pitch = 0;   // Bytes per input row; 0: width * 2.
    std::array<sw::SensorState, 2> sensor{};
    sw::ProfileParams profile;
    std::string isp_config;   // Relative to dir; empty: none.
    int frames = 2;
    std::map<std::string, std::vector<std::string>> golden;
    Tolerance tol;

    int eyeCount() const { return eyes == sw::Eyes::Stereo ? 2 : 1; }
    int channels() const { return output == sw::PixelFormat::Gray8 ? 1 : 3; }
    size_t outBytes() const { return static_cast<size_t>(width) * height * channels(); }
};

struct EyeResult {
    std::string out_sha256, golden_sha256, golden_file;
};

struct Result {
    std::string id, engine, kind, title, dir;
    std::string verdict = "ERROR";
    std::string reason;
    std::string golden_key;
    bool compared = false;
    bool bit_exact = false;
    int max_abs = 0;
    double mean_abs = 0.0;
    uint64_t diff_bytes = 0;
    uint64_t total_bytes = 0;
    double diff_fraction = 0.0;
    int frames = 0;
    bool frames_consistent = true;
    double process_ms = 0.0;      // Mean over the frames.
    std::vector<EyeResult> eye;
    std::vector<std::string> adjusted;
    std::vector<std::string> stages_on;
    std::string out_dir;
};

bool parsePattern(const std::string& s, sw::BayerPattern& p) {
    std::string u = s;
    for (char& c : u) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    if (u == "RGGB") p = sw::BayerPattern::Rggb;
    else if (u == "GRBG") p = sw::BayerPattern::Grbg;
    else if (u == "GBRG") p = sw::BayerPattern::Gbrg;
    else if (u == "BGGR") p = sw::BayerPattern::Bggr;
    else return false;
    return true;
}

bool validName(const std::string& s) {
    if (s.empty()) return false;
    for (char c : s)
        if (!((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9') || c == '_')) return false;
    return true;
}

int intOf(const Json& j, const char* key, int def, std::string& err) {
    const Json& v = j[key];
    if (v.isNull()) return def;
    if (!v.isNumber() || v.num != std::floor(v.num)) { err = std::string(key) + ": not an integer"; return def; }
    return static_cast<int>(v.num);
}

double numOf(const Json& j, const char* key, double def, std::string& err) {
    const Json& v = j[key];
    if (v.isNull()) return def;
    if (!v.isNumber()) { err = std::string(key) + ": not a number"; return def; }
    return v.num;
}

std::string strOf(const Json& j, const char* key, const std::string& def, std::string& err) {
    const Json& v = j[key];
    if (v.isNull()) return def;
    if (!v.isString()) { err = std::string(key) + ": not a string"; return def; }
    return v.str;
}

std::string resolvePath(const fs::path& dir, const std::string& p) {
    if (p.empty()) return p;
    fs::path q(p);
    return (q.is_absolute() ? q : dir / q).lexically_normal().string();
}

bool loadCase(const fs::path& dir, Case& c, std::string& err) {
    std::string text;
    if (!readText(dir / "case.json", text)) { err = "cannot read case.json"; return false; }
    Json j;
    try {
        j = conform::JsonParser(text).parse();
    } catch (const std::exception& e) {
        err = std::string("case.json: ") + e.what();
        return false;
    }
    if (!j.isObject()) { err = "case.json: not an object"; return false; }
    c.dir = dir;
    std::string e;
    const std::string format = strOf(j, "format", "", e);
    if (format != kCaseFormat) { err = "format is \"" + format + "\", expected \"" + kCaseFormat + "\""; return false; }
    c.id = strOf(j, "id", "", e);
    c.engine = strOf(j, "engine", "", e);
    c.kind = strOf(j, "kind", "image", e);
    c.title = strOf(j, "title", "", e);
    c.description = strOf(j, "description", "", e);
    c.source = strOf(j, "source", "", e);
    if (!e.empty()) { err = e; return false; }
    if (!validName(c.id) || !validName(c.engine)) { err = "id and engine must be [a-z0-9_]+"; return false; }
    if (c.id != dir.filename().string()) { err = "id \"" + c.id + "\" is not the directory name"; return false; }
    if (c.engine != dir.parent_path().filename().string()) {
        err = "engine \"" + c.engine + "\" is not the parent directory name";
        return false;
    }
    for (const Json& s : j["stages_on"].arr) c.stages_on.push_back(s.str);
    if (c.kind != "image") return true;   // Other kinds are not ours to read; the caller skips them.

    c.width = intOf(j, "width", 0, e);
    c.height = intOf(j, "height", 0, e);
    c.bits = intOf(j, "bits", 10, e);
    c.pattern_name = strOf(j, "pattern", "", e);
    const std::string eyes = strOf(j, "eyes", "mono", e);
    const std::string output = strOf(j, "output", "BGR8", e);
    c.sensor_mode = intOf(j, "sensor_mode", -1, e);
    c.shading_corner_field = static_cast<float>(numOf(j, "shading_corner_field", 0.0, e));
    const std::string layout = strOf(j, "input_layout", "raw16_msb", e);
    c.isp_config = strOf(j, "isp_config", "", e);
    c.frames = intOf(j, "frames", 2, e);
    if (!e.empty()) { err = e; return false; }
    if (c.width <= 0 || c.height <= 0) { err = "width/height missing"; return false; }
    if (c.bits < 8 || c.bits > 16) { err = "bits must be 8..16"; return false; }
    if (!parsePattern(c.pattern_name, c.pattern)) { err = "pattern must be RGGB, GRBG, GBRG or BGGR"; return false; }
    if (eyes == "mono") c.eyes = sw::Eyes::Mono;
    else if (eyes == "stereo") c.eyes = sw::Eyes::Stereo;
    else { err = "eyes must be mono or stereo"; return false; }
    if (output == "BGR8") c.output = sw::PixelFormat::Bgr8;
    else if (output == "GRAY8") c.output = sw::PixelFormat::Gray8;
    else { err = "output must be BGR8 or GRAY8"; return false; }
    {
        const int pitch = intOf(j, "input_pitch_bytes", 0, e);
        if (!e.empty()) { err = e; return false; }
        if (pitch != 0 && (pitch < c.width * 2 || pitch % 2)) {
            err = "input_pitch_bytes must be even and at least width * 2";
            return false;
        }
        c.input_pitch = pitch ? static_cast<size_t>(pitch) : static_cast<size_t>(c.width) * 2;
    }
    if (layout == "raw16_msb") c.input_lsb = false;
    else if (layout == "raw16_lsb") c.input_lsb = true;
    else { err = "input_layout must be raw16_msb or raw16_lsb"; return false; }
    if (c.frames < 1 || c.frames > 100) { err = "frames must be 1..100"; return false; }

    for (const Json& s : j["inputs"].arr) c.inputs.push_back(s.str);
    if (static_cast<int>(c.inputs.size()) != c.eyeCount()) {
        err = "inputs: need " + std::to_string(c.eyeCount()) + " file(s), one per eye";
        return false;
    }
    const Json& sensor = j["sensor"];
    if (!sensor.isNull()) {
        if (!sensor.isArray() || sensor.arr.empty() || sensor.arr.size() > 2) {
            err = "sensor: an array of 1 or 2 entries";
            return false;
        }
        for (int k = 0; k < 2; ++k) {
            const Json& s = sensor.arr[std::min<size_t>(k, sensor.arr.size() - 1)];
            c.sensor[k].exposure_us = intOf(s, "exposure_us", 0, e);
            c.sensor[k].gain = intOf(s, "gain", -1, e);
            c.sensor[k].red_balance = intOf(s, "red_balance", 256, e);
            c.sensor[k].blue_balance = intOf(s, "blue_balance", 256, e);
        }
        if (!e.empty()) { err = "sensor: " + e; return false; }
    }
    // The kit's default: no machine overrides, so a board's own tuning does
    // not change the result.
    c.profile.overrides = "";
    const Json& prof = j["profile"];
    if (!prof.isNull()) {
        c.profile.module_profile = resolvePath(dir, strOf(prof, "module_profile", "", e));
        c.profile.usage_profile = resolvePath(dir, strOf(prof, "usage_profile", "", e));
        c.profile.awb_calibration = resolvePath(dir, strOf(prof, "awb_calibration", "", e));
        c.profile.overrides = resolvePath(dir, strOf(prof, "overrides", "", e));
        if (!e.empty()) { err = "profile: " + e; return false; }
    }
    const Json& golden = j["golden"];
    if (!golden.isObject() || golden.obj.empty()) { err = "golden: an object of key -> [files]"; return false; }
    for (const auto& [key, files] : golden.obj) {
        if (!files.isArray() || static_cast<int>(files.arr.size()) != c.eyeCount()) {
            err = "golden." + key + ": need " + std::to_string(c.eyeCount()) + " file(s)";
            return false;
        }
        for (const Json& f : files.arr) c.golden[key].push_back(f.str);
    }
    const Json& tol = j["tolerance"];
    if (!tol.isNull()) {
        c.tol.max_abs = numOf(tol, "max_abs", 0, e);
        c.tol.mean_abs = numOf(tol, "mean_abs", 0, e);
        c.tol.diff_fraction = numOf(tol, "diff_fraction", 0, e);
        if (!e.empty()) { err = "tolerance: " + e; return false; }
    }
    return true;
}

// --- pictures for people (PNG) ------------------------------------------------------
//
// <name>.png for the left (or only) eye, <name>_r.png for the right eye.

std::string pngName(const std::string& base, int eye) { return base + (eye ? "_r" : "") + ".png"; }

// The mosaic as it is, 8-bit grey: the top 8 bits of the MSB-aligned samples.
bool pngMosaic(const fs::path& p, const std::vector<uint16_t>& raw, int w, int h, size_t pitch_bytes) {
    std::vector<uint8_t> g(static_cast<size_t>(w) * h);
    const size_t stride = pitch_bytes / 2;
    for (int y = 0; y < h; ++y)
        for (int x = 0; x < w; ++x) g[static_cast<size_t>(y) * w + x] = static_cast<uint8_t>(raw[y * stride + x] >> 8);
    return conform::png::write(p.string(), g.data(), w, h, 1);
}

// A colour look at the raw: each 2x2 Bayer cell as one RGB pixel (the two
// greens averaged), half size, no white balance or colour matrix. Levels are
// stretched from the 0.1 to the 99.5 percentile of the samples, then a 1/2.2
// gamma, so a dark or pedestal-lifted raw is still visible.
bool pngPreview(const fs::path& p, const std::vector<uint16_t>& raw, int w, int h, size_t pitch_bytes,
                sw::BayerPattern pattern) {
    const int pw = w / 2, ph = h / 2;
    if (pw <= 0 || ph <= 0) return false;
    // Offsets (row, col) of R and B in the 2x2 cell.
    int ry = 0, rx = 0, by = 1, bx = 1;
    switch (pattern) {
    case sw::BayerPattern::Rggb: ry = 0; rx = 0; by = 1; bx = 1; break;
    case sw::BayerPattern::Grbg: ry = 0; rx = 1; by = 1; bx = 0; break;
    case sw::BayerPattern::Gbrg: ry = 1; rx = 0; by = 0; bx = 1; break;
    case sw::BayerPattern::Bggr: ry = 1; rx = 1; by = 0; bx = 0; break;
    }
    const size_t stride = pitch_bytes / 2;
    std::vector<uint16_t> rgb(static_cast<size_t>(pw) * ph * 3);
    std::vector<uint32_t> hist(65536, 0);
    for (int y = 0; y < ph; ++y) {
        for (int x = 0; x < pw; ++x) {
            const uint16_t* c0 = &raw[(2 * y) * stride + 2 * x];
            const uint16_t* c1 = &raw[(2 * y + 1) * stride + 2 * x];
            const uint16_t* row[2] = {c0, c1};
            const uint32_t r = row[ry][rx], b = row[by][bx];
            // The greens are the other two sites.
            const uint32_t g = (static_cast<uint32_t>(row[ry][1 - rx]) + row[by][1 - bx]) / 2;
            uint16_t* o = &rgb[(static_cast<size_t>(y) * pw + x) * 3];
            o[0] = static_cast<uint16_t>(r);
            o[1] = static_cast<uint16_t>(g);
            o[2] = static_cast<uint16_t>(b);
            ++hist[r];
            ++hist[g];
            ++hist[b];
        }
    }
    const uint64_t total = static_cast<uint64_t>(pw) * ph * 3;
    auto percentile = [&](double q) {
        const uint64_t want = static_cast<uint64_t>(q * static_cast<double>(total));
        uint64_t acc = 0;
        for (int v = 0; v < 65536; ++v) {
            acc += hist[v];
            if (acc > want) return v;
        }
        return 65535;
    };
    const int lo = percentile(0.001);
    const int hi = std::max(lo + 1, percentile(0.995));
    std::vector<uint8_t> lut(65536);
    for (int v = 0; v < 65536; ++v) {
        const double t = std::clamp((v - lo) / double(hi - lo), 0.0, 1.0);
        lut[v] = static_cast<uint8_t>(std::lround(255.0 * std::pow(t, 1.0 / 2.2)));
    }
    std::vector<uint8_t> out(rgb.size());
    for (size_t i = 0; i < rgb.size(); ++i) out[i] = lut[rgb[i]];
    return conform::png::write(p.string(), out.data(), pw, ph, 3);
}

// An ISP picture (BGR8 or GRAY8 bytes) as PNG (RGB or grey).
bool pngPicture(const fs::path& p, const std::vector<uint8_t>& data, int w, int h, int ch) {
    if (ch == 1) return conform::png::write(p.string(), data.data(), w, h, 1);
    std::vector<uint8_t> rgb(data.size());
    for (size_t i = 0; i + 2 < data.size(); i += 3) {
        rgb[i] = data[i + 2];
        rgb[i + 1] = data[i + 1];
        rgb[i + 2] = data[i];
    }
    return conform::png::write(p.string(), rgb.data(), w, h, 3);
}

// |output - golden|, the largest channel per pixel, x16 (1 LSB shows as 16,
// 16 LSB and more as white). Black where they are the same.
bool pngDiff(const fs::path& p, const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, int w, int h, int ch) {
    std::vector<uint8_t> d(static_cast<size_t>(w) * h);
    for (size_t i = 0; i < d.size(); ++i) {
        int m = 0;
        for (int k = 0; k < ch; ++k) m = std::max(m, std::abs(int(a[i * ch + k]) - int(b[i * ch + k])));
        d[i] = static_cast<uint8_t>(std::min(255, m * 16));
    }
    return conform::png::write(p.string(), d.data(), w, h, 1);
}

// --- running a case ----------------------------------------------------------------

struct Options {
    fs::path cases_dir;
    fs::path out_dir = "results";
    std::vector<std::string> only_ids;
    std::vector<std::string> only_engines;
    bool make_golden = false;
    std::string golden_key;    // Empty: the board's own, else "default".
    int frames_override = 0;
    bool list = false;
    bool verbose = false;
    bool png = true;           // input/golden/output/diff PNGs and report.html.
    bool render_only = false;  // Only the input and golden PNGs; no ISP run.
};

void runImageCase(const Case& c, const Options& opt, const std::string& board_key, Result& r) {
    r.eye.resize(c.eyeCount());
    const fs::path out_dir = opt.out_dir / c.engine / c.id;
    std::error_code ec;
    fs::create_directories(out_dir, ec);
    r.out_dir = out_dir.string();

    // Which golden.
    std::string key;
    if (opt.make_golden) {
        key = !opt.golden_key.empty() ? opt.golden_key : "default";
        if (!c.golden.count(key)) {
            r.verdict = "ERROR";
            r.reason = "case.json has no golden." + key + " to write";
            return;
        }
    } else if (!opt.golden_key.empty()) {
        key = opt.golden_key;
    } else {
        key = c.golden.count(board_key) ? board_key : "default";
    }
    // Inputs.
    const size_t in_bytes = c.input_pitch * c.height;
    std::vector<std::vector<uint16_t>> raw(c.eyeCount());
    for (int e = 0; e < c.eyeCount(); ++e) {
        std::vector<uint8_t> bytes;
        std::string err;
        if (!readFile(c.dir / c.inputs[e], bytes, err)) { r.reason = err; return; }
        if (bytes.size() != in_bytes) {
            r.reason = c.inputs[e] + " is " + std::to_string(bytes.size()) + " bytes, expected " +
                       std::to_string(in_bytes) + " (" + std::to_string(c.height) + " rows of " +
                       std::to_string(c.input_pitch) + " bytes, " + std::to_string(c.width) + " x 16 bit used)";
            return;
        }
        // Kept with the file's own row pitch, so a padded input reaches process() padded.
        raw[e].resize(in_bytes / 2);
        std::memcpy(raw[e].data(), bytes.data(), in_bytes);   // Little-endian host (aarch64, x86).
        if (c.input_lsb) {
            const int shift = 16 - c.bits;
            for (uint16_t& v : raw[e]) v = static_cast<uint16_t>(v << shift);
        }
    }

    if (opt.png) {
        for (int e = 0; e < c.eyeCount(); ++e) {
            pngMosaic(out_dir / pngName("input", e), raw[e], c.width, c.height, c.input_pitch);
            pngPreview(out_dir / pngName("input_preview", e), raw[e], c.width, c.height, c.input_pitch, c.pattern);
        }
    }
    r.golden_key = key;
    if (opt.render_only) {
        // The pictures the kit ships, without running the ISP (any machine, no GPU needed).
        r.verdict = "RENDER";
        r.reason = "render only: input";
        if (c.golden.count(key)) {
            bool all = true;
            for (int e = 0; e < c.eyeCount(); ++e) {
                std::vector<uint8_t> g;
                std::string err;
                if (!readFile(c.dir / c.golden.at(key)[e], g, err) || g.size() != c.outBytes()) { all = false; continue; }
                r.eye[e].golden_file = c.golden.at(key)[e];
                r.eye[e].golden_sha256 = conform::Sha256::of(g.data(), g.size());
                if (opt.png) pngPicture(out_dir / pngName("golden", e), g, c.width, c.height, c.channels());
            }
            r.reason += all ? ", golden" : ", golden missing or wrong size";
        } else {
            r.reason += ", no golden." + key;
        }
        return;
    }

    // A case without its golden here is skipped, after its inputs checked out.
    if (!opt.make_golden) {
        if (!c.golden.count(key)) {
            r.verdict = "SKIP";
            r.reason = "no golden for " + (board_key.empty() ? std::string("this platform") : board_key);
            return;
        }
        for (int e = 0; e < c.eyeCount(); ++e) {
            if (!fs::exists(c.dir / c.golden.at(key)[e])) {
                r.verdict = "SKIP";
                r.reason = "golden file missing: " + c.golden.at(key)[e];
                return;
            }
        }
    }


    // The config: the profile's defaults, the case's file over them.
    sw::Status st;
    sw::IspConfig cfg = sw::IspSession::defaultConfig(c.profile, &st);
    if (!st.ok()) { r.reason = "defaultConfig: " + st.toString(); return; }
    if (!c.isp_config.empty()) {
        std::string err;
        if (!sw::readIspConfig(resolvePath(c.dir, c.isp_config), cfg, err)) {
            r.reason = "isp_config: " + err;
            return;
        }
    }

    sw::RawParams p;
    p.eyes = c.eyes;
    p.width = c.width;
    p.height = c.height;
    p.pattern = c.pattern;
    p.bits = c.bits;
    p.output = c.output;
    p.sensor_mode = c.sensor_mode;
    p.shading_corner_field = c.shading_corner_field;
    p.sensors = nullptr;          // No live sensors: no 3A loop, the output is a function of the input.
    p.profile = c.profile;
    p.isp = cfg;
    std::unique_ptr<sw::IspSession> isp = sw::IspSession::openRaw(p, st);
    if (!isp) { r.reason = "openRaw: " + st.toString(); return; }
    // The same config again, for what the session changed in it.
    const sw::IspApplyResult applied = isp->setConfig(cfg);
    if (!applied.accepted) {
        r.reason = "setConfig not accepted";
        for (const auto& a : applied.adjusted) r.reason += "; " + a.field + ": " + a.reason;
        return;
    }
    for (const auto& a : applied.adjusted) r.adjusted.push_back(a.field + ": " + a.reason);
    {
        std::string err;
        sw::writeIspConfig((out_dir / "isp_config_effective.yaml").string(), isp->config(), err);
    }
    isp->setHostOutput(true);

    const int frames = opt.frames_override > 0 ? opt.frames_override : c.frames;
    std::vector<std::vector<uint8_t>> first(c.eyeCount()), last(c.eyeCount());
    double total_ms = 0.0;
    for (int f = 0; f < frames; ++f) {
        sw::RawFrame in;
        for (int e = 0; e < c.eyeCount(); ++e) {
            in.raw[e] = sw::Buffer::fromHost(raw[e].data(), c.width, c.height, c.input_pitch);
            in.sensor[e] = c.sensor[e];
        }
        in.frames_elapsed = 1;
        in.timestamp_ns = static_cast<uint64_t>(f + 1) * 33333333u;
        sw::Frame out;
        const auto t0 = std::chrono::steady_clock::now();
        st = isp->process(in, out);
        const auto t1 = std::chrono::steady_clock::now();
        if (!st.ok()) { r.reason = "process (frame " + std::to_string(f) + "): " + st.toString(); return; }
        if (!isp->wait(out)) { r.reason = "wait (frame " + std::to_string(f) + ") failed"; return; }
        total_ms += std::chrono::duration<double, std::milli>(t1 - t0).count();
        for (int e = 0; e < c.eyeCount(); ++e) {
            const sw::Buffer& h = out.host_image[e];
            if (h.kind != sw::Buffer::Kind::Host || !h.host || h.width != c.width || h.height != c.height) {
                r.reason = "frame " + std::to_string(f) + ": no host image for eye " + kEyeSuffix[e];
                return;
            }
            const size_t row = static_cast<size_t>(c.width) * c.channels();
            if (h.pitch < row) { r.reason = "host image pitch smaller than a row"; return; }
            std::vector<uint8_t>& dst = last[e];
            dst.resize(c.outBytes());
            for (int y = 0; y < c.height; ++y)
                std::memcpy(dst.data() + y * row, static_cast<const uint8_t*>(h.host) + y * h.pitch, row);
            if (f == 0) first[e] = dst;
            else if (dst != first[e]) r.frames_consistent = false;
        }
    }
    r.frames = frames;
    r.process_ms = total_ms / frames;
    isp->close();

    for (int e = 0; e < c.eyeCount(); ++e) {
        r.eye[e].out_sha256 = conform::Sha256::of(last[e].data(), last[e].size());
        const std::string sfx = kEyeSuffix[e];
        writeFile(out_dir / ("out_" + sfx + ".bin"), last[e].data(), last[e].size());
        if (opt.png) pngPicture(out_dir / pngName("output", e), last[e], c.width, c.height, c.channels());
    }

    if (opt.make_golden) {
        if (!r.frames_consistent) {
            r.verdict = "ERROR";
            r.reason = "frames differ within the run; golden not written";
            return;
        }
        std::string sums;
        for (int e = 0; e < c.eyeCount(); ++e) {
            const std::string& name = c.golden.at(key)[e];
            if (!writeFile(c.dir / name, last[e].data(), last[e].size())) {
                r.verdict = "ERROR";
                r.reason = "cannot write " + (c.dir / name).string();
                return;
            }
            r.eye[e].golden_file = name;
            r.eye[e].golden_sha256 = r.eye[e].out_sha256;
            if (opt.png) pngPicture(out_dir / pngName("golden", e), last[e], c.width, c.height, c.channels());
        }
        // golden.sha256 covers every golden file the case names that exists.
        std::vector<std::string> names;
        for (const auto& [k, files] : c.golden)
            for (const std::string& n : files)
                if (fs::exists(c.dir / n) && std::find(names.begin(), names.end(), n) == names.end()) names.push_back(n);
        std::sort(names.begin(), names.end());
        for (const std::string& n : names) sums += fileSha256(c.dir / n) + "  " + n + "\n";
        writeText(c.dir / "golden.sha256", sums);
        r.verdict = "GOLDEN";
        r.reason = "golden." + key + " written";
        return;
    }

    // Compare.
    uint64_t sum = 0;
    for (int e = 0; e < c.eyeCount(); ++e) {
        std::vector<uint8_t> g;
        std::string err;
        const std::string& name = c.golden.at(key)[e];
        r.eye[e].golden_file = name;
        if (!readFile(c.dir / name, g, err)) { r.verdict = "ERROR"; r.reason = err; return; }
        r.eye[e].golden_sha256 = conform::Sha256::of(g.data(), g.size());
        if (g.size() != last[e].size()) {
            r.verdict = "ERROR";
            r.reason = name + " is " + std::to_string(g.size()) + " bytes, the output " +
                       std::to_string(last[e].size());
            return;
        }
        uint64_t eye_diff = 0;
        for (size_t i = 0; i < g.size(); ++i) {
            const int d = std::abs(int(last[e][i]) - int(g[i]));
            if (d) {
                ++eye_diff;
                sum += static_cast<uint64_t>(d);
                r.max_abs = std::max(r.max_abs, d);
            }
        }
        r.diff_bytes += eye_diff;
        r.total_bytes += g.size();
        if (opt.png) {
            pngPicture(out_dir / pngName("golden", e), g, c.width, c.height, c.channels());
            pngDiff(out_dir / pngName("diff", e), last[e], g, c.width, c.height, c.channels());
        }
    }
    r.compared = true;
    r.bit_exact = r.diff_bytes == 0;
    r.mean_abs = r.total_bytes ? double(sum) / double(r.total_bytes) : 0.0;
    r.diff_fraction = r.total_bytes ? double(r.diff_bytes) / double(r.total_bytes) : 0.0;
    if (!r.frames_consistent) {
        r.verdict = "FAIL";
        r.reason = "the " + std::to_string(frames) + " frames of one run differ (not deterministic)";
    } else if (r.bit_exact) {
        r.verdict = "PASS";
    } else if (r.max_abs <= c.tol.max_abs && r.mean_abs <= c.tol.mean_abs && r.diff_fraction <= c.tol.diff_fraction) {
        r.verdict = "PASS_TOL";
        r.reason = "within tolerance";
    } else {
        r.verdict = "FAIL";
        r.reason = "max_abs " + std::to_string(r.max_abs) + " (tol " + fmt("%g", c.tol.max_abs) + "), mean_abs " +
                   fmt("%.6f", r.mean_abs) + " (tol " + fmt("%g", c.tol.mean_abs) + "), diff_fraction " +
                   fmt("%.6f", r.diff_fraction) + " (tol " + fmt("%g", c.tol.diff_fraction) + ")";
    }
}

// --- report --------------------------------------------------------------------

std::string resultJson(const Result& r, const std::string& indent) {
    std::ostringstream o;
    const std::string i2 = indent + "  ";
    o << indent << "{\n";
    o << i2 << "\"id\": \"" << jsonEscape(r.id) << "\",\n";
    o << i2 << "\"engine\": \"" << jsonEscape(r.engine) << "\",\n";
    o << i2 << "\"kind\": \"" << jsonEscape(r.kind) << "\",\n";
    o << i2 << "\"title\": \"" << jsonEscape(r.title) << "\",\n";
    o << i2 << "\"case_dir\": \"" << jsonEscape(r.dir) << "\",\n";
    o << i2 << "\"verdict\": \"" << r.verdict << "\",\n";
    o << i2 << "\"reason\": \"" << jsonEscape(r.reason) << "\",\n";
    o << i2 << "\"stages_on\": [";
    for (size_t k = 0; k < r.stages_on.size(); ++k) o << (k ? ", " : "") << "\"" << jsonEscape(r.stages_on[k]) << "\"";
    o << "],\n";
    o << i2 << "\"golden_key\": \"" << jsonEscape(r.golden_key) << "\",\n";
    o << i2 << "\"compared\": " << (r.compared ? "true" : "false") << ",\n";
    o << i2 << "\"bit_exact\": " << (r.bit_exact ? "true" : "false") << ",\n";
    o << i2 << "\"max_abs\": " << r.max_abs << ",\n";
    o << i2 << "\"mean_abs\": " << fmt("%.6f", r.mean_abs) << ",\n";
    o << i2 << "\"diff_bytes\": " << r.diff_bytes << ",\n";
    o << i2 << "\"total_bytes\": " << r.total_bytes << ",\n";
    o << i2 << "\"diff_fraction\": " << fmt("%.8f", r.diff_fraction) << ",\n";
    o << i2 << "\"frames\": " << r.frames << ",\n";
    o << i2 << "\"frames_consistent\": " << (r.frames_consistent ? "true" : "false") << ",\n";
    o << i2 << "\"process_ms\": " << fmt("%.3f", r.process_ms) << ",\n";
    o << i2 << "\"adjusted\": [";
    for (size_t k = 0; k < r.adjusted.size(); ++k) o << (k ? ", " : "") << "\"" << jsonEscape(r.adjusted[k]) << "\"";
    o << "],\n";
    o << i2 << "\"eyes\": [";
    for (size_t e = 0; e < r.eye.size(); ++e) {
        o << (e ? ", " : "") << "{\"eye\": \"" << kEyeSuffix[e] << "\", \"out_sha256\": \"" << r.eye[e].out_sha256
          << "\", \"golden_file\": \"" << jsonEscape(r.eye[e].golden_file) << "\", \"golden_sha256\": \""
          << r.eye[e].golden_sha256 << "\"}";
    }
    o << "],\n";
    o << i2 << "\"out_dir\": \"" << jsonEscape(r.out_dir) << "\"\n";
    o << indent << "}";
    return o.str();
}

struct Env {
    std::string version, commit, commit_date, build_type, header_version;
    std::string l4t, l4t_key, host, started, module_profile;
    std::vector<std::pair<std::string, std::string>> profiles;   // path, sha256
};

Env collectEnv() {
    Env env;
    env.version = sw::libraryVersion();
    env.commit = sw::libraryCommit();
    env.commit_date = sw::libraryCommitDate();
    env.build_type = sw::libraryBuildType();
    env.header_version = NEXELL_SWISP_VERSION_STRING;
    l4tInfo(env.l4t, env.l4t_key);
    env.host = hostName();
    env.started = nowIso();
    env.module_profile = sw::IspSession::installedModuleProfile();
    if (!env.module_profile.empty()) {
        // <prefix>/share/nexell_swisp/profiles/cns/module.yaml -> profiles/
        const fs::path root = fs::path(env.module_profile).parent_path().parent_path();
        std::error_code ec;
        std::vector<fs::path> files;
        for (auto it = fs::recursive_directory_iterator(root, ec); !ec && it != fs::recursive_directory_iterator();
             it.increment(ec))
            if (it->is_regular_file()) files.push_back(it->path());
        std::sort(files.begin(), files.end());
        for (const fs::path& f : files) env.profiles.emplace_back(f.string(), fileSha256(f));
    }
    return env;
}

void writeReports(const fs::path& out, const Env& env, const std::vector<Result>& results, const Options& opt) {
    std::map<std::string, int> count;
    for (const Result& r : results) ++count[r.verdict];

    std::ostringstream j;
    j << "{\n";
    j << "  \"kit\": {\"app_version\": \"" << kAppVersion << "\", \"case_format\": \"" << kCaseFormat
      << "\", \"cases_dir\": \"" << jsonEscape(fs::absolute(opt.cases_dir).string()) << "\", \"mode\": \""
      << (opt.make_golden ? "make-golden" : "check") << "\"},\n";
    j << "  \"env\": {\n";
    j << "    \"library_version\": \"" << jsonEscape(env.version) << "\",\n";
    j << "    \"library_commit\": \"" << jsonEscape(env.commit) << "\",\n";
    j << "    \"library_commit_date\": \"" << jsonEscape(env.commit_date) << "\",\n";
    j << "    \"library_build_type\": \"" << jsonEscape(env.build_type) << "\",\n";
    j << "    \"header_version\": \"" << jsonEscape(env.header_version) << "\",\n";
    j << "    \"l4t\": \"" << jsonEscape(env.l4t) << "\",\n";
    j << "    \"golden_platform_key\": \"" << jsonEscape(env.l4t_key) << "\",\n";
    j << "    \"host\": \"" << jsonEscape(env.host) << "\",\n";
    j << "    \"started\": \"" << jsonEscape(env.started) << "\",\n";
    j << "    \"installed_module_profile\": \"" << jsonEscape(env.module_profile) << "\",\n";
    j << "    \"profiles\": [";
    for (size_t k = 0; k < env.profiles.size(); ++k)
        j << (k ? ",\n      " : "\n      ") << "{\"path\": \"" << jsonEscape(env.profiles[k].first)
          << "\", \"sha256\": \"" << env.profiles[k].second << "\"}";
    j << (env.profiles.empty() ? "]\n" : "\n    ]\n");
    j << "  },\n";
    j << "  \"summary\": {\"total\": " << results.size();
    for (const auto& [v, n] : count) j << ", \"" << v << "\": " << n;
    j << "},\n";
    j << "  \"cases\": [\n";
    for (size_t k = 0; k < results.size(); ++k) j << resultJson(results[k], "    ") << (k + 1 < results.size() ? ",\n" : "\n");
    j << "  ]\n}\n";
    writeText(out / "report.json", j.str());

    std::ostringstream t;
    t << "swisp_conform " << kAppVersion << " (" << (opt.make_golden ? "make-golden" : "check") << ")  " << env.started
      << "\n";
    t << "library  " << env.version << " (" << env.commit << ", " << env.commit_date << ", " << env.build_type
      << "), headers " << env.header_version << "\n";
    t << "board    " << env.host << "  L4T " << env.l4t << "\n";
    t << "cases    " << fs::absolute(opt.cases_dir).string() << "\n\n";
    char line[512];
    std::snprintf(line, sizeof line, "%-10s %-12s %-28s %-4s %7s %10s %10s %6s  %s\n", "VERDICT", "ENGINE", "CASE",
                  "GKEY", "MAXABS", "MEANABS", "DIFF%", "FRAMES", "NOTE");
    t << line;
    for (const Result& r : results) {
        std::snprintf(line, sizeof line, "%-10s %-12s %-28s %-4s %7d %10.6f %10.6f %3d%s  %s\n", r.verdict.c_str(),
                      r.engine.c_str(), r.id.c_str(), r.golden_key == "default" ? "def" : r.golden_key.c_str(),
                      r.max_abs, r.mean_abs, r.diff_fraction * 100.0, r.frames, r.frames_consistent ? "   " : " !=",
                      r.reason.c_str());
        t << line;
    }
    t << "\nsummary: " << results.size() << " case(s)";
    for (const auto& [v, n] : count) t << ", " << v << " " << n;
    t << "\n";
    const bool bad = count.count("FAIL") || count.count("ERROR");
    t << (opt.render_only ? "RESULT: pictures only (no ISP run)\n"
          : opt.make_golden ? (bad ? "RESULT: golden generation had errors\n" : "RESULT: goldens written\n")
                          : (bad ? "RESULT: FAIL\n" : "RESULT: PASS\n"));
    writeText(out / "report.txt", t.str());
    std::cout << t.str();
}

// --- report.html: one row per case, the four pictures side by side --------------------
// Self-contained: inline CSS and a few lines of script, pictures by relative path.

std::string htmlEscape(const std::string& in) {
    std::string o;
    for (char c : in) {
        switch (c) {
        case '&': o += "&amp;"; break;
        case '<': o += "&lt;"; break;
        case '>': o += "&gt;"; break;
        case '"': o += "&quot;"; break;
        default: o += c;
        }
    }
    return o;
}

void writeHtml(const fs::path& out, const Env& env, const std::vector<Result>& results, const Options& opt) {
    std::map<std::string, int> count;
    for (const Result& r : results) ++count[r.verdict];
    const bool bad = count.count("FAIL") || count.count("ERROR");
    std::ostringstream h;
    h << R"(<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>SW ISP conformance report</title>
<style>
:root{--bg:#fff;--fg:#1d1d1f;--muted:#6b6b70;--line:#e3e3e6;--card:#f6f6f8;--pass:#1a7f37;--tol:#7a6a00;--fail:#c62828;--err:#8e24aa;--skip:#6b6b70}
@media (prefers-color-scheme: dark){:root{--bg:#141416;--fg:#ececef;--muted:#9a9aa1;--line:#2c2c31;--card:#1d1d21;--pass:#4cc26a;--tol:#d8c23a;--fail:#ff6b6b;--err:#d48df0;--skip:#9a9aa1}}
*{box-sizing:border-box}body{margin:0;padding:16px;background:var(--bg);color:var(--fg);font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif}
h1{font-size:20px;margin:0 0 4px}.env{color:var(--muted);font-size:12px;margin-bottom:12px}
.sum{display:flex;flex-wrap:wrap;gap:8px;align-items:center;margin:8px 0 16px}
.chip{padding:2px 10px;border-radius:12px;border:1px solid var(--line);background:var(--card)}
.result{font-weight:700;font-size:16px}
.case{border-top:1px solid var(--line);padding:12px 0;display:grid;grid-template-columns:minmax(200px,280px) 1fr;gap:12px}
.v{display:inline-block;font-weight:700;padding:1px 8px;border-radius:4px;color:#fff;font-size:12px}
.PASS{background:var(--pass)}.PASS_TOL{background:var(--tol)}.FAIL{background:var(--fail)}.ERROR{background:var(--err)}
.SKIP,.RENDER,.GOLDEN{background:var(--skip)}
.id{font-weight:600;word-break:break-all}.title{color:var(--muted)}.meta{font-size:12px;color:var(--muted);margin-top:4px}
.reason{font-size:12px;margin-top:4px;word-break:break-word}
.pics{display:flex;flex-wrap:wrap;gap:8px}
figure{margin:0;width:180px}figure img{width:180px;height:135px;object-fit:contain;background:var(--card);border:1px solid var(--line);border-radius:4px;display:block}
figcaption{font-size:11px;color:var(--muted);text-align:center}.none{width:180px;height:135px;display:flex;align-items:center;justify-content:center;border:1px dashed var(--line);border-radius:4px;color:var(--muted);font-size:12px}
label{cursor:pointer;user-select:none}
@media (max-width:640px){.case{grid-template-columns:1fr}figure,figure img,.none{width:calc(50vw - 24px)}figure img,.none{height:calc((50vw - 24px)*0.75)}}
</style></head><body>
)";
    h << "<h1>SW ISP conformance report</h1>\n<div class=\"env\">swisp_conform " << kAppVersion << " ("
      << (opt.render_only ? "render only" : opt.make_golden ? "make-golden" : "check") << "), " << htmlEscape(env.started)
      << "<br>library " << htmlEscape(env.version) << " (" << htmlEscape(env.commit) << ", "
      << htmlEscape(env.commit_date) << ", " << htmlEscape(env.build_type) << "), headers "
      << htmlEscape(env.header_version) << "<br>board " << htmlEscape(env.host) << ", L4T "
      << htmlEscape(env.l4t.empty() ? std::string("(not a Jetson)") : env.l4t) << "</div>\n";
    h << "<div class=\"sum\"><span class=\"result\">"
      << (opt.render_only ? "Pictures only" : opt.make_golden ? "Golden generation" : bad ? "Result: FAIL" : "Result: PASS")
      << "</span><span class=\"chip\">" << results.size() << " cases</span>";
    for (const auto& [v, n] : count) h << "<span class=\"chip\"><span class=\"v " << v << "\">" << v << "</span> " << n << "</span>";
    h << "<label><input type=\"checkbox\" id=\"onlybad\"> show only cases that are not PASS</label></div>\n";
    h << "<div class=\"env\">Pictures: input = the raw mosaic (top 8 bits); preview = each 2x2 Bayer cell as one pixel, "
         "levels stretched, no white balance; golden = the shipped result; output = this board's result; "
         "diff = |output - golden| x16, black where identical. Click a picture for full size.</div>\n";
    for (const Result& r : results) {
        const fs::path dir = fs::path(r.out_dir);
        const std::string rel = r.engine + "/" + r.id + "/";
        h << "<div class=\"case\" data-v=\"" << r.verdict << "\"><div>";
        h << "<span class=\"v " << r.verdict << "\">" << r.verdict << "</span> <span class=\"id\">" << htmlEscape(r.engine)
          << "/" << htmlEscape(r.id) << "</span>";
        if (!r.title.empty()) h << "<div class=\"title\">" << htmlEscape(r.title) << "</div>";
        if (r.compared)
            h << "<div class=\"meta\">max abs " << r.max_abs << " · mean abs " << fmt("%.6f", r.mean_abs) << " · differing "
              << fmt("%.4f", r.diff_fraction * 100.0) << "% · " << r.frames << " frames"
              << (r.frames_consistent ? "" : " (differ!)") << "</div>";
        if (!r.stages_on.empty()) {
            h << "<div class=\"meta\">stages on:";
            for (const std::string& st : r.stages_on) h << " " << htmlEscape(st);
            h << "</div>";
        }
        if (!r.reason.empty()) h << "<div class=\"reason\">" << htmlEscape(r.reason) << "</div>";
        h << "</div><div>";
        const int eyes = std::max<int>(1, static_cast<int>(r.eye.size()));
        for (int e = 0; e < eyes; ++e) {
            h << "<div class=\"pics\">";
            const std::pair<const char*, const char*> pics[] = {
                {"input_preview", "input (preview)"}, {"golden", "golden"}, {"output", "output"}, {"diff", "diff x16"}};
            for (const auto& [base, label] : pics) {
                const std::string name = pngName(base, e);
                std::string cap = std::string(label) + (eyes > 1 ? (e ? " · right" : " · left") : "");
                if (!r.out_dir.empty() && fs::exists(dir / name)) {
                    // The preview links to the full mosaic; the others to themselves.
                    const std::string target = std::string(base) == "input_preview" ? pngName("input", e) : name;
                    h << "<figure><a href=\"" << htmlEscape(rel + target) << "\" target=\"_blank\"><img loading=\"lazy\" src=\""
                      << htmlEscape(rel + name) << "\" alt=\"" << htmlEscape(cap) << "\"></a><figcaption>" << htmlEscape(cap)
                      << "</figcaption></figure>";
                } else {
                    h << "<figure><div class=\"none\">no " << htmlEscape(label) << "</div><figcaption>" << htmlEscape(cap)
                      << "</figcaption></figure>";
                }
            }
            h << "</div>";
        }
        h << "</div></div>\n";
    }
    h << R"(<script>
document.getElementById('onlybad').addEventListener('change',function(e){
  document.querySelectorAll('.case').forEach(function(c){
    var v=c.getAttribute('data-v');c.style.display=(e.target.checked&&(v==='PASS'))?'none':'';});});
</script>
</body></html>
)";
    writeText(out / "report.html", h.str());
}

void usage() {
    std::cout <<
        "usage: swisp_conform [options] <cases dir>\n"
        "  Runs every case under <cases dir> (any depth: <engine>/<case_id>/case.json)\n"
        "  through the installed Nexell SW ISP and compares the output with the golden.\n"
        "options:\n"
        "  --out DIR          results directory (default: results)\n"
        "  --case ID          only this case (repeatable)\n"
        "  --engine NAME      only this engine (repeatable)\n"
        "  --frames N         override every case's frame count\n"
        "  --golden-key KEY   compare with / write golden.KEY (default: the board's r36/r39 if the case has it, else default)\n"
        "  --make-golden      write the output as the golden (kit maintainers only)\n"
        "  --list             list the cases and exit\n"
        "  --no-png           do not write the PNG pictures and report.html\n"
        "  --render-only      only turn the inputs and goldens into PNGs (no ISP run; any machine)\n"
        "  --verbose          echo the library's log\n"
        "  --version          print versions and exit\n"
        "exit status: 0 no FAIL/ERROR, 1 FAIL or ERROR, 2 usage or no cases\n";
}

} // namespace

int main(int argc, char** argv) {
    Options opt;
    std::vector<std::string> args(argv + 1, argv + argc);
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& a = args[i];
        auto need = [&](const char* what) -> std::string {
            if (i + 1 >= args.size()) { std::cerr << a << ": needs " << what << "\n"; std::exit(2); }
            return args[++i];
        };
        if (a == "--out") opt.out_dir = need("a directory");
        else if (a == "--case") opt.only_ids.push_back(need("an id"));
        else if (a == "--engine") opt.only_engines.push_back(need("an engine"));
        else if (a == "--frames") opt.frames_override = std::atoi(need("a count").c_str());
        else if (a == "--golden-key") opt.golden_key = need("a key");
        else if (a == "--make-golden") opt.make_golden = true;
        else if (a == "--list") opt.list = true;
        else if (a == "--no-png") opt.png = false;
        else if (a == "--render-only") opt.render_only = true;
        else if (a == "--verbose") opt.verbose = true;
        else if (a == "--version") {
            std::cout << "swisp_conform " << kAppVersion << ", case format " << kCaseFormat << "\n"
                      << "headers " << NEXELL_SWISP_VERSION_STRING << ", library " << sw::libraryVersion() << " ("
                      << sw::libraryCommit() << ", " << sw::libraryCommitDate() << ", " << sw::libraryBuildType()
                      << ")\n";
            return 0;
        } else if (a == "-h" || a == "--help") { usage(); return 0; }
        else if (!a.empty() && a[0] == '-') { std::cerr << "unknown option " << a << "\n"; usage(); return 2; }
        else if (opt.cases_dir.empty()) opt.cases_dir = a;
        else { std::cerr << "one cases directory only\n"; return 2; }
    }
    if (opt.cases_dir.empty()) { usage(); return 2; }
    if (!fs::is_directory(opt.cases_dir)) { std::cerr << opt.cases_dir << ": not a directory\n"; return 2; }

    // Every case.json under the directory, in path order.
    std::vector<fs::path> dirs;
    std::error_code ec;
    for (auto it = fs::recursive_directory_iterator(opt.cases_dir, fs::directory_options::follow_directory_symlink, ec);
         !ec && it != fs::recursive_directory_iterator(); it.increment(ec))
        if (it->is_regular_file() && it->path().filename() == "case.json") dirs.push_back(it->path().parent_path());
    std::sort(dirs.begin(), dirs.end());
    auto wanted = [&](const std::string& id, const std::string& engine) {
        if (!opt.only_ids.empty() && std::find(opt.only_ids.begin(), opt.only_ids.end(), id) == opt.only_ids.end())
            return false;
        if (!opt.only_engines.empty() &&
            std::find(opt.only_engines.begin(), opt.only_engines.end(), engine) == opt.only_engines.end())
            return false;
        return true;
    };

    if (opt.list) {
        for (const fs::path& d : dirs) {
            if (!wanted(d.filename().string(), d.parent_path().filename().string())) continue;
            Case c;
            std::string err;
            const bool ok = loadCase(d, c, err);
            std::cout << d.parent_path().filename().string() << "/" << d.filename().string() << "  "
                      << (ok ? c.kind + "  " + c.title : "INVALID: " + err) << "\n";
        }
        return 0;
    }

    g_echo = opt.verbose;
    installLogCapture();
    sw::setLogLevel(sw::LogLevel::Info);
    fs::create_directories(opt.out_dir, ec);
    if (ec) { std::cerr << "cannot create " << opt.out_dir << ": " << ec.message() << "\n"; return 2; }
    const Env env = collectEnv();
    takeLog();

    std::vector<Result> results;
    for (const fs::path& d : dirs) {
        if (!wanted(d.filename().string(), d.parent_path().filename().string())) continue;
        Result r;
        r.id = d.filename().string();
        r.engine = d.parent_path().filename().string();
        r.dir = fs::absolute(d).lexically_normal().string();
        Case c;
        std::string err;
        if (!loadCase(d, c, err)) {
            r.verdict = "ERROR";
            r.reason = err;
        } else {
            r.kind = c.kind;
            r.title = c.title;
            r.stages_on = c.stages_on;
            if (c.kind != "image") {
                r.verdict = "SKIP";
                r.reason = "kind \"" + c.kind + "\" is not supported by this app version";
            } else {
                runImageCase(c, opt, env.l4t_key, r);
            }
        }
        const std::string log = takeLog();
        if (!r.out_dir.empty()) {
            writeText(fs::path(r.out_dir) / "swisp.log", log);
            writeText(fs::path(r.out_dir) / "result.json", resultJson(r, "") + "\n");
        }
        std::cerr << r.verdict << "  " << r.engine << "/" << r.id << (r.reason.empty() ? "" : "  (" + r.reason + ")")
                  << "\n";
        results.push_back(std::move(r));
    }
    if (results.empty()) { std::cerr << "no cases found under " << opt.cases_dir << "\n"; return 2; }
    writeReports(opt.out_dir, env, results, opt);
    if (opt.png) writeHtml(opt.out_dir, env, results, opt);
    for (const Result& r : results)
        if (r.verdict == "FAIL" || r.verdict == "ERROR") return 1;
    return 0;
}
