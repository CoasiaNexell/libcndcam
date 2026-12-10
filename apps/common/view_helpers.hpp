// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Small display helpers the CND and CNS sessions share, so the two show the
// same things the same way:
//
//   - depthDisplayRange(): the depth range the views colour, by the baseline.
//   - logstrip::*: the pieces of the Log strip -- the smoothing behind the
//     numbers, the processor load, and how a value is written. Each session
//     builds its own sections from them.

#include "cndcam/types.hpp"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <iterator>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

#if defined(_WIN32)
#  ifndef NOMINMAX
#    define NOMINMAX
#  endif
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#else
#  include <unistd.h>
#endif

// The depth range the views colour, by the camera's baseline: a 20 mm module
// is short range and a 60 mm one long range, so the two products of a baseline
// look alike. By the baseline rather than the model name, because a model can
// be wrong where the baseline is measured. Colour only: the depth is unchanged.
struct DepthDisplayRange {
    double min_m;
    double max_m;
};

inline DepthDisplayRange depthDisplayRange(double baseline_m) {
    const bool short_range = baseline_m < 0.04;
    return short_range ? DepthDisplayRange{0.07, 0.94} : DepthDisplayRange{0.19, 2.83};
}

// The baseline depthDisplayRange() goes by: the calibration's when there is
// one, else the product profile's. Never 0 for "not known yet": that reads as
// a 20 mm module and gave a 60 mm one the short range.
inline double depthRangeBaseline(double calibration_m, double profile_m) {
    return calibration_m > 0.0 ? calibration_m : profile_m;
}

namespace logstrip {

// One stage's time for the overlay, smoothed so a 30 fps number can be read.
struct StageMs {
    double value = 0.0;
    bool primed = false;
    void add(double ms) {
        value = primed ? value * 0.9 + ms * 0.1 : ms;
        primed = true;
    }
};

// Results a second, from the gap between two arrivals and smoothed like a
// stage. Not 1000 / total: the stages overlap, so a frame takes longer end to
// end than the gap between it and the next. A gap of a second or more is a
// stream that stopped, and starts the average over.
struct RateHz {
    StageMs interval;
    uint64_t last_ns = 0;
    void tick(uint64_t now_ns) {
        if (last_ns != 0 && now_ns > last_ns) {
            const double ms = (now_ns - last_ns) / 1e6;
            if (ms < 1000.0) interval.add(ms);
            else interval = StageMs{};
        }
        last_ns = now_ns;
    }
    bool primed() const { return interval.primed && interval.value > 0.0; }
    double hz() const { return 1000.0 / interval.value; }
};

inline uint64_t steadyNowNs() {
    return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                                     std::chrono::steady_clock::now().time_since_epoch())
                                     .count());
}

constexpr double kMb = 1024.0 * 1024.0;

// GPU (device) memory of the items, for Memory Usage. On Jetson that comes out
// of the same DRAM as the host.
inline double deviceMb(const std::vector<cndcam::MemoryItem>& items) {
    double mb = 0.0;
    for (const cndcam::MemoryItem& item : items)
        if (!item.host) mb += static_cast<double>(item.bytes) / kMb;
    return mb;
}

// Processor Usage: this process's CPU time against the wall clock of every
// core together, so 100 is the whole machine, and the GPU's busy share as the
// driver reports it -- the GPU's, not this process's, which nothing else on
// the board tells apart. Both over the last second; -1 until one has passed.
class ProcessorLoad {
public:
    ProcessorLoad() {
        for (const char* path : {"/sys/devices/platform/gpu.0/load",
                                 "/sys/devices/platform/bus@0/17000000.gpu/load"}) {
            if (std::ifstream(path)) {
                gpu_path_ = path;
                break;
            }
        }
    }

    double cpu() const { return cpu_; }
    double gpu() const { return gpu_; }

    // Every pass of the GUI loop. The GPU figure is a reading of the moment,
    // so it is read ten times a second and averaged; the CPU time is a
    // counter, so the two ends of the second are enough.
    void sample() {
        const auto now = std::chrono::steady_clock::now();
        if (now - last_read_ < std::chrono::milliseconds(100)) return;
        last_read_ = now;
        int permille = 0;
        if (!gpu_path_.empty() && (std::ifstream(gpu_path_) >> permille)) {
            gpu_sum_ += permille / 10.0;
            ++gpu_reads_;
        }
        if (now - window_start_ < std::chrono::seconds(1)) return;
        const double cpu_s = processCpuSeconds();
        if (window_cpu_s_ >= 0.0 && cpu_s >= 0.0) {
            const double wall_s = std::chrono::duration<double>(now - window_start_).count();
            const unsigned cores = std::max(1u, std::thread::hardware_concurrency());
            cpu_ = 100.0 * (cpu_s - window_cpu_s_) / (wall_s * static_cast<double>(cores));
        }
        if (gpu_reads_ > 0) gpu_ = gpu_sum_ / gpu_reads_;
        window_start_ = now;
        window_cpu_s_ = cpu_s;
        gpu_sum_ = 0.0;
        gpu_reads_ = 0;
    }

private:
    // The CPU time this process has used, user and kernel together. Linux:
    // utime + stime, fields 14 and 15 of /proc/self/stat, counted from after
    // the command name, which is in parentheses and may hold spaces.
    static double processCpuSeconds() {
#if defined(_WIN32)
        FILETIME created, exited, kernel, user;
        if (!GetProcessTimes(GetCurrentProcess(), &created, &exited, &kernel, &user)) return -1.0;
        const auto ticks = [](const FILETIME& t) {
            return (static_cast<unsigned long long>(t.dwHighDateTime) << 32) | t.dwLowDateTime;
        };
        return static_cast<double>(ticks(kernel) + ticks(user)) * 1e-7;   // 100 ns units
#else
        std::ifstream in("/proc/self/stat");
        std::string stat((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
        const std::size_t close = stat.rfind(')');
        if (close == std::string::npos) return -1.0;
        std::istringstream fields(stat.substr(close + 1));
        std::string skip;
        for (int i = 3; i < 14; ++i) fields >> skip;
        unsigned long long utime = 0, stime = 0;
        if (!(fields >> utime >> stime)) return -1.0;
        return static_cast<double>(utime + stime) / static_cast<double>(sysconf(_SC_CLK_TCK));
#endif
    }

    std::string gpu_path_;
    std::chrono::steady_clock::time_point last_read_{}, window_start_{};
    double window_cpu_s_ = -1.0;
    double gpu_sum_ = 0.0;
    int gpu_reads_ = 0;
    double cpu_ = -1.0, gpu_ = -1.0;
};

// A number for the Log strip with its unit after it, or "-" for one that has
// not been measured yet or does not apply -- printing 0.0 for those reads as a
// measurement rather than as "did not happen".
inline std::string infoValue(bool known, double value, const char* unit) {
    if (!known) return "-";
    char buf[32];
    std::snprintf(buf, sizeof buf, "%.1f %s", value, unit);
    return buf;
}

inline std::string infoValue(const StageMs& v) { return infoValue(v.primed, v.value, "ms"); }

} // namespace logstrip
