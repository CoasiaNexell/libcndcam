// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_esp876_xu_probe: interrogate an eSP876 module's UVC Extension Unit and read
// the registers the native backend depends on.
//
// It establishes that the vendor control path is reachable through the in-tree
// uvcvideo driver, and it is where the note gets checked against the
// hardware. Two mismatches already surfaced this way -- payload size and the
// selector count -- so the tool prints what it measured rather than what was
// specified.
//
//   cndcam_esp876_xu_probe [--dev /dev/videoN] [--stream] [--set-post-process]
//
// --stream reads the hardware post-process register while streaming, because
// starting a stream reinitialises it.
//
// --flash-dump <dir> saves each readable flash region to a file. It is the
// backup to take before anything is ever written to a module, and it reads
// only -- there is no write path in FlashReader and none planned.
#include "backends/esp876/esp876_depth.hpp"
#include "backends/esp876/esp876_flash.hpp"
#include "backends/esp876/esp876_thermal_comp.hpp"
#include "backends/esp876/esp876_xu.hpp"

#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <regex>
#include <algorithm>
#include <string>
#include <vector>


#include <fcntl.h>
#include <linux/videodev2.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

using cndcam::esp876::XuDevice;
using cndcam::esp876::XuInfo;

namespace {

const char* selectorName(int cs) {
    switch (cs) {
        default: return "";   // roles are the layout module's knowledge, not ours
    }
}

// Find the node that answers Extension Unit queries. Only the one owning the
// VideoControl interface does; the rest of a multi-node device return ENOTTY.
std::string findControlNode() {
    for (int i = 0; i < 64; ++i) {
        char path[32];
        std::snprintf(path, sizeof(path), "/dev/video%d", i);
        XuDevice d;
        if (d.open(path)) return path;
    }
    return {};
}

void printProbe(const XuInfo& info) {
    std::printf("\n=== VC_EXTENSION_UNIT descriptor ===\n");
    if (info.descriptor_read) {
        std::printf("  usb id        %04x:%04x\n", info.vendor_id, info.product_id);
        std::printf("  bUnitID       %u\n", info.unit_id);
        std::printf("  guid          %s\n", info.guid.c_str());
        std::printf("  bNumControls  %u\n", info.num_controls);
        std::printf("  bControlSize  %u\n", info.control_size);
        std::printf("  bmControls    ");
        for (unsigned i = 0; i < info.control_size; ++i) std::printf("%02x ", info.bm_controls[i]);
        int bits = 0;
        std::printf("  -> selectors");
        for (unsigned i = 0; i < info.control_size; ++i)
            for (int k = 0; k < 8; ++k)
                if (info.bm_controls[i] >> k & 1) { std::printf(" 0x%02X", i * 8 + k + 1); ++bits; }
        std::printf("  (%d bits set)\n", bits);
        if (bits != info.num_controls)
            std::printf("  NOTE: bmControls has %d bits set but bNumControls says %u. The bitmap\n"
                        "        and the device's own answers below are authoritative.\n",
                        bits, info.num_controls);
    } else {
        std::printf("  (could not locate the descriptor via sysfs)\n");
    }

    std::printf("\n=== selectors the device answers ===\n");
    std::printf("  %-6s %-22s %8s  %s\n", "CS", "role", "GET_LEN", "GET_INFO");
    bool any_dynamic = false;
    for (int cs = 1; cs <= 0x10; ++cs) {
        if (!info.present[cs]) continue;
        if (info.length[cs] < 0) {
            any_dynamic = true;
            std::printf("  0x%02X   %-22s %8s  %s\n", cs, selectorName(cs), "dynamic", "not queried");
            continue;
        }
        std::printf("  0x%02X   %-22s %8d  0x%02X (%s%s)\n", cs, selectorName(cs), info.length[cs],
                    info.caps[cs], (info.caps[cs] & 1) ? "GET" : "-",
                    (info.caps[cs] & 2) ? "/SET" : "");
    }
    if (any_dynamic)
        std::printf("\n  That selector is left alone on purpose. Its length is set by the pending\n"
                    "  command, and the driver settles on a length the first time it is touched.\n"
                    "  Touching it with none pending breaks every later flash transfer with\n"
                    "  ENOBUFS -- for this process and the next one -- until the module is\n"
                    "  re-plugged. Its presence above comes from the descriptor bitmap.\n");
    std::printf("\n  The device reports a length per selector and uvcvideo requires an exact match.\n"
                "  the ioctl size to equal GET_LEN exactly (ENOBUFS otherwise), so the sizes\n"
                "  above are what an implementation must use.\n");
}

bool streamOnce(const char* dev, XuDevice& xu) {
    const int fd = ::open(dev, O_RDWR);
    if (fd < 0) { std::printf("  open(%s): %s\n", dev, std::strerror(errno)); return false; }

    v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (::ioctl(fd, VIDIOC_G_FMT, &fmt) < 0) {
        std::printf("  G_FMT: %s\n", std::strerror(errno)); ::close(fd); return false;
    }
    std::printf("  format        %ux%u fourcc %.4s\n", fmt.fmt.pix.width, fmt.fmt.pix.height,
                reinterpret_cast<const char*>(&fmt.fmt.pix.pixelformat));

    v4l2_requestbuffers req{};
    req.count = 4; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
    if (::ioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
        std::printf("  REQBUFS: %s\n", std::strerror(errno)); ::close(fd); return false;
    }
    std::vector<void*> maps(req.count, nullptr);
    std::vector<std::size_t> lens(req.count, 0);
    for (unsigned i = 0; i < req.count; ++i) {
        v4l2_buffer b{};
        b.type = req.type; b.memory = req.memory; b.index = i;
        if (::ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) { ::close(fd); return false; }
        lens[i] = b.length;
        maps[i] = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
        if (::ioctl(fd, VIDIOC_QBUF, &b) < 0) { ::close(fd); return false; }
    }
    int type = req.type;
    if (::ioctl(fd, VIDIOC_STREAMON, &type) < 0) {
        std::printf("  STREAMON: %s\n", std::strerror(errno)); ::close(fd); return false;
    }

    std::uint8_t v = 0;
    if (xu.readRegister(cndcam::esp876::layout::Register::kHwPostProcess, v))
        std::printf("  post-process while streaming = 0x%02X  (%s)\n", v,
                    cndcam::esp876::layout::postProcessEnabled(v) ? "on" : "off");

    // Two frames, so a counter delta can be seen.
    std::uint16_t counters[2] = {0, 0};
    for (int f = 0; f < 2; ++f) {
        v4l2_buffer b{};
        b.type = req.type; b.memory = req.memory;
        if (::ioctl(fd, VIDIOC_DQBUF, &b) < 0) {
            std::printf("  DQBUF: %s\n", std::strerror(errno)); break;
        }
        counters[f] = cndcam::esp876::frameCounterFromRaw(
            static_cast<const std::uint8_t*>(maps[b.index]), b.bytesused);
        std::printf("  frame %d: %u bytes, embedded counter = %u\n", f, b.bytesused, counters[f]);
        ::ioctl(fd, VIDIOC_QBUF, &b);
    }
    if (counters[0] || counters[1])
        std::printf("  counter delta = %d\n", static_cast<int>(counters[1]) - counters[0]);

    ::ioctl(fd, VIDIOC_STREAMOFF, &type);
    for (unsigned i = 0; i < req.count; ++i)
        if (maps[i]) ::munmap(maps[i], lens[i]);
    ::close(fd);
    return true;
}


// One V4L2 capture node, mmap'd. Both the colour and depth pins are ordinary
// capture nodes -- the depth pin advertises YUYV too, because UVC has no depth
// format here, and its 2 bytes per pixel happen to match what Z14 needs.
struct Node {
    int fd = -1;
    std::vector<void*> maps;
    std::vector<std::size_t> lens;
    unsigned width = 0, height = 0;

    bool open(const char* path, unsigned w, unsigned h, unsigned fps) {
        fd = ::open(path, O_RDWR);
        if (fd < 0) { std::printf("    open(%s): %s\n", path, std::strerror(errno)); return false; }
        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = w; fmt.fmt.pix.height = h;
        fmt.fmt.pix.pixelformat = V4L2_PIX_FMT_YUYV;
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (::ioctl(fd, VIDIOC_S_FMT, &fmt) < 0) {
            std::printf("    S_FMT %ux%u: %s\n", w, h, std::strerror(errno)); return false;
        }
        width = fmt.fmt.pix.width; height = fmt.fmt.pix.height;
        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator = fps;
        ::ioctl(fd, VIDIOC_S_PARM, &parm);

        v4l2_requestbuffers req{};
        req.count = 4; req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; req.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd, VIDIOC_REQBUFS, &req) < 0) {
            std::printf("    REQBUFS: %s\n", std::strerror(errno)); return false;
        }
        maps.assign(req.count, nullptr); lens.assign(req.count, 0);
        for (unsigned i = 0; i < req.count; ++i) {
            v4l2_buffer b{};
            b.type = req.type; b.memory = req.memory; b.index = i;
            if (::ioctl(fd, VIDIOC_QUERYBUF, &b) < 0) return false;
            lens[i] = b.length;
            maps[i] = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd, b.m.offset);
            if (::ioctl(fd, VIDIOC_QBUF, &b) < 0) return false;
        }
        return true;
    }
    bool streamOn() {
        int t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (::ioctl(fd, VIDIOC_STREAMON, &t) < 0) {
            std::printf("    STREAMON: %s\n", std::strerror(errno)); return false;
        }
        return true;
    }
    // Returns the buffer index, or -1.
    int dequeue(std::size_t& bytes) {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
        if (::ioctl(fd, VIDIOC_DQBUF, &b) < 0) return -1;
        bytes = b.bytesused;
        return static_cast<int>(b.index);
    }
    void requeue(int index) {
        v4l2_buffer b{};
        b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE; b.memory = V4L2_MEMORY_MMAP;
        b.index = static_cast<unsigned>(index);
        ::ioctl(fd, VIDIOC_QBUF, &b);
    }
    void close() {
        if (fd < 0) return;
        int t = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        ::ioctl(fd, VIDIOC_STREAMOFF, &t);
        for (std::size_t i = 0; i < maps.size(); ++i) if (maps[i]) ::munmap(maps[i], lens[i]);
        ::close(fd); fd = -1;
    }
};

// Summarise a decoded Z16 map, and say whether it looks like a real depth field
// rather than a byte-order mistake.
struct DepthStats {
    std::size_t valid = 0, total = 0;
    std::uint16_t min = 0xFFFF, max = 0;
    double mean = 0.0;
    std::size_t plausible = 0;   // 100 mm .. 16383 mm
    // Mean |difference| between horizontally adjacent valid pixels. This is the
    // discriminator that actually settles byte order: a real depth field is
    // locally smooth, while a byte-swapped one is noise, because swapping moves
    // the high bits of a neighbouring value into the low bits of this one. The
    // plausible-range fraction barely separates the two.
    double roughness = 0.0;
};

DepthStats summarise(const std::vector<std::uint16_t>& z, int width, int height) {
    DepthStats s;
    s.total = z.size();
    double sum = 0;
    for (std::uint16_t v : z) {
        if (!v) continue;
        ++s.valid;
        sum += v;
        s.min = std::min(s.min, v);
        s.max = std::max(s.max, v);
        if (v >= 100 && v <= 16383) ++s.plausible;
    }
    s.mean = s.valid ? sum / static_cast<double>(s.valid) : 0.0;
    if (!s.valid) s.min = 0;

    double rough = 0; std::size_t pairs = 0;
    for (int y = 0; y < height; ++y) {
        const std::uint16_t* row = z.data() + static_cast<std::size_t>(y) * width;
        for (int x = 0; x + 1 < width; ++x) {
            if (!row[x] || !row[x + 1]) continue;
            rough += std::abs(static_cast<int>(row[x + 1]) - static_cast<int>(row[x]));
            ++pairs;
        }
    }
    s.roughness = pairs ? rough / static_cast<double>(pairs) : 0.0;
    return s;
}

void printStats(const char* label, const DepthStats& s) {
    std::printf("    %-18s valid %5.1f%%  min %5u  max %5u  mean %7.1f mm  "
                "neighbour |diff| %8.1f mm\n",
                label, 100.0 * s.valid / (s.total ? s.total : 1), s.min, s.max, s.mean,
                s.roughness);
}

// Phase 1-4: apply the documented start sequence, stream both pins, and decode
// Z14. The byte order is checked by decoding the same frame both ways and
// comparing how much of each lands in a physically plausible range -- an
// endianness mistake scatters values across the whole 14-bit space.
bool runZ14Session(XuDevice& xu, const char* color_node, const char* depth_node,
                   unsigned width, unsigned height, unsigned fps, std::uint8_t mode_byte,
                   int post_process) {   // >0 enable, <0 disable, 0 leave alone
    using namespace cndcam::esp876;

    std::printf("  start sequence (per the documented order)\n");

    // 1. Interleave off: the two-node modes deliver colour and depth as
    //    independent streams, which is what this exercises.
    if (!xu.writeRegister(cndcam::esp876::layout::Register::kInterleave, 0))
        std::printf("    1. interleave=0             FAILED: %s\n", std::strerror(xu.lastError()));
    else
        std::printf("    1. interleave=0             ok\n");

    // 2. IR/laser current is skipped: this module needs no projector for the
    //    test and the note gives no register address for it.
    std::printf("    2. IR/laser current        skipped (no projector needed here)\n");

    // 3. Depth data type, before Probe-and-Commit.
    if (!xu.writeRegister(cndcam::esp876::layout::Register::kDepthFormat, mode_byte)) {
        std::printf("    3. depth format = %-3u      FAILED: %s\n", mode_byte,
                    std::strerror(xu.lastError()));
        return false;
    }
    std::uint8_t verify = 0;
    xu.readRegister(cndcam::esp876::layout::Register::kDepthFormat, verify);
    std::printf("    3. depth format = %-3u      ok (reads back %u)\n", mode_byte, verify);
    if (verify != mode_byte) {
        std::printf("       NOTE: read-back differs from what was written\n");
        return false;
    }

    // 4. Resolution/fps commit, then STREAMON. No extra "start" command is
    //    needed on this module.
    Node color, depth;
    std::printf("    4. colour %ux%u @%u on %s\n", width, height, fps, color_node);
    if (!color.open(color_node, width, height, fps)) return false;
    std::printf("       depth  %ux%u @%u on %s\n", width, height, fps, depth_node);
    if (!depth.open(depth_node, width, height, fps)) { color.close(); return false; }
    if (!color.streamOn() || !depth.streamOn()) { color.close(); depth.close(); return false; }
    std::printf("       STREAMON both\n");

    // 5. Hardware post-process, which the is not on by default.
    std::uint8_t before = 0;
    xu.readRegister(cndcam::esp876::layout::Register::kHwPostProcess, before);
    if (post_process != 0) {
        const bool on = post_process > 0;
        std::uint8_t readback = 0; bool precondition_held = false;
        if (xu.setPostProcess(on, readback, precondition_held)) {
            // Ask the layout whether the readback means "on" rather than testing
            // a bit here: the enable and disable patterns overlap, so a naive
            // single-bit test reports enabled for both.
            const bool on_now = cndcam::esp876::layout::postProcessEnabled(readback);
            std::printf("    5. post-process %-7s     0x%02X -> 0x%02X (%s)\n",
                        on ? "enable" : "disable", before, readback,
                        on_now ? "enabled" : "not enabled");
            (void)precondition_held;
        } else {
            std::printf("    5. post-process enable     FAILED: %s\n", std::strerror(xu.lastError()));
        }
    } else {
        std::printf("    5. post-process            0x%02X, left alone (%s)\n", before,
                    cndcam::esp876::layout::postProcessEnabled(before) ? "on" : "off");
    }

    std::printf("\n  frames\n");
    const DepthFormat fmt = depthFormatOf(static_cast<DepthMode>(mode_byte));
    std::vector<std::uint16_t> le(static_cast<std::size_t>(width) * height);
    std::vector<std::uint16_t> be(le.size());
    bool ok = false;

    for (int f = 0; f < 4; ++f) {
        std::size_t cb = 0, db = 0;
        const int ci = color.dequeue(cb);
        const int di = depth.dequeue(db);
        if (ci < 0 || di < 0) { std::printf("    DQBUF failed\n"); break; }
        const auto* cp = static_cast<const std::uint8_t*>(color.maps[ci]);
        const auto* dp = static_cast<const std::uint8_t*>(depth.maps[di]);
        const std::uint16_t cc = frameCounterFromRaw(cp, cb);
        const std::uint16_t dc = frameCounterFromRaw(dp, db);
        std::printf("    [%d] colour %7zu B counter %5u | depth %7zu B counter %5u | %s\n", f, cb,
                    cc, db, dc, cc == dc ? "counters match" : "counters DIFFER");

        if (f == 3 && fmt == DepthFormat::kZ14) {
            decodeDepthToZ16(dp, db, DepthFormat::kZ14, static_cast<int>(width),
                             static_cast<int>(height), nullptr, le.data());
            // Same frame decoded big-endian, purely to show which order is right.
            for (std::size_t i = 0; i < be.size(); ++i)
                be[i] = static_cast<std::uint16_t>(((dp[i * 2] << 8) | dp[i * 2 + 1]) & 0x3FFF);
            std::printf("\n  Z14 decode, same frame both ways\n");
            const auto sl = summarise(le, static_cast<int>(width), static_cast<int>(height));
            const auto sb = summarise(be, static_cast<int>(width), static_cast<int>(height));
            printStats("little-endian", sl);
            printStats("big-endian", sb);
            const bool le_wins = sl.roughness < sb.roughness;
            std::printf("    -> %s (neighbour |diff| %.0f vs %.0f mm, %.0fx smoother)\n",
                        le_wins ? "LITTLE-endian confirmed" : "BIG-endian confirmed",
                        sl.roughness, sb.roughness,
                        le_wins ? sb.roughness / (sl.roughness > 0 ? sl.roughness : 1)
                                : sl.roughness / (sb.roughness > 0 ? sb.roughness : 1));
            ok = le_wins;
        }
        color.requeue(ci);
        depth.requeue(di);
    }

    color.close();
    depth.close();
    return ok;
}

// FNV-1a, so a dump can be compared with a later one without pulling in a hash
// library. Collisions do not matter here: the files are kept, and this is for
// telling at a glance whether two reads of the same module agree.
std::uint32_t fnv1a(const std::vector<std::uint8_t>& v) {
    std::uint32_t h = 2166136261u;
    for (std::uint8_t b : v) { h ^= b; h *= 16777619u; }
    return h;
}

// Save every flash region the layout can place. Read-only.
//
// A region the layout does not locate is reported and skipped rather than
// treated as a failure: a backup that refused to run because one region is
// unknown would be worse than one that says so.
//
// Calibration tables here are the Factory slot-0 files. The other slots, and the
// User copies, are --calib-scan's business, because reading a file a module does
// not have is not free on this device and a backup should not risk it.
bool dumpFlash(const char* video_path, const std::string& dir) {
    if (!cndcam::esp876::FlashReader::isAvailable()) {
        std::printf("  no layout module linked in; flash is unavailable\n");
        return false;
    }
    cndcam::esp876::FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }

    using R = cndcam::esp876::layout::Region;
    const struct { R region; const char* name; } regions[] = {
        {R::kSerial,          "serial"},
        {R::kDeviceStrings,   "device_strings"},
        {R::kFilesystemTable, "filesystem_table"},
        {R::kCalibration,     "calibration"},
        {R::kZdTable,         "zd_table"},
        {R::kRectifyTable,    "rectify_table"},
        {R::kYOffset,         "y_offset"},
    };

    // Several region names resolve to the same place on this chip, so print the
    // extent and flag a repeat. A backup that lists four files without saying
    // that two of them are the same block invites someone to trust a coverage
    // it does not have.
    std::printf("  %-18s %8s %7s  %8s  %s\n", "region", "offset", "bytes", "fnv1a", "file");
    struct Seen { std::uint32_t off, size; std::uint32_t hash; const char* name; };
    std::vector<Seen> seen;

    int saved = 0, skipped = 0;
    for (const auto& r : regions) {
        std::uint32_t off = 0, size = 0;
        if (!cndcam::esp876::layout::regionExtent(r.region, off, size)) {
            std::printf("  %-18s %s\n", r.name, "not located on this chip; skipped");
            ++skipped;
            continue;
        }
        std::vector<std::uint8_t> blob;
        if (!fr.read(r.region, blob)) {
            std::printf("  %-18s read failed: %s\n", r.name, std::strerror(fr.lastError()));
            ++skipped;
            continue;
        }
        const std::string path = dir + "/" + r.name + ".bin";
        FILE* f = std::fopen(path.c_str(), "wb");
        if (!f) {
            std::printf("  %-18s cannot write %s: %s\n", r.name, path.c_str(), std::strerror(errno));
            ++skipped;
            continue;
        }
        const bool wrote = blob.empty() ||
                           std::fwrite(blob.data(), 1, blob.size(), f) == blob.size();
        std::fclose(f);
        if (!wrote) {
            std::printf("  %-18s short write to %s\n", r.name, path.c_str());
            ++skipped;
            continue;
        }
        const std::uint32_t h = fnv1a(blob);
        const char* dup = nullptr;
        for (const auto& s : seen)
            if (s.hash == h && s.size == blob.size()) { dup = s.name; break; }
        std::printf("  %-18s %8u %7zu  %08X  %s%s%s%s\n",
                    r.name, off, blob.size(), h, path.c_str(),
                    dup ? "   (same block as " : "", dup ? dup : "", dup ? ")" : "");
        seen.push_back({off, static_cast<std::uint32_t>(blob.size()), h, r.name});
        ++saved;
    }

    // The serial is the one region whose content can be checked by eye against
    // the USB descriptor, so print it: it proves the read reached the module
    // rather than returning a buffer of zeros.
    std::vector<std::uint8_t> serial;
    if (fr.read(R::kSerial, serial)) {
        // The string is not at the start of the block -- a header precedes it --
        // so take the longest printable run rather than reading from byte 0.
        std::string best, run;
        for (std::uint8_t b : serial) {
            if (b >= 0x20 && b < 0x7F) run += static_cast<char>(b);
            else { if (run.size() > best.size()) best = run; run.clear(); }
        }
        if (run.size() > best.size()) best = run;
        std::printf("\n  longest text in the block: \"%s\"\n"
                    "  compare it with the USB descriptor's serial -- a match proves the read\n"
                    "  reached the module rather than returning a buffer of zeros.\n", best.c_str());
    }
    std::printf("  %d region(s) saved, %d skipped\n", saved, skipped);
    return saved > 0;
}


// One fixed-point element of a calibration field, read byte-wise: the block
// sits two bytes off four-byte alignment. Mirrors readCalibField() in
// cnd_usb_adapter.cpp, which the probe does not link.
bool calibElement(const std::vector<std::uint8_t>& blk, cndcam::esp876::layout::CalibFieldSpec f,
                  int shift, int index, double& out) {
    const int width = f.stride >= 4 ? 4 : 2;
    const long o = static_cast<long>(f.offset) + shift + static_cast<long>(f.stride) * index;
    if (o < 0 || static_cast<std::size_t>(o + width) > blk.size()) return false;
    std::int32_t raw = 0;
    if (width == 4)
        raw = static_cast<std::int32_t>(blk[o] | (blk[o + 1] << 8) | (blk[o + 2] << 16) |
                                        (static_cast<std::uint32_t>(blk[o + 3]) << 24));
    else
        raw = static_cast<std::int16_t>(blk[o] | (blk[o + 1] << 8));
    out = static_cast<double>(raw) / static_cast<double>(1u << f.frac_bits);
    return true;
}

bool saveBlob(const std::string& dir, const std::string& name, const std::vector<std::uint8_t>& v) {
    if (dir.empty()) return true;
    const std::string path = dir + "/" + name;
    FILE* f = std::fopen(path.c_str(), "wb");
    if (!f) return false;
    const bool ok = v.empty() || std::fwrite(v.data(), 1, v.size(), f) == v.size();
    std::fclose(f);
    return ok;
}

// Which calibration slots this module holds, and what output size each was
// made for. Read-only.
//
// The slot a mode uses is not written down anywhere for our modules -- the
// vendor's mode table covers its own products, not CND -- so this measures it:
// each slot's calibration log records the output size it describes.
//
// Slots are read in order and the scan stops at the first that is refused: a
// module calibrated for N resolutions fills slots 0..N-1. A refused read costs
// nothing on a CND110 -- the reads after it succeed -- but there is no reason to
// spend a STALL per empty slot either. The User copy is read only when asked,
// for slot 0.
bool calibScan(const char* video_path, const std::string& dir, bool with_user) {
    using namespace cndcam::esp876;
    if (!FlashReader::isAvailable()) {
        std::printf("  no layout module linked in; flash is unavailable\n");
        return false;
    }
    layout::CalibLayout L;
    if (!layout::calibLayout(L)) {
        std::printf("  layout has no calibration field map\n");
        return false;
    }
    {
        std::uint32_t probe_size = 0;
        if (!layout::fileExtent(layout::CalibFile{}, probe_size)) {
            std::printf("  the linked layout module predates calibration files; rebuild it\n");
            return false;
        }
    }
    FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }

    auto describe = [&](const char* tag, const std::vector<std::uint8_t>& blk) {
        int shift = 0;
        if (!layout::calibOffsetShift(blk.data(), blk.size(), shift)) {
            std::printf("  %-12s %5zu B  not a calibration log (header does not parse)\n",
                        tag, blk.size());
            return;
        }
        const int tables = blk[22] | (blk[23] << 8);
        double d[4] = {0}, p1fx = 0, p1cx = 0, p1cy = 0, kfx = 0, kcx = 0, kcy = 0, tx = 0;
        for (int i = 0; i < 4; ++i) calibElement(blk, L.dims, shift, i, d[i]);
        calibElement(blk, L.p1, shift, 0, p1fx);
        calibElement(blk, L.p1, shift, 2, p1cx);
        calibElement(blk, L.p1, shift, 6, p1cy);
        calibElement(blk, L.left_fx, shift, 0, kfx);
        calibElement(blk, L.left_cx, shift, 0, kcx);
        calibElement(blk, L.left_cy, shift, 0, kcy);
        calibElement(blk, L.t, shift, 0, tx);
        std::printf("  %-12s %5zu B  tables %2d  dims in %4.0fx%-4.0f out %4.0fx%-4.0f"
                    "  K fx %8.3f c (%7.2f,%7.2f)  P1 fx %8.3f c (%7.2f,%7.2f)  Tx %7.3f mm"
                    "  fnv1a %08X\n",
                    tag, blk.size(), tables, d[0], d[1], d[2], d[3], kfx, kcx, kcy, p1fx, p1cx,
                    p1cy, tx, fnv1a(blk));
    };

    int found = 0;
    for (int slot = 0; slot < layout::kCalibSlots; ++slot) {
        char tag[32];
        std::vector<std::uint8_t> log;
        std::snprintf(tag, sizeof(tag), "F slot %d", slot);
        if (!fr.read(layout::CalibFile{layout::Region::kCalibration, layout::CalibGroup::kFactory,
                                       slot},
                     log)) {
            std::printf("  %-12s refused (%s) -- stopping here; slots past a gap are not read\n",
                        tag, std::strerror(fr.lastError()));
            break;
        }
        ++found;
        describe(tag, log);

        std::vector<std::uint8_t> zd, rect;
        const bool zd_ok = fr.read(layout::CalibFile{layout::Region::kZdTable,
                                                     layout::CalibGroup::kFactory, slot}, zd);
        const bool rect_ok = fr.read(layout::CalibFile{layout::Region::kRectifyTable,
                                                       layout::CalibGroup::kFactory, slot}, rect);
        std::printf("  %-12s zd %s", "", zd_ok ? "" : "refused");
        if (zd_ok) {
            // Big-endian 16-bit millimetres per disparity code. Code 2 is the far
            // end, so print a few to compare against 8*fx*B/(code-1).
            auto zat = [&](int c) { return (zd[c * 2] << 8) | zd[c * 2 + 1]; };
            std::printf("%zu B  z[2]=%d z[16]=%d z[128]=%d z[1024]=%d", zd.size(), zat(2), zat(16),
                        zat(128), zat(1024));
        }
        std::printf("   rectify %s", rect_ok ? "" : "refused");
        if (rect_ok) std::printf("%zu B fnv1a %08X", rect.size(), fnv1a(rect));
        std::printf("\n");

        char name[64];
        std::snprintf(name, sizeof(name), "calib_log_f%d.bin", slot);
        saveBlob(dir, name, log);
        if (zd_ok) { std::snprintf(name, sizeof(name), "zd_f%d.bin", slot); saveBlob(dir, name, zd); }
        if (rect_ok) { std::snprintf(name, sizeof(name), "rectify_f%d.bin", slot); saveBlob(dir, name, rect); }
    }

    if (with_user && found > 0) {
        std::vector<std::uint8_t> log;
        if (fr.read(layout::CalibFile{layout::Region::kCalibration, layout::CalibGroup::kUser, 0},
                    log)) {
            describe("U slot 0", log);
            saveBlob(dir, "calib_log_u0.bin", log);
        } else {
            std::printf("  %-12s refused (%s)\n", "U slot 0", std::strerror(fr.lastError()));
        }
    }
    std::printf("  %d Factory slot(s) present\n", found);
    return found > 0;
}


// What the module's filesystem table records for every calibration File ID,
// Factory and User. Read-only.
//
// A refused read of a file says only that the read was refused; this says
// whether the module holds the file and how long it is, which is what a write
// would be aimed at. The User lengths also say whether a copy carries the
// 32-byte checksum tail.
//
// With `dir`, every file the table records is saved there: the complete backup,
// which --calib-scan is not -- it stops at the first slot without a log, and a
// CND100 keeps ZD tables in slots past that.
bool fsScan(const char* video_path, const std::string& dir) {
    using namespace cndcam::esp876;
    if (!FlashReader::isAvailable() || layout::fileLengthQuerySteps() <= 0) {
        std::printf("  the linked layout module predates the filesystem query; rebuild it\n");
        return false;
    }
    FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }
    using R = layout::Region;
    const struct { const char* name; R region; } kinds[] = {
        {"y_offset", R::kYOffset},
        {"rectify", R::kRectifyTable},
        {"zd", R::kZdTable},
        {"log", R::kCalibration},
    };
    std::printf("  %-9s %-7s %4s  %s\n", "file", "group", "slot", "recorded length");
    int answered = 0, unsaved = 0;
    for (const auto& k : kinds) {
        // The Factory size is the body; a User copy is compared against it so a
        // checksum tail shows as exactly 32 more.
        std::uint32_t body = 0;
        layout::fileExtent(layout::CalibFile{k.region, layout::CalibGroup::kFactory, 0}, body);
        for (int group = 0; group < 2; ++group) {
            for (int slot = 0; slot < layout::kCalibSlots; ++slot) {
                const layout::CalibFile file{
                    k.region, group ? layout::CalibGroup::kUser : layout::CalibGroup::kFactory, slot};
                std::uint32_t len = 0;
                std::printf("  %-9s %-7s %4d  ", k.name, group ? "User" : "Factory", slot);
                if (!fr.fileLength(file, len)) {
                    std::printf("query failed (%s)\n", std::strerror(fr.lastError()));
                    continue;
                }
                ++answered;
                const char* note = "";
                if (body && len == body) note = "  = file size";
                else if (body && len == body + 32) note = "  = file size + 32 (checksum tail)";
                std::printf("%5u (0x%04X)%s", len, len, note);
                if (!dir.empty() && len > 0) {
                    // Read what the table records, not what the layout expects: the
                    // two differ for a User copy exactly when a tail is or is not there.
                    std::vector<std::uint8_t> blob;
                    char name[64];
                    std::snprintf(name, sizeof(name), "%s_%c%d.bin", k.name, group ? 'u' : 'f', slot);
                    if (fr.read(file, 0, len, blob) && blob.size() == len && saveBlob(dir, name, blob)) {
                        std::printf("  -> %s fnv1a %08X", name, fnv1a(blob));
                    } else {
                        std::printf("  -> NOT SAVED (read %zu B: %s)", blob.size(),
                                    std::strerror(fr.lastError()));
                        ++unsaved;
                    }
                }
                std::printf("\n");
            }
        }
    }
    if (unsaved) std::printf("  %d recorded file(s) not saved -- the backup is incomplete\n", unsaved);
    return answered > 0 && unsaved == 0;
}

bool loadBlob(const std::string& path, std::vector<std::uint8_t>& out) {
    out.clear();
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return false;
    std::uint8_t buf[4096];
    std::size_t n;
    while ((n = std::fread(buf, 1, sizeof(buf), f)) > 0) out.insert(out.end(), buf, buf + n);
    std::fclose(f);
    return true;
}

struct FileWriteArgs {
    std::string kind, group, expected, next, serial;
    int  slot = -1;
    bool commit = false;
};

// Replace one calibration file on flash. PERSISTENT, and on a CND module the
// Factory files are not write-protected: take --fs-scan <dir> first and keep it.
//
// Aimed three ways at once, and refused unless all three agree: the file by
// kind/group/slot, the module by its USB serial, and the content -- the file
// must hold <expected.bin> right now. Without --commit every check runs and
// nothing is written.
bool fileWrite(const char* video_path, const FileWriteArgs& a) {
    using namespace cndcam::esp876;
    using R = layout::Region;
    R region;
    if (a.kind == "y_offset") region = R::kYOffset;
    else if (a.kind == "rectify") region = R::kRectifyTable;
    else if (a.kind == "zd") region = R::kZdTable;
    else if (a.kind == "log") region = R::kCalibration;
    else { std::printf("  kind must be y_offset, rectify, zd or log\n"); return false; }
    if ((a.group != "f" && a.group != "u") || a.slot < 0 || a.slot >= layout::kCalibSlots) {
        std::printf("  group must be f or u, slot 0..%d\n", layout::kCalibSlots - 1);
        return false;
    }
    const layout::CalibFile file{
        region, a.group == "u" ? layout::CalibGroup::kUser : layout::CalibGroup::kFactory, a.slot};

    const std::string serial = readUsbAttr(video_path, "serial");
    if (serial.empty() || serial != a.serial) {
        std::printf("  module serial %s, --serial %s: not the module named\n",
                    serial.empty() ? "?" : serial.c_str(), a.serial.c_str());
        return false;
    }
    std::vector<std::uint8_t> expected, next;
    if (!loadBlob(a.expected, expected) || !loadBlob(a.next, next)) {
        std::printf("  cannot read %s or %s\n", a.expected.c_str(), a.next.c_str());
        return false;
    }
    FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }
    std::uint32_t recorded = 0;
    if (!fr.fileLength(file, recorded)) {
        std::printf("  filesystem query failed (%s)\n", std::strerror(fr.lastError()));
        return false;
    }
    std::vector<std::uint8_t> now;
    const bool read_ok = recorded > 0 && fr.read(file, 0, recorded, now);
    int changed = 0;
    for (std::size_t i = 0; i < next.size() && i < now.size(); ++i) changed += next[i] != now[i];
    std::printf("  %s_%s%d  recorded %u B; expected %zu B fnv1a %08X; new %zu B fnv1a %08X\n",
                a.kind.c_str(), a.group.c_str(), a.slot, recorded, expected.size(), fnv1a(expected),
                next.size(), fnv1a(next));
    std::printf("  module now  %s; %d byte(s) would change\n",
                !read_ok ? "unreadable" : now == expected ? "== expected" : "!= expected", changed);
    if (!a.commit) {
        std::printf("  dry run: nothing written (add --commit)\n");
        return read_ok && now == expected && next.size() == recorded;
    }
    const auto r = fr.writeFile(file, expected, next);
    using W = FlashReader::WriteResult;
    const char* what = "?";
    switch (r) {
        case W::kOk:             what = "written, read back equal"; break;
        case W::kUnavailable:    what = "unavailable (layout module predates writes?)"; break;
        case W::kNotRecorded:    what = "refused: the module records no such file"; break;
        case W::kWrongSize:      what = "refused: size differs from the recorded length"; break;
        case W::kNotExpected:    what = "refused: the file does not hold <expected>"; break;
        case W::kTransferFailed: what = "TRANSFER FAILED mid-write: file state unknown, restore it"; break;
        case W::kVerifyFailed:   what = "WRITTEN BUT READS BACK DIFFERENT: restore it"; break;
    }
    std::printf("  %s\n", what);
    return r == W::kOk;
}

struct SlotWriteArgs {
    std::string group, expected_dir, new_dir;
    int slot = -1;
};

// Replace a slot's calibration files together -- all of them or none -- from
// two directories laid out as --fs-scan <dir> saves them (<kind>_<f|u><slot>.bin):
// <expected_dir> holds what the module holds now, normally that backup, and
// <new_dir> the files to write. A kind missing from <new_dir> is left alone.
// The same serial and --commit rules as --file-write.
bool slotWrite(const char* video_path, const SlotWriteArgs& a, const std::string& want_serial,
               bool commit) {
    using namespace cndcam::esp876;
    using R = layout::Region;
    if ((a.group != "f" && a.group != "u") || a.slot < 0 || a.slot >= layout::kCalibSlots) {
        std::printf("  group must be f or u, slot 0..%d\n", layout::kCalibSlots - 1);
        return false;
    }
    const std::string serial = readUsbAttr(video_path, "serial");
    if (serial.empty() || serial != want_serial) {
        std::printf("  module serial %s, --serial %s: not the module named\n",
                    serial.empty() ? "?" : serial.c_str(), want_serial.c_str());
        return false;
    }
    const auto group = a.group == "u" ? layout::CalibGroup::kUser : layout::CalibGroup::kFactory;
    // Tables the firmware loads first, the log the host reads last.
    const struct { const char* name; R region; } kinds[] = {
        {"rectify", R::kRectifyTable},
        {"zd", R::kZdTable},
        {"y_offset", R::kYOffset},
        {"log", R::kCalibration},
    };
    std::vector<FlashReader::FileWrite> writes;
    std::vector<std::string> names;
    for (const auto& k : kinds) {
        char name[64];
        std::snprintf(name, sizeof(name), "%s_%s%d.bin", k.name, a.group.c_str(), a.slot);
        FlashReader::FileWrite w;
        w.file = layout::CalibFile{k.region, group, a.slot};
        if (!loadBlob(a.new_dir + "/" + name, w.data)) continue;
        if (!loadBlob(a.expected_dir + "/" + name, w.expected)) {
            std::printf("  %s is in %s but not in %s\n", name, a.new_dir.c_str(),
                        a.expected_dir.c_str());
            return false;
        }
        int changed = 0;
        for (std::size_t i = 0; i < w.data.size() && i < w.expected.size(); ++i)
            changed += w.data[i] != w.expected[i];
        std::printf("  [%zu] %-16s %5zu B  %d byte(s) differ from expected\n", writes.size(),
                    name, w.data.size(), changed);
        writes.push_back(std::move(w));
        names.push_back(name);
    }
    if (writes.empty()) {
        std::printf("  no %s files for slot %d in %s\n", a.group.c_str(), a.slot, a.new_dir.c_str());
        return false;
    }
    FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }
    if (!commit) {
        // writeFiles() checks everything before it writes; without --commit,
        // run those checks one file at a time and stop there.
        bool ok = true;
        for (std::size_t i = 0; i < writes.size(); ++i) {
            std::uint32_t recorded = 0;
            std::vector<std::uint8_t> now;
            const bool got = fr.fileLength(writes[i].file, recorded) && recorded > 0 &&
                             fr.read(writes[i].file, 0, recorded, now);
            const bool good = got && now == writes[i].expected && writes[i].data.size() == recorded;
            std::printf("  [%zu] recorded %u B; module %s\n", i, recorded,
                        !got ? "unreadable" : now == writes[i].expected ? "== expected" : "!= expected");
            ok = ok && good;
        }
        std::printf("  dry run: nothing written (add --commit)%s\n", ok ? "" : "; would be REFUSED");
        return ok;
    }
    FlashReader::SetReport rep;
    const auto r = fr.writeFiles(writes, &rep);
    auto list = [&](const std::vector<int>& v) {
        std::string s;
        for (int i : v) s += (s.empty() ? "" : ", ") + names[static_cast<std::size_t>(i)];
        return s.empty() ? std::string("none") : s;
    };
    using S = FlashReader::SetResult;
    switch (r) {
        case S::kOk:
            std::printf("  written, every file read back equal (sent: %s)\n", list(rep.written).c_str());
            break;
        case S::kRefused:
            std::printf("  refused at %s (result %d); nothing written\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(),
                        static_cast<int>(rep.failed_result));
            break;
        case S::kRolledBack:
            std::printf("  %s failed (result %d); rolled back %s -- all read back as expected\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(),
                        static_cast<int>(rep.failed_result), list(rep.written).c_str());
            break;
        case S::kRollbackFailed:
            std::printf("  %s failed AND ROLLBACK FAILED for %s: restore from the backup now\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(),
                        list(rep.unrestored).c_str());
            break;
    }
    return r == S::kOk;
}

// A whole text file, or empty.
std::string loadText(const std::string& path) {
    std::vector<std::uint8_t> b;
    if (!loadBlob(path, b)) return {};
    return std::string(b.begin(), b.end());
}

// Write an eSPCalibrator run's tables to the slot they were made for.
//
// The run must have been made with b_write_buffer_to_flash: false -- its
// run_summary.json says no write was attempted -- and have passed its QC: the
// tool writes the module itself even when QC fails, and a run that wrote it has
// nothing left for this to do. The slot comes from the files' names
// (write_fileio_buffer_<kind>_<slot>.bin). Before anything is written, that
// slot's current files are saved under <backup>/ the way --fs-scan saves them;
// they are what writeFiles() checks the module against and what restores it:
//   --slot-write f <slot> <run tables> <backup dir>
// Without --commit, every check runs and nothing is written.
bool espcalWrite(const char* video_path, const std::string& run_arg, const std::string& backup_root,
                 const std::string& want_serial, bool commit) {
    namespace fs = std::filesystem;
    using namespace cndcam::esp876;
    using R = layout::Region;
    fs::path run(run_arg);
    if (fs::is_directory(run / "stereo_0")) run /= "stereo_0";
    const fs::path top = run.filename() == "stereo_0" ? run.parent_path() : run;
    if (!fs::is_directory(run)) {
        std::printf("  no such run directory: %s\n", run_arg.c_str());
        return false;
    }

    // The run's own record of itself.
    const std::string summary = loadText((top / "run_summary.json").string());
    const std::string oplog = loadText((top / "operation.log").string());
    const bool completed = std::regex_search(summary, std::regex("\"status\"\\s*:\\s*\"completed\""));
    const bool no_write = std::regex_search(summary, std::regex("\"write_attempts\"\\s*:\\s*0\\b"));
    const bool qc_pass = oplog.find("QC PASS") != std::string::npos;
    std::smatch m;
    const std::string run_serial =
        std::regex_search(summary, m, std::regex("\"device_serial\"\\s*:\\s*\"([^\"]*)\"")) ? m[1].str() : "";
    std::printf("  run %s: %s, %s, %s\n", top.filename().c_str(),
                summary.empty() ? "no run_summary.json" : completed ? "completed" : "NOT completed",
                no_write ? "no flash write attempted" : "the tool WROTE (or tried to write) flash",
                qc_pass ? "QC PASS" : "no QC PASS");
    if (!completed || !no_write || !qc_pass) {
        std::printf("  refused: only a completed, QC-passed run made with b_write_buffer_to_flash: false\n");
        return false;
    }

    const struct { const char* tool; const char* ours; R region; } kinds[] = {
        {"rectify", "rectify", R::kRectifyTable},
        {"zdtable", "zd", R::kZdTable},
        {"xyoffset", "y_offset", R::kYOffset},
        {"log", "log", R::kCalibration},
    };
    int slot = -1;
    std::vector<FlashReader::FileWrite> writes;
    std::vector<std::string> names;
    for (const auto& k : kinds) {
        for (int n = 0; n < layout::kCalibSlots; ++n) {
            const fs::path f = run / ("write_fileio_buffer_" + std::string(k.tool) + "_" +
                                      std::to_string(n) + ".bin");
            if (!fs::exists(f)) continue;
            if (slot >= 0 && slot != n) {
                std::printf("  refused: the run's tables name slots %d and %d\n", slot, n);
                return false;
            }
            slot = n;
            FlashReader::FileWrite w;
            w.file = layout::CalibFile{k.region, layout::CalibGroup::kFactory, n};
            if (!loadBlob(f.string(), w.data)) return false;
            writes.push_back(std::move(w));
            names.push_back(std::string(k.ours) + "_f" + std::to_string(n) + ".bin");
        }
    }
    if (writes.empty()) {
        std::printf("  no write_fileio_buffer_*_<slot>.bin in %s\n", run.c_str());
        return false;
    }

    // Three serials must agree: the module connected, the one named, and the one
    // the run calibrated. A calibration is one module's; another's would load.
    const std::string serial = readUsbAttr(video_path, "serial");
    if (serial.empty() || serial != want_serial || run_serial != serial) {
        std::printf("  module serial %s, --serial %s, run made on %s: they must all agree\n",
                    serial.empty() ? "?" : serial.c_str(), want_serial.c_str(),
                    run_serial.empty() ? "?" : run_serial.c_str());
        return false;
    }
    FlashReader fr;
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }

    // The slot as it is now: the expected bytes, and the backup.
    bool ok = true;
    for (std::size_t i = 0; i < writes.size(); ++i) {
        std::uint32_t recorded = 0;
        const bool got = fr.fileLength(writes[i].file, recorded) && recorded > 0 &&
                         fr.read(writes[i].file, 0, recorded, writes[i].expected);
        int changed = 0;
        for (std::size_t b = 0; b < writes[i].data.size() && b < writes[i].expected.size(); ++b)
            changed += writes[i].data[b] != writes[i].expected[b];
        std::printf("  [%zu] %-14s new %5zu B, module records %5u B; %s\n", i, names[i].c_str(),
                    writes[i].data.size(), recorded,
                    !got ? "UNREADABLE" : writes[i].data.size() != recorded ? "SIZE DIFFERS"
                         : (std::to_string(changed) + " byte(s) would change").c_str());
        ok = ok && got && writes[i].data.size() == recorded;
    }
    if (!ok) { std::printf("  refused: the slot cannot be read or does not match the run\n"); return false; }
    if (!commit) {
        std::printf("  dry run: nothing written (add --commit and --backup <dir>)\n");
        return true;
    }
    if (backup_root.empty()) { std::printf("  refused: --commit needs --backup <dir>\n"); return false; }

    char stamp[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
    const fs::path bdir = fs::path(backup_root) / (std::string(stamp) + "_slot" + std::to_string(slot) +
                                                   "_before_" + top.filename().string());
    std::error_code ec;
    fs::create_directories(bdir, ec);
    for (std::size_t i = 0; i < writes.size(); ++i) {
        if (!saveBlob(bdir.string(), names[i], writes[i].expected)) {
            std::printf("  refused: cannot save the backup to %s\n", bdir.c_str());
            return false;
        }
    }
    std::printf("  backup  %s\n", bdir.c_str());

    FlashReader::SetReport rep;
    const auto r = fr.writeFiles(writes, &rep);
    using S = FlashReader::SetResult;
    switch (r) {
        case S::kOk:
            std::printf("  written, every file read back equal (slot %d)\n", slot);
            break;
        case S::kRefused:
            std::printf("  refused at %s (result %d); nothing written\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(),
                        static_cast<int>(rep.failed_result));
            break;
        case S::kRolledBack:
            std::printf("  %s failed (result %d); rolled back -- the slot is as it was\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(),
                        static_cast<int>(rep.failed_result));
            break;
        case S::kRollbackFailed:
            std::printf("  %s failed AND ROLLBACK FAILED -- restore now:\n"
                        "    --slot-write f %d %s %s --serial %s --commit\n",
                        names[static_cast<std::size_t>(rep.failed_index)].c_str(), slot,
                        run.c_str(), bdir.c_str(), want_serial.c_str());
            break;
    }
    return r == S::kOk;
}

struct ThermalArgs {
    bool info = false;
    bool write = false;
    bool erase = false;
    bool has_slot = false;
    int slot = 0;
    double slope1 = 0.0;
    bool has_slope2 = false;
    double slope2 = 0.0;
    double dd_static = 0.0;
    bool has_t_cal = false;
    double t_cal = 0.0;
    bool has_t_knee = false;
    double t_knee = 0.0;
    bool has_t_mid = false;
    double t_mid = 0.0;
    bool has_t_upper = false;
    double t_upper = 0.0;
    bool has_alpha_f = false;
    double alpha_f = 0.0;
};

bool readThermalLogSlot(const char* video_path,
                        int slot,
                        cndcam::esp876::FlashReader& fr,
                        std::vector<std::uint8_t>& out_blob,
                        bool quiet_absent = false) {
    using namespace cndcam::esp876;
    if (slot < 0 || slot >= layout::kCalibSlots) {
        std::printf("  invalid calibration slot %d (expected 0..%d)\n",
                    slot, layout::kCalibSlots - 1);
        return false;
    }
    if (!fr.open(video_path)) {
        std::printf("  open(%s) failed: %s\n", video_path, std::strerror(fr.lastError()));
        return false;
    }
    const layout::CalibFile log_fn{layout::Region::kCalibration, layout::CalibGroup::kFactory, slot};
    std::uint32_t recorded = 0;
    if (!fr.fileLength(log_fn, recorded) || recorded == 0) {
        if (!quiet_absent) {
            std::printf("  log_f%d unavailable on this module (%s)\n", slot, std::strerror(fr.lastError()));
        }
        return false;
    }
    if (!fr.read(log_fn, 0, recorded, out_blob) || out_blob.size() != recorded) {
        if (!quiet_absent) {
            std::printf("  log_f%d read failed (%s)\n", slot, std::strerror(fr.lastError()));
        }
        return false;
    }
    return true;
}

bool printThermalSlotInfo(int slot, const std::vector<std::uint8_t>& blob) {
    using namespace cndcam::esp876;
    std::printf("  slot          %d (log_f%d %zu B, thermal offset %u..%u)\n",
                slot, slot, blob.size(), kFlashThermalRecordOffset,
                static_cast<unsigned>(kFlashThermalRecordOffset + kFlashThermalRecordSize));

    auto cfg = cndcam::getThermalHardwareProfileSpec(
                   cndcam::ThermalHardwareProfile::CND100_Cased).defaults;
    if (blob.size() < kFlashThermalRecordOffset + kFlashThermalRecordSize) {
        std::printf("  record        unavailable (log_f%d too small)\n", slot);
        return false;
    }
    const std::uint8_t* tail = blob.data() + kFlashThermalRecordOffset;
    const std::size_t avail = std::min<std::size_t>(
        kFlashThermalRecordMaxSize, blob.size() - kFlashThermalRecordOffset);
    if (decodeThermalFlashRecord(tail, avail, cfg)) {
        const std::uint16_t ver = detail::getLe16(tail + 8);
        std::printf("  record        PRESENT (magic CNDTHRM1 v%u)\n", ver);
        std::printf("  enabled       %s\n", cfg.enabled ? "yes" : "no");
        std::printf("  t_cal_c       %.4f\n", cfg.t_cal_c);
        std::printf("  t_knee_c      %.4f (P1)\n", cfg.t_knee_c);
        if (hasSecondThermalSegment(cfg)) {
            std::printf("  t_mid_c       %.4f (Pmid)\n", cfg.t_mid_c);
        }
        std::printf("  t_upper_c     %.4f (P2)\n", cfg.t_upper_c);
        std::printf("  alpha_f_per_c %.6e\n", cfg.alpha_f_per_c);
        std::printf("  dd_slope1     %.6f px/C\n", cfg.dd_slope1_px_per_c);
        if (hasSecondThermalSegment(cfg)) {
            std::printf("  dd_slope2     %.6f px/C\n", cfg.dd_slope2_px_per_c);
        }
        std::printf("  dd_static     %.6f px (at 1280)\n", cfg.dd_static_1280_px);
    } else if (std::memcmp(tail, kFlashThermalMagic, sizeof(kFlashThermalMagic)) == 0) {
        const std::uint16_t ver = detail::getLe16(tail + 8);
        if (ver != kFlashThermalVersion && ver != kFlashThermalVersion2) {
            std::printf("  record        INVALID (CNDTHRM1 unsupported version %u)\n", ver);
        } else {
            std::printf("  record        INVALID (CNDTHRM1 v%u failed CRC or validation)\n", ver);
        }
    } else if (detail::isErasedOrBlank(tail, kFlashThermalRecordSize)) {
        std::printf("  record        NOT SET (tail bytes blank; fallback/disabled)\n");
    } else {
        std::printf("  record        NON-BLANK UNKNOWN DATA at %u..%u (refusing overwrite)\n",
                    kFlashThermalRecordOffset,
                    static_cast<unsigned>(kFlashThermalRecordOffset + kFlashThermalRecordSize));
    }
    return true;
}

bool thermalInfo(const char* video_path, const ThermalArgs& a) {
    using namespace cndcam::esp876;
    const std::string serial = readUsbAttr(video_path, "serial");
    std::printf("  serial        %s\n", serial.empty() ? "?" : serial.c_str());

    if (a.has_slot) {
        FlashReader fr;
        std::vector<std::uint8_t> blob;
        if (!readThermalLogSlot(video_path, a.slot, fr, blob)) return false;
        return printThermalSlotInfo(a.slot, blob);
    }

    bool any_ok = false;
    for (int slot = 0; slot < layout::kCalibSlots; ++slot) {
        FlashReader fr;
        std::vector<std::uint8_t> blob;
        if (!readThermalLogSlot(video_path, slot, fr, blob, /*quiet_absent=*/slot > 0)) {
            if (slot == 0) return false;
            continue;
        }
        if (slot > 0) std::printf("\n");
        any_ok = printThermalSlotInfo(slot, blob) || any_ok;
    }
    return any_ok;
}

bool buildThermalWriteConfig(const ThermalArgs& a,
                             const std::vector<std::uint8_t>& orig,
                             cndcam::ThermalDepthConfig& out_cfg,
                             std::string& why) {
    using namespace cndcam::esp876;
    out_cfg = cndcam::getThermalHardwareProfileSpec(
                  cndcam::ThermalHardwareProfile::CND100_Cased).defaults;
    if (orig.size() >= kFlashThermalRecordOffset + kFlashThermalRecordSize) {
        const std::size_t avail = std::min<std::size_t>(
            kFlashThermalRecordMaxSize, orig.size() - kFlashThermalRecordOffset);
        decodeThermalFlashRecord(orig.data() + kFlashThermalRecordOffset, avail, out_cfg);
    }
    if (!a.has_t_knee || !a.has_t_upper) {
        why = "--thermal-write requires --t-knee <C> and --t-upper <C>";
        return false;
    }
    if (a.has_t_cal) out_cfg.t_cal_c = a.t_cal;
    out_cfg.t_knee_c = a.t_knee;
    out_cfg.t_upper_c = a.t_upper;
    if (a.has_t_mid) out_cfg.t_mid_c = a.t_mid;
    else out_cfg.t_mid_c = 0.0;
    if (a.has_alpha_f) out_cfg.alpha_f_per_c = a.alpha_f;

    out_cfg.dd_slope1_px_per_c = a.slope1;
    out_cfg.dd_slope2_px_per_c = a.has_slope2 ? a.slope2 : 0.0;
    out_cfg.dd_static_1280_px = a.dd_static;
    if (!std::isfinite(out_cfg.t_knee_c) || !std::isfinite(out_cfg.t_upper_c) ||
        out_cfg.t_upper_c <= out_cfg.t_knee_c) {
        why = "--t-upper must be greater than --t-knee";
        return false;
    }
    if (a.has_t_mid && (!std::isfinite(out_cfg.t_mid_c) ||
                        out_cfg.t_mid_c <= out_cfg.t_knee_c ||
                        out_cfg.t_mid_c >= out_cfg.t_upper_c)) {
        why = "--t-mid must lie strictly inside (--t-knee, --t-upper)";
        return false;
    }
    out_cfg.enabled = true;
    return true;
}

bool thermalWriteOrErase(const char* video_path,
                         const ThermalArgs& a,
                         const std::string& backup_root,
                         const std::string& want_serial,
                         bool commit) {
    using namespace cndcam::esp876;
    const int slot = a.has_slot ? a.slot : 0;
    const std::string log_name = "log_f" + std::to_string(slot);
    const std::string log_file_name = log_name + ".bin";
    const std::string serial = readUsbAttr(video_path, "serial");
    if (serial.empty() || serial != want_serial) {
        std::printf("  module serial %s, --serial %s: not the module named\n",
                    serial.empty() ? "?" : serial.c_str(), want_serial.c_str());
        return false;
    }

    FlashReader fr;
    std::vector<std::uint8_t> orig;
    if (!readThermalLogSlot(video_path, slot, fr, orig)) return false;

    std::vector<std::uint8_t> next = orig;
    std::string why;
    cndcam::ThermalDepthConfig cfg{};
    if (a.erase) {
        if (!eraseThermalRecordFromLog(next, &why)) {
            std::printf("  refused: %s\n", why.c_str());
            return false;
        }
        std::printf("  action        erase CNDTHRM1 record at %s+%u (slot %d)\n",
                    log_name.c_str(), kFlashThermalRecordOffset, slot);
    } else {
        if (!buildThermalWriteConfig(a, orig, cfg, why) ||
            !patchLogWithThermalRecord(next, cfg, &why)) {
            std::printf("  refused: %s\n", why.c_str());
            return false;
        }
        std::printf("  action        write CNDTHRM1 v%u to %s (slot %d: %s)\n",
                    hasSecondThermalSegment(cfg) ? kFlashThermalVersion2 : kFlashThermalVersion,
                    log_name.c_str(), slot, formatThermalConfigSummary(&cfg).c_str());
    }

    int changed = 0;
    for (std::size_t i = 0; i < next.size(); ++i) changed += (next[i] != orig[i]);
    std::printf("  %-13s %zu B, %d byte(s) would change (fnv1a %08X -> %08X)\n",
                log_name.c_str(), orig.size(), changed, fnv1a(orig), fnv1a(next));

    if (!commit) {
        std::printf("  dry run: nothing written (add --commit)\n");
        return true;
    }
    if (backup_root.empty()) {
        std::printf("  refused: --backup <dir> is required with --commit\n");
        return false;
    }

    std::string created_backup_dir;
    std::string iso_stamp;
    {
        char ibuf[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(ibuf, sizeof(ibuf), "%Y-%m-%d %H:%M:%S", std::localtime(&now));
        iso_stamp = ibuf;
    }
    const cndcam::ThermalDepthConfig* after_ptr = a.erase ? nullptr : &cfg;

    if (!backup_root.empty()) {
        namespace fs = std::filesystem;
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::strftime(stamp, sizeof(stamp), "%Y%m%d_%H%M%S", std::localtime(&now));
        fs::path bdir = fs::path(backup_root) / (std::string(stamp) + "_thermal_before_" + serial);
        std::error_code ec;
        for (int suffix = 1; fs::exists(bdir, ec); ++suffix) {
            bdir = fs::path(backup_root) /
                   (std::string(stamp) + "_" + std::to_string(suffix) + "_thermal_before_" + serial);
        }
        fs::create_directories(bdir, ec);
        if (!saveBlob(bdir.string(), log_file_name, orig)) {
            std::printf("  refused: cannot save backup to %s\n", bdir.c_str());
            return false;
        }
        {
            std::ofstream meta(bdir / "thermal_backup.txt");
            if (meta.good()) {
                meta << "timestamp=" << stamp << "\n"
                     << "tool=cndcam_esp876_xu_probe\n"
                     << "serial=" << serial << "\n"
                     << "slot=" << slot << "\n"
                     << "before=" << describeThermalLogTail(orig) << "\n"
                     << "after=" << formatThermalConfigSummary(after_ptr) << "\n";
            }
        }
        created_backup_dir = bdir.string();
        std::printf("  backup        %s/%s\n", bdir.c_str(), log_file_name.c_str());
    }

    const layout::CalibFile log_fn{layout::Region::kCalibration, layout::CalibGroup::kFactory, slot};
    const auto r = fr.writeFile(log_fn, orig, next);
    using W = FlashReader::WriteResult;
    if (r == W::kOk) {
        if (!backup_root.empty()) {
            std::ofstream hist(std::filesystem::path(backup_root) / "thermal_history.log", std::ios::app);
            if (hist.good()) {
                hist << iso_stamp << " | tool=cndcam_esp876_xu_probe | serial=" << serial
                     << " | slot=" << slot
                     << " | before={" << describeThermalLogTail(orig) << "}"
                     << " | after={" << formatThermalConfigSummary(after_ptr) << "}"
                     << " | backup=" << created_backup_dir << "\n";
            }
        }
        std::printf("  written, %s read back equal\n", log_name.c_str());
        return true;
    }
    std::printf("  write failed (result %d)\n", static_cast<int>(r));
    return false;
}

}  // namespace

int main(int argc, char** argv) {
    std::string dev;
    bool stream = false, z14 = false;
    int set_pp = 0;   // >0 enable, <0 disable, 0 leave alone
    int depth_mode = 2;                 // Video_Mode_Z14 for the rectified two-node modes
    int width = 1280, height = 720, fps = 30;
    std::string depth_dev;   // empty: the depth pin of the same module, found below
    std::string flash_dir;
    std::string scan_dir;
    bool calib_scan = false, scan_user = false, fs_scan = false;
    std::string fs_dir;
    bool recover = false;
    long sram_addr = -1, sram_len = 0;
    std::vector<std::uint8_t> sram_write;
    FileWriteArgs fw_args;
    bool file_write = false;
    SlotWriteArgs sw_args;
    bool slot_write = false;
    std::string espcal_run, backup_root;
    ThermalArgs thermal_args;
    for (int i = 1; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "--dev" && i + 1 < argc) dev = argv[++i];
        else if (a == "--flash-dump" && i + 1 < argc) flash_dir = argv[++i];
        else if (a == "--calib-scan") {
            calib_scan = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') scan_dir = argv[++i];
        }
        else if (a == "--calib-scan-user") scan_user = true;
        else if (a == "--fs-scan") {
            fs_scan = true;
            if (i + 1 < argc && argv[i + 1][0] != '-') fs_dir = argv[++i];
        }
        else if (a == "--file-write" && i + 5 < argc) {
            file_write = true;
            fw_args.kind = argv[++i];
            fw_args.group = argv[++i];
            fw_args.slot = std::atoi(argv[++i]);
            fw_args.expected = argv[++i];
            fw_args.next = argv[++i];
        }
        else if (a == "--slot-write" && i + 4 < argc) {
            slot_write = true;
            sw_args.group = argv[++i];
            sw_args.slot = std::atoi(argv[++i]);
            sw_args.expected_dir = argv[++i];
            sw_args.new_dir = argv[++i];
        }
        else if (a == "--espcal-write" && i + 1 < argc) espcal_run = argv[++i];
        else if (a == "--thermal-info") thermal_args.info = true;
        else if (a == "--thermal-write" && i + 2 < argc) {
            thermal_args.write = true;
            thermal_args.slope1 = std::atof(argv[++i]);
            thermal_args.dd_static = std::atof(argv[++i]);
        }
        else if (a == "--thermal-erase") thermal_args.erase = true;
        else if (a == "--slot" && i + 1 < argc) {
            thermal_args.has_slot = true;
            thermal_args.slot = std::atoi(argv[++i]);
        }
        else if (a == "--t-cal" && i + 1 < argc) {
            thermal_args.has_t_cal = true;
            thermal_args.t_cal = std::atof(argv[++i]);
        }
        else if (a == "--t-knee" && i + 1 < argc) {
            thermal_args.has_t_knee = true;
            thermal_args.t_knee = std::atof(argv[++i]);
        }
        else if (a == "--t-mid" && i + 1 < argc) {
            thermal_args.has_t_mid = true;
            thermal_args.t_mid = std::atof(argv[++i]);
        }
        else if (a == "--t-upper" && i + 1 < argc) {
            thermal_args.has_t_upper = true;
            thermal_args.t_upper = std::atof(argv[++i]);
        }
        else if (a == "--slope2" && i + 1 < argc) {
            thermal_args.has_slope2 = true;
            thermal_args.slope2 = std::atof(argv[++i]);
        }
        else if (a == "--alpha-f" && i + 1 < argc) {
            thermal_args.has_alpha_f = true;
            thermal_args.alpha_f = std::atof(argv[++i]);
        }
        else if (a == "--backup" && i + 1 < argc) backup_root = argv[++i];
        else if (a == "--serial" && i + 1 < argc) fw_args.serial = argv[++i];
        else if (a == "--commit") fw_args.commit = true;
        else if (a == "--recover-xu") recover = true;
        else if (a == "--stream") stream = true;
        else if (a == "--set-post-process") set_pp = 1;
        else if (a == "--no-post-process") set_pp = -1;
        else if (a == "--z14") z14 = true;
        else if (a == "--depth-mode" && i + 1 < argc) depth_mode = std::atoi(argv[++i]);
        else if (a == "--size" && i + 2 < argc) { width = std::atoi(argv[++i]); height = std::atoi(argv[++i]); }
        else if (a == "--fps" && i + 1 < argc) fps = std::atoi(argv[++i]);
        else if (a == "--depth-dev" && i + 1 < argc) depth_dev = argv[++i];
        else if (a == "--sram-read" && i + 2 < argc) {
            sram_addr = std::strtol(argv[++i], nullptr, 0);
            sram_len = std::strtol(argv[++i], nullptr, 0);
        } else if (a == "--sram-write" && i + 2 < argc) {
            sram_addr = std::strtol(argv[++i], nullptr, 0);
            const std::string hex = argv[++i];
            for (std::size_t k = 0; k + 1 < hex.size(); k += 2)
                sram_write.push_back(static_cast<std::uint8_t>(std::strtoul(hex.substr(k, 2).c_str(), nullptr, 16)));
            if (sram_write.empty() || hex.size() % 2) { std::printf("--sram-write wants hex bytes, e.g. 0a1b\n"); return 2; }
        }
        else if (a == "--help") {
            std::printf("usage: %s [--dev /dev/videoN] [--stream] [--set-post-process]\n"
                        "       [--flash-dump <dir>] [--calib-scan [dir]]\n"
                        "       [--z14 [--depth-mode N] [--depth-dev /dev/videoN]\n"
                        "              [--size W H] [--fps N]]\n"
                        "\n"
                        "  --flash-dump <dir>  save each readable flash region to <dir> (read-only;\n"
                        "                      take this before any module is ever written to)\n"
                        "  --calib-scan [dir]  list the calibration slots the module holds and the\n"
                        "                      output size each describes; save them to [dir]\n"
                        "  --calib-scan-user   also read the User copy of slot 0\n"
                        "  --fs-scan [dir]     list the length the module's filesystem table records\n"
                        "                      for every calibration File ID, Factory and User; save\n"
                        "                      every recorded file to [dir] (the complete backup)\n"
                        "  --file-write <kind> <f|u> <slot> <expected.bin> <new.bin> --serial <S>\n"
                        "              [--commit]  replace one calibration file ON FLASH (kind y_offset,\n"
                        "                      rectify, zd, log); only if module S's file holds\n"
                        "                      <expected.bin> now; read back after. Without --commit,\n"
                        "                      checks only. Factory files are not protected: back up\n"
                        "                      with --fs-scan <dir> first\n"
                        "  --slot-write <f|u> <slot> <expected_dir> <new_dir> --serial <S> [--commit]\n"
                        "                      replace a slot's files together, all or none, from\n"
                        "                      directories laid out as --fs-scan saves them; on a\n"
                        "                      failure every file touched is written back to\n"
                        "                      <expected_dir>'s copy\n"
                        "  --espcal-write <run dir> --serial <S> [--backup <dir> --commit]\n"
                        "                      write an eSPCalibrator run's tables to their slot: only a\n"
                        "                      completed, QC-passed run made with b_write_buffer_to_flash:\n"
                        "                      false; the slot's current files are saved to <dir> first\n"
                        "  --thermal-info [--slot N]  read Factory log_f<N>+3840 (all slots when --slot omitted)\n"
                        "  --thermal-write <slope1> <dd_static> --t-knee C --t-upper C [--t-mid C --slope2 S2 --t-cal C --alpha-f F]\n"
                        "                      [--slot N] --serial <S> [--backup <dir> --commit]\n"
                        "                      write per-unit CNDTHRM1 v1 (or v2 with --t-mid/--slope2) thermal parameters to log_f<N>+3840 (default slot 0)\n"
                        "  --thermal-erase [--slot N] --serial <S> [--backup <dir> --commit]\n"
                        "                      erase the CNDTHRM1 record at log_f<N>+3840 back to zeros (default slot 0)\n"
                        "  --depth-dev <node>  the depth pin for --z14; found from the control node's\n"
                        "                      module when omitted\n"
                        "  --recover-xu        rebind uvcvideo first, clearing a stale Extension Unit\n"
                        "                      length (flash reads failing with ENOBUFS); needs root\n"
                        "  --sram-read <addr> <len>   dump firmware SRAM (read-only)\n"
                        "  --sram-write <addr> <hex>  write firmware SRAM, e.g. 0xdb98 0a1b; volatile,\n"
                        "                      but an address whose meaning is unknown can hang the\n"
                        "                      module until it is re-plugged\n",
                        argv[0]);
            return 0;
        } else { std::printf("unknown option: %s\n", a.c_str()); return 2; }
    }

    if (thermal_args.has_slot &&
        (thermal_args.slot < 0 || thermal_args.slot >= cndcam::esp876::layout::kCalibSlots)) {
        std::printf("--slot must be in 0..%d\n", cndcam::esp876::layout::kCalibSlots - 1);
        return 2;
    }
    if (thermal_args.write && (!thermal_args.has_t_knee || !thermal_args.has_t_upper)) {
        std::printf("--thermal-write requires --t-knee <C> and --t-upper <C> (see --help)\n");
        return 2;
    }

    std::printf("=======================================================\n"
                " eSP876 Extension Unit probe\n"
                "=======================================================\n");
    if (dev.empty()) {
        dev = findControlNode();
        if (dev.empty()) { std::printf("no video node answers Extension Unit queries\n"); return 1; }
        std::printf("control node  %s (auto-detected; other nodes return ENOTTY)\n", dev.c_str());
    }

    // Which enumeration this is. The module re-enumerates often -- four times in
    // a few minutes while nothing but registers were being read -- and its
    // registers are volatile, so a value read under device number N says nothing
    // about what another run saw under N+1. Comparing readings across runs is
    // only meaningful when this line matches; several hours were lost today to
    // readings that looked like a state machine and were re-enumerations.
    {
        const std::string bus = cndcam::esp876::readUsbAttr(dev, "busnum");
        const std::string num = cndcam::esp876::readUsbAttr(dev, "devnum");
        const std::string ser = cndcam::esp876::readUsbAttr(dev, "serial");
        if (!bus.empty() || !num.empty())
            std::printf("usb           bus %s device %s  serial %s\n",
                        bus.empty() ? "?" : bus.c_str(), num.empty() ? "?" : num.c_str(),
                        ser.empty() ? "?" : ser.c_str());
    }

    // Before anything opens the device: a rebind needs it free, and it is what
    // clears a selector length an earlier program latched -- the state in which
    // every flash read fails with ENOBUFS until the module is re-plugged.
    if (recover) {
        std::printf("\n=== rebind uvcvideo (%s) ===\n",
                    cndcam::esp876::usbInterfaceOf(dev).c_str());
        std::string after, error;
        if (!cndcam::esp876::rebindUvc(dev, after, error)) {
            std::printf("  failed: %s\n", error.c_str());
            return 1;
        }
        std::printf("  rebound; control node %s%s\n", after.c_str(),
                    after == dev ? "" : " (renumbered)");
        dev = after;
    }

    XuDevice xu;
    if (!xu.open(dev)) {
        std::printf("open(%s) failed: %s\n", dev.c_str(), std::strerror(xu.lastError()));
        return 1;
    }

    // Dump before anything else touches the Extension Unit. The flash data
    // selector's length is set by the pending command, and the driver validates
    // a transfer against the length it learned the first time that selector was
    // queried -- so the dump has to be the first thing that queries it, with a
    // command already pending. Enumerating selectors first is enough to make
    // every chunk fail with ENOBUFS.
    if (!flash_dir.empty()) {
        std::printf("\n=== flash dump (read-only) -> %s ===\n", flash_dir.c_str());
        if (!dumpFlash(dev.c_str(), flash_dir)) return 1;
    }
    if (calib_scan) {
        std::printf("\n=== calibration slots (read-only)%s%s ===\n",
                    scan_dir.empty() ? "" : " -> ", scan_dir.c_str());
        if (!calibScan(dev.c_str(), scan_dir, scan_user)) return 1;
    }
    if (fs_scan) {
        std::printf("\n=== filesystem table (read-only)%s%s ===\n",
                    fs_dir.empty() ? "" : " -> ", fs_dir.c_str());
        if (!fsScan(dev.c_str(), fs_dir)) return 1;
    }
    if (file_write) {
        std::printf("\n=== calibration file write%s ===\n", fw_args.commit ? " (FLASH)" : " (dry run)");
        if (!fileWrite(dev.c_str(), fw_args)) return 1;
    }
    if (!espcal_run.empty()) {
        std::printf("\n=== eSPCalibrator run write%s ===\n", fw_args.commit ? " (FLASH)" : " (dry run)");
        if (!espcalWrite(dev.c_str(), espcal_run, backup_root, fw_args.serial, fw_args.commit)) return 1;
    }
    if (slot_write) {
        std::printf("\n=== calibration slot write%s ===\n", fw_args.commit ? " (FLASH)" : " (dry run)");
        if (!slotWrite(dev.c_str(), sw_args, fw_args.serial, fw_args.commit)) return 1;
    }
    if (thermal_args.info) {
        std::printf("\n=== thermal flash record ===\n");
        if (!thermalInfo(dev.c_str(), thermal_args)) return 1;
    }
    if (thermal_args.write || thermal_args.erase) {
        std::printf("\n=== thermal flash %s%s ===\n",
                    thermal_args.erase ? "erase" : "write",
                    fw_args.commit ? " (FLASH)" : " (dry run)");
        if (!thermalWriteOrErase(dev.c_str(), thermal_args, backup_root,
                                 fw_args.serial, fw_args.commit)) return 1;
    }

    {
        namespace L = cndcam::esp876::layout;
        cndcam::esp876::FlashReader fr;
        std::vector<std::uint8_t> block;
        int index = -1;
        std::string fw = "(not readable)";
        if (L::deviceStringIndex(L::DeviceString::kFirmwareVersion, index) && fr.open(dev) &&
            fr.read(L::Region::kDeviceStrings, block)) {
            const auto strings = cndcam::esp876::decodeDeviceStrings(block);
            if (index >= 0 && static_cast<std::size_t>(index) < strings.size()) fw = strings[index];
        }
        std::printf("firmware      %s\n", fw.c_str());
    }
    if (sram_addr >= 0) {
        if (!sram_write.empty()) {
            std::printf("\n=== firmware SRAM write 0x%04lX, %zu bytes ===\n", sram_addr, sram_write.size());
            cndcam::esp876::FlashReader fr;
            if (!fr.open(dev) || !fr.writeSram(static_cast<std::uint16_t>(sram_addr), sram_write)) {
                std::printf("  failed\n");
                return 1;
            }
            sram_len = static_cast<long>(sram_write.size());   // read it back below
        }
        std::printf("\n=== firmware SRAM 0x%04lX, %ld bytes ===\n", sram_addr, sram_len);
        std::vector<std::uint8_t> b;
        cndcam::esp876::FlashReader fr;
        if (!fr.open(dev) || !fr.readSram(static_cast<std::uint16_t>(sram_addr),
                                          static_cast<std::uint32_t>(sram_len), b)) {
            std::printf("  failed\n");
            return 1;
        }
        for (std::size_t k = 0; k < b.size(); ++k)
            std::printf("%s%02x", k % 16 ? " " : (k ? "\n  " : "  "), b[k]);
        std::printf("\n");
    }

    XuInfo info;
    xu.probe(info);
    printProbe(info);

    std::printf("\n=== registers ===\n");
    struct { cndcam::esp876::layout::Register reg; const char* name; } regs[] = {
        {cndcam::esp876::layout::Register::kDepthFormat, "depth format"},
        {cndcam::esp876::layout::Register::kInterleave,  "interleave"},
        {cndcam::esp876::layout::Register::kCalibSelect, "calib group select"},
    };
    for (const auto& r : regs) {
        std::uint8_t v = 0;
        if (xu.readRegister(r.reg, v)) std::printf("  %-24s = 0x%02X (%u)\n", r.name, v, v);
        else std::printf("  %-24s read failed: %s\n", r.name, std::strerror(xu.lastError()));
    }
    std::uint8_t pp = 0;
    if (xu.readRegister(cndcam::esp876::layout::Register::kHwPostProcess, pp)) {
        std::printf("  %-24s = 0x%02X (%s)\n", "post-process", pp,
                    cndcam::esp876::layout::postProcessEnabled(pp) ? "on" : "off");
    }

    if (set_pp && !z14) {
        std::printf("\n=== hardware post-process ===\n");
        std::uint8_t readback = 0; bool precondition_held = false;
        if (xu.setPostProcess(set_pp > 0, readback, precondition_held))
            std::printf("  wrote %s; read back 0x%02X (%s)\n", set_pp > 0 ? "enable" : "disable",
                        readback,
                        cndcam::esp876::layout::postProcessEnabled(readback) ? "on" : "off");
        else
            std::printf("  failed: %s\n", std::strerror(xu.lastError()));
    }

    if (stream) {
        std::printf("\n=== streaming ===\n");
        streamOnce(dev.c_str(), xu);
    }

    if (z14) {
        std::printf("\n=== Z14 session (Phase 1-4) ===\n");
        // The depth pin of the module the control node belongs to, picked out
        // by its serial: node numbers move with every re-plug and rebind, so a
        // fixed default stops pointing at the depth pin the first time they do.
        if (depth_dev.empty()) {
            std::vector<std::string> nodes;
            if (!cndcam::esp876::findVideoNodes(cndcam::esp876::readUsbAttr(dev, "serial"), nodes) ||
                nodes.size() < 2) {
                std::printf("  no depth pin found for %s; pass --depth-dev\n", dev.c_str());
                return 1;
            }
            depth_dev = nodes[1];
            std::printf("  depth node    %s (auto-detected)\n", depth_dev.c_str());
        }
        if (!runZ14Session(xu, dev.c_str(), depth_dev.c_str(), width, height, fps,
                           static_cast<std::uint8_t>(depth_mode), set_pp))
            return 1;
    }

    return 0;
}
