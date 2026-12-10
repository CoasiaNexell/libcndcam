// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "esp876_flash.hpp"
#include "cndcam/detail/portable_crt.hpp"

#include <algorithm>

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

#include "esp876_uvc_win.hpp"

#if defined(__linux__)
#include <fcntl.h>
#include <linux/usb/video.h>
#include <linux/uvcvideo.h>
#include <sys/ioctl.h>
#include <time.h>
#include <unistd.h>
#endif

// A default a layout module's own definition replaces; see the defaults below.
#if defined(_MSC_VER)
#define CNDCAM_LAYOUT_WEAK
#else
#define CNDCAM_LAYOUT_WEAK __attribute__((weak))
#endif

namespace cndcam {
namespace esp876 {

namespace {

#if defined(__linux__) || defined(_WIN32)

// Extension Unit id, from the device's VC_EXTENSION_UNIT descriptor. Not a
// vendor secret -- it is in the descriptor any host can dump.
constexpr std::uint8_t kExtensionUnit = 4;

// Mutex acquisition is refused with a STALL, not a busy flag, so the retry is a
// short backoff. Kept distinct from the register path's busy-bit loop.
constexpr int kMutexRetries = 10;
constexpr long kMutexBackoffNs = 2 * 1000 * 1000;   // 2 ms

// Always true, so it can sit in a condition chain between two queries.
bool settle(int micros) {
#if defined(_WIN32)
    if (micros > 0) std::this_thread::sleep_for(std::chrono::microseconds(micros));
#else
    if (micros > 0) usleep(static_cast<useconds_t>(micros));
#endif
    return true;
}

void backoff() {
#if defined(_WIN32)
    std::this_thread::sleep_for(std::chrono::nanoseconds(kMutexBackoffNs));
#else
    struct timespec ts { 0, kMutexBackoffNs };
    nanosleep(&ts, nullptr);
#endif
}

#endif  // __linux__ || _WIN32

}  // namespace

// Defaults for layout functions added after the first archives were built.
//
// A layout module is a prebuilt archive per architecture, and each has to be
// rebuilt on its own machine, so for a while one of them is always older than
// the interface. Without these an older archive would stop the build at the
// link; with them it links and the newer capability reports itself unavailable,
// which is what the stale-archive warning in CMakeLists.txt promises. A layout
// module that does define them wins: a strong definition replaces a weak one.
// MSVC cannot use the GNU weak function attribute above. Its defaults are
// compiled only with CNDCAM_ESP876_LAYOUT_STUB; a private MSVC layout module
// must define every function in the current header.
#if !defined(_MSC_VER) || defined(CNDCAM_ESP876_LAYOUT_STUB)
namespace layout {
CNDCAM_LAYOUT_WEAK bool fileExtent(const CalibFile&, std::uint32_t&) { return false; }
CNDCAM_LAYOUT_WEAK bool buildFileRead(const CalibFile&, std::uint32_t, int, std::uint8_t,
                                         std::uint8_t*) {
    return false;
}
CNDCAM_LAYOUT_WEAK bool deviceStringIndex(DeviceString, int&) { return false; }
CNDCAM_LAYOUT_WEAK bool buildSramRead(std::uint16_t, int, std::uint8_t, std::uint8_t*) {
    return false;
}
CNDCAM_LAYOUT_WEAK bool buildSramWrite(std::uint16_t, int, std::uint8_t, std::uint8_t*) {
    return false;
}
CNDCAM_LAYOUT_WEAK int sramReadSettleMicros() { return 0; }
CNDCAM_LAYOUT_WEAK int fileLengthQuerySteps() { return 0; }
CNDCAM_LAYOUT_WEAK bool buildFileLengthQuery(int, const CalibFile&, std::uint8_t,
                                                std::uint8_t*) {
    return false;
}
CNDCAM_LAYOUT_WEAK bool decodeFileLength(const std::uint8_t*, int, std::uint32_t&) {
    return false;
}
CNDCAM_LAYOUT_WEAK bool buildFileWrite(const CalibFile&, std::uint32_t, int, std::uint8_t,
                                          std::uint8_t*) {
    return false;
}
CNDCAM_LAYOUT_WEAK bool buildFileWriteCommit(std::uint8_t, std::uint8_t*) { return false; }
}  // namespace layout
#endif

FlashReader::~FlashReader() { close(); }

bool FlashReader::isAvailable() { return layout::available(); }

bool FlashReader::open(const std::string& video_path) {
#if defined(__linux__)
    close();
    if (!layout::available()) {
        CNDCAM_LOG_WARN("FlashReader", "no layout module in this build; flash reads unavailable");
        return false;
    }
    fd_ = ::open(video_path.c_str(), O_RDWR);
    if (fd_ < 0) {
        last_errno_ = errno;
        return false;
    }
    path_ = video_path;
    return true;
#elif defined(_WIN32)
    close();
    if (!layout::available()) {
        CNDCAM_LOG_WARN("FlashReader", "no layout module in this build; flash reads unavailable");
        return false;
    }
    int err = 0;
    dev_ = win::acquireDevice(video_path, err);
    if (!dev_) {
        last_errno_ = err;
        return false;
    }
    path_ = video_path;
    return true;
#else
    (void)video_path;
    last_errno_ = ENOSYS;
    return false;
#endif
}

void FlashReader::close() {
#if defined(__linux__)
    if (fd_ >= 0) ::close(fd_);
#elif defined(_WIN32)
    dev_.reset();
#endif
    fd_ = -1;
    path_.clear();
    chunk_read_done_ = false;
}

bool FlashReader::query(std::uint8_t selector, std::uint8_t request, std::uint8_t* data,
                        int len) const {
    if (transport_) {
        const bool ok = transport_(selector, request, data, len);
        last_errno_ = ok ? 0 : EIO;
        return ok;
    }
#if defined(__linux__)
    if (fd_ < 0) {
        last_errno_ = EBADF;
        return false;
    }
    struct uvc_xu_control_query q;
    std::memset(&q, 0, sizeof(q));
    q.unit = kExtensionUnit;
    q.selector = selector;
    q.query = request;
    q.size = static_cast<__u16>(len);
    q.data = data;
    if (::ioctl(fd_, UVCIOC_CTRL_QUERY, &q) < 0) {
        last_errno_ = errno;
        return false;
    }
    last_errno_ = 0;
    return true;
#elif defined(_WIN32)
    if (!dev_) {
        last_errno_ = EBADF;
        return false;
    }
    int err = 0;
    const bool ok = win::xuQuery(*dev_, selector, request, data, len, err);
    last_errno_ = err;
    return ok;
#else
    (void)selector; (void)request; (void)data; (void)len;
    return false;
#endif
}

bool FlashReader::acquireMutex(std::uint8_t& token) const {
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    if (!layout::selectors(sel)) return false;
    for (int i = 0; i < kMutexRetries; ++i) {
        token = 0;
        if (query(sel.mutex, UVC_GET_CUR, &token, 1) && token != 0) return true;
        backoff();
    }
    last_errno_ = EBUSY;
    return false;
#else
    (void)token;
    return false;
#endif
}

void FlashReader::releaseMutex(std::uint8_t token) const {
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    if (!layout::selectors(sel)) return;
    query(sel.mutex, UVC_SET_CUR, &token, 1);
#else
    (void)token;
#endif
}

bool FlashReader::readChunk(const BuildFn& build, std::uint32_t offset, std::uint8_t* out,
                            int len, int settle_us) const {
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    layout::Limits lim;
    if (!layout::selectors(sel) || !layout::limits(lim)) return false;

    // Acquire and release bracket everything below with no other Extension Unit
    // traffic in between, so a release cannot land on another process's holder.
    // Which of the steps failed is not recoverable from errno alone, so name the
    // step when asked. Off by default: this runs per chunk, 128 times for a 4 KB
    // region.
    static const bool debug = [] {
        const std::string e = cndcam::detail::environmentVariable("CNDCAM_ESP876_FLASH_DEBUG");
        return !e.empty() && e.front() != '0';
    }();

    std::uint8_t token = 0;
    if (!acquireMutex(token)) {
        if (debug) CNDCAM_LOG_WARN("FlashReader", "mutex refused: " << cndcam::detail::errorMessage(last_errno_));
        return false;
    }

    bool ok = false;
    std::vector<std::uint8_t> cmd(static_cast<std::size_t>(lim.command_bytes), 0);
    if (!build(offset, len, token, cmd.data())) {
        if (debug) CNDCAM_LOG_WARN("FlashReader", "buildRead declined this region/offset");
    } else if (!query(sel.command, UVC_SET_CUR, cmd.data(), lim.command_bytes)) {
        if (debug) CNDCAM_LOG_WARN("FlashReader", "command write: " << cndcam::detail::errorMessage(last_errno_));
    } else if (!settle(settle_us) || !query(sel.data, UVC_GET_CUR, out, len)) {
        // This is how a read the device will not serve fails: the data phase is
        // stalled. A File ID the module does not have ends here.
        if (debug) CNDCAM_LOG_WARN("FlashReader", "data read (" << len << "B): "
                             << cndcam::detail::errorMessage(last_errno_));
    } else {
        ok = true;
        // The command-state byte is NOT the verdict, and the vendor's reference
        // implementation does not read it on this path at all (Q&A Rev. 0.3, Q4).
        // It is sticky: after one stalled read it says Failed on every read that
        // follows, while the data those reads return is byte-for-byte right.
        // Treating it as the verdict made one missing file look like a module
        // that refuses everything afterwards. Only read it when asked to, as a
        // diagnostic.
        if (debug) {
            std::vector<std::uint8_t> st(static_cast<std::size_t>(lim.command_bytes), 0);
            if (query(sel.command, UVC_GET_CUR, st.data(), lim.command_bytes) &&
                layout::status(st.data(), lim.command_bytes) != layout::Status::kOk)
                CNDCAM_LOG_WARN("FlashReader", "command state reads non-OK (" << int(st[1])
                          << "); data accepted, see the comment here");
        }
    }
    // The release is a query of its own and would overwrite the errno that says
    // why this chunk failed.
    const int failure = last_errno_;
    releaseMutex(token);
    last_errno_ = ok ? 0 : failure;
    return ok;
#else
    (void)build; (void)offset; (void)out; (void)len; (void)settle_us;
    return false;
#endif
}

bool FlashReader::writeChunk(std::uint16_t address, const std::uint8_t* data, int len) const {
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    layout::Limits lim;
    if (!layout::selectors(sel) || !layout::limits(lim)) return false;
    std::uint8_t token = 0;
    if (!acquireMutex(token)) return false;
    bool ok = false;
    std::vector<std::uint8_t> cmd(static_cast<std::size_t>(lim.command_bytes), 0);
    std::vector<std::uint8_t> payload(data, data + len);   // the ioctl takes a mutable buffer
    if (!layout::buildSramWrite(address, len, token, cmd.data())) {
        last_errno_ = ENOSYS;
    } else if (query(sel.command, UVC_SET_CUR, cmd.data(), lim.command_bytes) &&
               query(sel.data, UVC_SET_CUR, payload.data(), len)) {
        ok = true;
    }
    const int failure = last_errno_;
    releaseMutex(token);
    last_errno_ = ok ? 0 : failure;
    return ok;
#else
    (void)address; (void)data; (void)len;
    return false;
#endif
}

bool FlashReader::readSram(std::uint16_t address, std::uint32_t length,
                           std::vector<std::uint8_t>& out) {
    out.clear();
    layout::Limits lim;
    if (length == 0 || !layout::limits(lim) || lim.chunk_bytes <= 0) return false;
    // Whole chunks from `address` itself: SRAM has no alignment to keep to, but
    // the last chunk may not run past the 16-bit address space.
    const std::uint32_t chunk = static_cast<std::uint32_t>(lim.chunk_bytes);
    const std::uint32_t chunks = (length + chunk - 1) / chunk;
    if (address + chunks * chunk > 0x10000u) return false;
    const int settle = layout::sramReadSettleMicros();
    const BuildFn build = [](std::uint32_t off, int len, std::uint8_t token, std::uint8_t* cmd) {
        return layout::buildSramRead(static_cast<std::uint16_t>(off), len, token, cmd);
    };
    std::vector<std::uint8_t> buf(chunk, 0);
    for (std::uint32_t i = 0; i < chunks; ++i) {
        if (!readChunk(build, address + i * chunk, buf.data(), lim.chunk_bytes, settle)) {
            out.clear();
            return false;
        }
        out.insert(out.end(), buf.begin(), buf.end());
    }
    out.resize(length);
    return true;
}

bool FlashReader::fileLength(const layout::CalibFile& file, std::uint32_t& length) {
    length = 0;
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    layout::Limits lim;
    const int steps = layout::fileLengthQuerySteps();
    if (steps <= 0 || !layout::selectors(sel) || !layout::limits(lim)) {
        last_errno_ = ENOSYS;
        return false;
    }
    // The first transfer after enumeration fixes the transfer length for the
    // session (see esp876_flash.hpp), so let an ordinary chunk read settle it
    // before the length query.
    if (!chunk_read_done_) {
        std::vector<std::uint8_t> settle;
        if (!read(layout::Region::kSerial, settle)) return false;
        chunk_read_done_ = true;
    }
    // Every step under one hold: the steps are one query, and another holder
    // between them could re-aim it.
    std::uint8_t token = 0;
    if (!acquireMutex(token)) return false;
    bool ok = true;
    std::vector<std::uint8_t> cmd(static_cast<std::size_t>(lim.command_bytes), 0);
    std::vector<std::uint8_t> data(static_cast<std::size_t>(lim.chunk_bytes), 0);
    for (int step = 0; ok && step < steps; ++step) {
        std::fill(cmd.begin(), cmd.end(), 0);
        if (!layout::buildFileLengthQuery(step, file, token, cmd.data())) {
            last_errno_ = ENOSYS;
            ok = false;
        } else {
            ok = query(sel.command, UVC_SET_CUR, cmd.data(), lim.command_bytes) &&
                 query(sel.data, UVC_GET_CUR, data.data(), lim.chunk_bytes);
        }
    }
    const int failure = last_errno_;
    releaseMutex(token);
    if (ok && !layout::decodeFileLength(data.data(), lim.chunk_bytes, length)) {
        last_errno_ = ENOSYS;
        return false;
    }
    last_errno_ = ok ? 0 : failure;
    return ok;
#else
    (void)file;
    return false;
#endif
}

bool FlashReader::writeSram(std::uint16_t address, const std::vector<std::uint8_t>& data) {
    layout::Limits lim;
    if (data.empty() || !layout::limits(lim) || lim.chunk_bytes <= 0) return false;
    const std::uint32_t chunk = static_cast<std::uint32_t>(lim.chunk_bytes);
    const std::uint32_t chunks = (static_cast<std::uint32_t>(data.size()) + chunk - 1) / chunk;
    if (address + chunks * chunk > 0x10000u) return false;
    for (std::uint32_t i = 0; i < chunks; ++i) {
        const std::uint16_t at = static_cast<std::uint16_t>(address + i * chunk);
        const std::size_t from = i * chunk;
        const std::size_t n = std::min<std::size_t>(chunk, data.size() - from);
        std::vector<std::uint8_t> block;
        if (n < chunk) {
            if (!readSram(at, chunk, block)) return false;
        } else {
            block.resize(chunk);
        }
        std::copy(data.begin() + from, data.begin() + from + n, block.begin());
        if (!writeChunk(at, block.data(), lim.chunk_bytes)) return false;
    }
    return true;
}

FlashReader::WriteResult FlashReader::checkWrite(const layout::CalibFile& file,
                                                 const std::vector<std::uint8_t>& expected,
                                                 const std::vector<std::uint8_t>& data) {
    layout::Limits lim;
    std::uint8_t probe[64] = {};
    if (!isOpen() || !layout::limits(lim) || lim.chunk_bytes <= 0 ||
        lim.command_bytes > static_cast<int>(sizeof(probe)) ||
        !layout::buildFileWrite(file, 0, lim.chunk_bytes, 0, probe) ||
        !layout::buildFileWriteCommit(0, probe)) {
        last_errno_ = ENOSYS;
        return WriteResult::kUnavailable;
    }
    // The module's own record, not the layout's size: the firmware drops a write
    // to a file it does not record, and stores only what it records.
    std::uint32_t recorded = 0;
    if (!fileLength(file, recorded)) return WriteResult::kUnavailable;
    if (recorded == 0) return WriteResult::kNotRecorded;
    if (data.size() != recorded || expected.size() != recorded ||
        recorded % static_cast<std::uint32_t>(lim.chunk_bytes) != 0)
        return WriteResult::kWrongSize;

    std::vector<std::uint8_t> now;
    if (!read(file, 0, recorded, now) || now != expected) return WriteResult::kNotExpected;
    return WriteResult::kOk;
}

FlashReader::WriteResult FlashReader::writeAndVerify(const layout::CalibFile& file,
                                                     const std::vector<std::uint8_t>& data) {
    if (!writeFileTransaction(file, data)) return WriteResult::kTransferFailed;
    std::vector<std::uint8_t> back;
    if (!read(file, 0, static_cast<std::uint32_t>(data.size()), back) || back != data)
        return WriteResult::kVerifyFailed;
    return WriteResult::kOk;
}

FlashReader::WriteResult FlashReader::writeFile(const layout::CalibFile& file,
                                                const std::vector<std::uint8_t>& expected,
                                                const std::vector<std::uint8_t>& data) {
    const WriteResult checked = checkWrite(file, expected, data);
    if (checked != WriteResult::kOk) return checked;
    return writeAndVerify(file, data);
}

FlashReader::SetResult FlashReader::writeFiles(const std::vector<FileWrite>& writes,
                                               SetReport* report) {
    SetReport local;
    SetReport& rep = report ? *report : local;
    rep = SetReport{};

    // A file named twice would be checked against bytes the first write replaces.
    for (std::size_t i = 0; i < writes.size(); ++i) {
        for (std::size_t j = 0; j < i; ++j) {
            const auto& a = writes[i].file;
            const auto& b = writes[j].file;
            if (a.region == b.region && a.group == b.group && a.slot == b.slot) {
                rep.failed_index = static_cast<int>(i);
                rep.failed_result = WriteResult::kNotExpected;
                return SetResult::kRefused;
            }
        }
    }
    for (std::size_t i = 0; i < writes.size(); ++i) {
        const WriteResult r = checkWrite(writes[i].file, writes[i].expected, writes[i].data);
        if (r != WriteResult::kOk) {
            rep.failed_index = static_cast<int>(i);
            rep.failed_result = r;
            return SetResult::kRefused;
        }
    }

    // Test hook: fail the write of this index without sending it, so the
    // rollback can be exercised on a device. Off unless set.
    static const int fail_at = [] {
        const std::string e = cndcam::detail::environmentVariable("CNDCAM_ESP876_WRITE_FAIL_AT");
        return !e.empty() ? std::atoi(e.c_str()) : -1;
    }();

    for (std::size_t i = 0; i < writes.size(); ++i) {
        const FileWrite& w = writes[i];
        if (w.data == w.expected) continue;
        WriteResult r;
        if (static_cast<int>(i) == fail_at) {
            CNDCAM_LOG_WARN("FlashReader", "CNDCAM_ESP876_WRITE_FAIL_AT: failing write " << i
                      << " before it is sent");
            r = WriteResult::kTransferFailed;
        } else {
            rep.written.push_back(static_cast<int>(i));
            r = writeAndVerify(w.file, w.data);
        }
        if (r == WriteResult::kOk) continue;

        rep.failed_index = static_cast<int>(i);
        rep.failed_result = r;
        // Newest first, the failed one included when any of it was sent -- its
        // state is unknown then. A restore gets one retry: a transfer that
        // failed once may well pass the second time.
        for (auto it = rep.written.rbegin(); it != rep.written.rend(); ++it) {
            const FileWrite& back = writes[static_cast<std::size_t>(*it)];
            if (writeAndVerify(back.file, back.expected) != WriteResult::kOk &&
                writeAndVerify(back.file, back.expected) != WriteResult::kOk)
                rep.unrestored.push_back(*it);
        }
        return rep.unrestored.empty() ? SetResult::kRolledBack : SetResult::kRollbackFailed;
    }
    return SetResult::kOk;
}

bool FlashReader::writeFileTransaction(const layout::CalibFile& file,
                                       const std::vector<std::uint8_t>& data) {
#if defined(__linux__) || defined(_WIN32)
    layout::Selectors sel;
    layout::Limits lim;
    if (!layout::selectors(sel) || !layout::limits(lim)) return false;
    // One hold for the whole file and its commit: another holder in between
    // could aim the device's write pointer elsewhere.
    std::uint8_t token = 0;
    if (!acquireMutex(token)) return false;
    const std::uint32_t chunk = static_cast<std::uint32_t>(lim.chunk_bytes);
    std::vector<std::uint8_t> cmd(static_cast<std::size_t>(lim.command_bytes), 0);
    std::vector<std::uint8_t> payload(chunk, 0);
    bool ok = true;
    for (std::uint32_t at = 0; ok && at < data.size(); at += chunk) {
        std::fill(cmd.begin(), cmd.end(), 0);
        std::copy(data.begin() + at, data.begin() + at + chunk, payload.begin());
        ok = layout::buildFileWrite(file, at, lim.chunk_bytes, token, cmd.data()) &&
             query(sel.command, UVC_SET_CUR, cmd.data(), lim.command_bytes) &&
             query(sel.data, UVC_SET_CUR, payload.data(), lim.chunk_bytes);
        if (!ok)
            CNDCAM_LOG_WARN("FlashReader", "write failed at offset " << at << ": "
                      << cndcam::detail::errorMessage(last_errno_));
    }
    // Commit only a complete file. What the firmware does with an uncommitted
    // partial one is unknown, and storing it is the one outcome known to be bad.
    if (ok) {
        std::fill(cmd.begin(), cmd.end(), 0);
        ok = layout::buildFileWriteCommit(token, cmd.data()) &&
             query(sel.command, UVC_SET_CUR, cmd.data(), lim.command_bytes);
    }
    const int failure = last_errno_;
    releaseMutex(token);
    last_errno_ = ok ? 0 : failure;
    return ok;
#else
    (void)file; (void)data;
    return false;
#endif
}

std::vector<std::string> decodeDeviceStrings(const std::vector<std::uint8_t>& block) {
    std::vector<std::string> out;
    // The chain starts at the language-ID descriptor: bLength 4, type 3, and a
    // language ID. Find it rather than assume an offset -- the block opens with
    // a header of its own.
    std::size_t at = block.size();
    for (std::size_t i = 0; i + 4 <= block.size(); ++i) {
        if (block[i] == 4 && block[i + 1] == 3) { at = i; break; }
    }
    while (at + 2 <= block.size()) {
        const std::size_t len = block[at];
        if (len < 2 || block[at + 1] != 3 || at + len > block.size()) break;
        std::string text;
        if (!out.empty()) {   // [0] is the language IDs, not text
            for (std::size_t k = at + 2; k + 1 < at + len; k += 2) {
                const unsigned c = block[k] | (block[k + 1] << 8);
                text.push_back(c < 0x80 ? static_cast<char>(c) : '?');
            }
        }
        out.push_back(text);
        at += len;
    }
    return out;
}

bool FlashReader::read(layout::Region region, std::uint32_t offset, std::uint32_t length,
                       std::vector<std::uint8_t>& out) {
    out.clear();
    std::uint32_t region_offset = 0, region_size = 0;
    if (!layout::regionExtent(region, region_offset, region_size)) return false;
    const BuildFn build = [region, region_offset](std::uint32_t off, int len, std::uint8_t token,
                                                  std::uint8_t* cmd) {
        return layout::buildRead(region, region_offset + off, len, token, cmd);
    };
    return readSpan(build, region_size, offset, length, out);
}

bool FlashReader::read(const layout::CalibFile& file, std::vector<std::uint8_t>& out) {
    return read(file, 0, 0, out);
}

bool FlashReader::read(const layout::CalibFile& file, std::uint32_t offset, std::uint32_t length,
                       std::vector<std::uint8_t>& out) {
    out.clear();
    std::uint32_t size = 0;
    if (!layout::fileExtent(file, size)) return false;
    const BuildFn build = [file](std::uint32_t off, int len, std::uint8_t token, std::uint8_t* cmd) {
        return layout::buildFileRead(file, off, len, token, cmd);
    };
    return readSpan(build, size, offset, length, out);
}

bool FlashReader::readSpan(const BuildFn& build, std::uint32_t size, std::uint32_t offset,
                           std::uint32_t length, std::vector<std::uint8_t>& out) {
#if defined(__linux__) || defined(_WIN32)
    out.clear();
    layout::Limits lim;
    if (!layout::limits(lim) || lim.chunk_bytes <= 0) return false;
    if (offset >= size) return false;
    if (length == 0 || offset + length > size) length = size - offset;

    // The transfer size cannot vary -- see the class comment on the kernel's
    // length cache -- so read whole chunks from a chunk-aligned start and trim.
    const std::uint32_t chunk = static_cast<std::uint32_t>(lim.chunk_bytes);
    const std::uint32_t start = (offset / chunk) * chunk;
    const std::uint32_t end = ((offset + length + chunk - 1) / chunk) * chunk;

    std::vector<std::uint8_t> raw;
    raw.reserve(end - start);
    std::vector<std::uint8_t> buf(chunk, 0);
    for (std::uint32_t a = start; a < end; a += chunk) {
        if (!readChunk(build, a, buf.data(), lim.chunk_bytes)) {
            CNDCAM_LOG_WARN("FlashReader", "read failed at offset " << a);
            return false;
        }
        raw.insert(raw.end(), buf.begin(), buf.end());
    }
    const std::uint32_t skip = offset - start;
    out.assign(raw.begin() + skip, raw.begin() + skip + length);
    return true;
#else
    (void)build; (void)size; (void)offset; (void)length;
    out.clear();
    return false;
#endif
}

bool FlashReader::read(layout::Region region, std::vector<std::uint8_t>& out) {
    return read(region, 0, 0, out);
}

} // namespace esp876
} // namespace cndcam
