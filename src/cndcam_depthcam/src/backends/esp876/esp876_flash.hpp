// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Reading the eSP876's on-chip flash over the UVC Extension Unit, with no
// vendor SDK.
//
// A module's rectification parameters -- fx, fy, cx, cy and the baseline --
// live in its flash and are per unit; this reads them through the standard
// UVC control interface, with no vendor SDK.
//
// Device-specific values are not in this file or its .cpp; they are behind
// esp876_layout.hpp. Without a layout module linked in, isAvailable() is false
// and every read fails cleanly.
//
// Two constraints:
// 1. One transfer size for a whole session (layout::Limits::chunk_bytes), never
//    varied: the kernel fixes a control's length on first use, and a different
//    size fails until the device is re-plugged.
// 2. The device mutex is acquired and released within one critical section,
//    with no other control traffic in between.
//
// One flash write, writeFile(), and it is guarded rather than general. The same
// command with the write direction set replaces a module's factory calibration
// -- a CND module's Factory files are not write-protected -- and the firmware
// reports nothing: it accepts a write to a File ID it does not record and drops
// it. So writeFile() writes a whole file only, only one the module's filesystem
// table records at exactly that length, only when the file holds what the
// caller says it holds right now, and judges the write by reading it back. Keep
// a backup of every file before calling it; the backup is the only way back.
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "esp876_layout.hpp"
#include "esp876_uvc_win.hpp"

namespace cndcam {
namespace esp876 {

class FlashReader {
public:
    FlashReader() = default;
    ~FlashReader();
    FlashReader(const FlashReader&) = delete;
    FlashReader& operator=(const FlashReader&) = delete;

    // True when a private layout module is linked in. Check before open() so a
    // caller can fall back rather than report a device failure.
    static bool isAvailable();

    // `video_path` must be the node owning the VideoControl interface -- the
    // same one XuDevice uses. The others answer ENOTTY.
    bool open(const std::string& video_path);
    void close();
#if defined(_WIN32)
    bool isOpen() const { return dev_ != nullptr || static_cast<bool>(transport_); }
#else
    bool isOpen() const { return fd_ >= 0 || static_cast<bool>(transport_); }
#endif

    // Test seam: every Extension Unit query goes to `t` instead of the ioctl,
    // and the reader counts as open. A query `t` refuses fails with EIO. Unit
    // tests use it to put a simulated device behind the real engine.
    using Transport = std::function<bool(std::uint8_t selector, std::uint8_t request,
                                         std::uint8_t* data, int len)>;
    void setTransportForTest(Transport t) { transport_ = std::move(t); }

    // Read a whole named region. Chunked internally at the layout's fixed size.
    bool read(layout::Region region, std::vector<std::uint8_t>& out);

    // Read part of a region. `length` is rounded up to whole chunks internally
    // and `out` is trimmed back, because the transfer size cannot vary.
    bool read(layout::Region region, std::uint32_t offset, std::uint32_t length,
              std::vector<std::uint8_t>& out);

    // Read a whole calibration file: one table, in one group, for one slot.
    //
    // A slot the module was never calibrated for has no file, and the read fails
    // at the data phase with a STALL. Reads after that still work -- measured on
    // a CND110 -- although the device's command-state byte stays at Failed; see
    // readChunk() on why that byte is not the verdict.
    bool read(const layout::CalibFile& file, std::vector<std::uint8_t>& out);

    // Part of a calibration file, rounded to whole chunks the same way as the
    // region form. `length` 0 reads to the end.
    bool read(const layout::CalibFile& file, std::uint32_t offset, std::uint32_t length,
              std::vector<std::uint8_t>& out);

    // Firmware SRAM, `length` bytes from `address`, in whole chunks trimmed back
    // like the region reads. Volatile memory; see layout::buildSramRead().
    bool readSram(std::uint16_t address, std::uint32_t length, std::vector<std::uint8_t>& out);

    // Write `data` to firmware SRAM at `address`. The transfer size is fixed for
    // the session, so a tail shorter than a chunk is read first and written back
    // around the new bytes: the chunk's other bytes are rewritten with what they
    // held a moment earlier. Volatile -- gone at the next reset -- and SRAM
    // only; there is no flash write here and none can be built.
    bool writeSram(std::uint16_t address, const std::vector<std::uint8_t>& data);

    // The length the module's filesystem table records for `file` -- whether the
    // module holds that file at all, which a refused read of the file cannot say.
    // False when the query itself fails or the layout module predates it.
    // Read-only.
    bool fileLength(const layout::CalibFile& file, std::uint32_t& length);

    enum class WriteResult {
        kOk,              // read back equal to `data`
        kUnavailable,     // not open, or the layout module predates writes
        kNotRecorded,     // the filesystem table records no such file; a write would be dropped
        kWrongSize,       // `data` or `expected` is not the recorded length
        kNotExpected,     // the file does not hold `expected`; nothing was written
        kTransferFailed,  // a transfer failed mid-write; the file is in an unknown state
        kVerifyFailed,    // written, and the file does not read back as `data`
    };

    // Replace the whole of `file` with `data`, on flash. PERSISTENT -- see the
    // header comment. `expected` is what the caller believes the file holds now,
    // normally a backup taken of it; nothing is written unless the module agrees,
    // which is the check that the write is aimed at the right file. Writing the
    // bytes the file already holds is allowed and is how the path is tested.
    WriteResult writeFile(const layout::CalibFile& file, const std::vector<std::uint8_t>& expected,
                          const std::vector<std::uint8_t>& data);

    // One file of a set written together -- a slot's calibration log, Rectify
    // table and ZD table describe one calibration and must change together.
    struct FileWrite {
        layout::CalibFile         file;
        std::vector<std::uint8_t> expected;   // what it holds now; the rollback target
        std::vector<std::uint8_t> data;
    };

    enum class SetResult {
        kOk,              // every file reads back as its `data`
        kRefused,         // a check failed before anything was sent; nothing written
        kRolledBack,      // a write failed; every file touched reads back as its `expected` again
        kRollbackFailed,  // a write failed and so did restoring: files listed in the
                          // report are in an unknown state -- restore them from the backup
    };

    struct SetReport {
        int                      failed_index = -1;   // the write that failed or was refused
        WriteResult              failed_result = WriteResult::kOk;
        std::vector<int>         written;      // indices whose new bytes were sent
        std::vector<int>         unrestored;   // indices the rollback could not restore
    };

    // Write every file in `writes`, or none. All are checked as writeFile()
    // checks one before any is written; then each is written and read back in
    // order, and a file whose `data` equals its `expected` is not written at all.
    // If one fails, every file already written and the one that failed are
    // written back to `expected` and read back. This holds against a failed
    // transfer or verify, not against power lost mid-set: the files are separate
    // transactions and the firmware has no way to apply them as one.
    SetResult writeFiles(const std::vector<FileWrite>& writes, SetReport* report = nullptr);

    // Last errno, or 0. Diagnostics only.
    int lastError() const { return last_errno_; }

private:
    bool query(std::uint8_t selector, std::uint8_t request, std::uint8_t* data, int len) const;
    bool acquireMutex(std::uint8_t& token) const;
    void releaseMutex(std::uint8_t token) const;
    // Fills a command payload for one chunk at `offset`.
    using BuildFn = std::function<bool(std::uint32_t offset, int len, std::uint8_t token,
                                       std::uint8_t* cmd)>;
    // `settle_us`: wait between the command and the data phase.
    bool readChunk(const BuildFn& build, std::uint32_t offset, std::uint8_t* out, int len,
                   int settle_us = 0) const;
    bool writeChunk(std::uint16_t address, const std::uint8_t* data, int len) const;
    bool writeFileTransaction(const layout::CalibFile& file, const std::vector<std::uint8_t>& data);
    WriteResult checkWrite(const layout::CalibFile& file, const std::vector<std::uint8_t>& expected,
                           const std::vector<std::uint8_t>& data);
    WriteResult writeAndVerify(const layout::CalibFile& file, const std::vector<std::uint8_t>& data);
    bool readSpan(const BuildFn& build, std::uint32_t size, std::uint32_t offset,
                  std::uint32_t length, std::vector<std::uint8_t>& out);

    int         fd_ = -1;
#if defined(_WIN32)
    // The device's shared media source; see esp876_uvc_win.hpp.
    std::shared_ptr<win::UvcDevice> dev_;
#endif
    Transport   transport_;
    std::string path_;
    mutable int last_errno_ = 0;
    bool        chunk_read_done_ = false;   // see fileLength()
};

// The strings in a Region::kDeviceStrings block, by descriptor index: [0] is the
// language-ID descriptor and comes back empty, [1] on are the module's strings
// as text. Empty when the block holds no descriptor chain.
std::vector<std::string> decodeDeviceStrings(const std::vector<std::uint8_t>& block);

} // namespace esp876
} // namespace cndcam
