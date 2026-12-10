// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// FlashReader::writeFile() / writeFiles() against a simulated module.
//
// The flash engine is compiled as is; what sits under it is made up here. The
// layout below is NOT the eSP876's -- it is an invented command format, just
// enough for the simulated device to tell a read from a write from a commit --
// so this test needs neither hardware nor the private layout, and puts no
// vendor value in public code. What is under test is the engine's own logic:
// the checks before a write, what is sent and committed, and the rollback.
#include "check.hpp"
#include "backends/esp876/esp876_flash.hpp"

#include <linux/usb/video.h>

#include <cstring>
#include <map>
#include <tuple>
#include <vector>

using namespace cndcam::esp876;
using layout::CalibFile;
using layout::CalibGroup;
using layout::Region;

// --- An invented layout -------------------------------------------------------
namespace {
constexpr int kCmdBytes = 16;
constexpr int kChunk = 32;
constexpr std::uint8_t kSelMutex = 0x0A, kSelCommand = 0x0B, kSelData = 0x0C;
// command: [0] token [1] op [2] region [3] group [4] slot [5] offset/32 [6] step
enum Op : std::uint8_t { kOpRead = 1, kOpWrite, kOpCommit, kOpLength, kOpRegion };

std::uint32_t sizeOf(Region r) {
    switch (r) {
        case Region::kRectifyTable: return 64;
        case Region::kZdTable:      return 128;
        case Region::kCalibration:  return 96;
        default:                    return 0;
    }
}

bool fileCmd(Op op, const CalibFile& f, std::uint32_t offset, int length, std::uint8_t token,
             std::uint8_t* out) {
    if (!out || length != kChunk || !sizeOf(f.region) || offset % kChunk) return false;
    std::memset(out, 0, kCmdBytes);
    out[0] = token;
    out[1] = op;
    out[2] = static_cast<std::uint8_t>(f.region);
    out[3] = f.group == CalibGroup::kUser;
    out[4] = static_cast<std::uint8_t>(f.slot);
    out[5] = static_cast<std::uint8_t>(offset / kChunk);
    return true;
}
}  // namespace

namespace cndcam {
namespace esp876 {
namespace layout {
bool available() { return true; }
bool registerAccess(RegisterAccess&) { return false; }
bool registerAddress(Register, std::uint16_t&, bool&) { return false; }
bool buildPostProcessValue(bool, std::uint8_t, std::uint8_t&, bool&) { return false; }
bool postProcessEnabled(std::uint8_t) { return false; }
int interleaveSetup(const RegisterWrite**) { return 0; }
bool interleaveEnableValue(bool, std::uint8_t&) { return false; }
bool selectors(Selectors& s) { s = {kSelMutex, kSelCommand, kSelData}; return true; }
bool limits(Limits& l) { l.command_bytes = kCmdBytes; l.chunk_bytes = kChunk; return true; }
bool calibLayout(CalibLayout&) { return false; }
bool calibOffsetShift(const std::uint8_t*, std::size_t, int&) { return false; }
bool regionExtent(Region r, std::uint32_t& offset, std::uint32_t& size) {
    if (r != Region::kSerial) return false;
    offset = 0;
    size = kChunk;
    return true;
}
bool buildRead(Region r, std::uint32_t offset, int length, std::uint8_t token, std::uint8_t* out) {
    if (r != Region::kSerial || length != kChunk) return false;
    std::memset(out, 0, kCmdBytes);
    out[0] = token;
    out[1] = kOpRegion;
    out[5] = static_cast<std::uint8_t>(offset / kChunk);
    return true;
}
Status status(const std::uint8_t*, int) { return Status::kOk; }
bool fileExtent(const CalibFile& f, std::uint32_t& size) { size = sizeOf(f.region); return size > 0; }
bool buildFileRead(const CalibFile& f, std::uint32_t offset, int length, std::uint8_t token,
                   std::uint8_t* out) {
    return fileCmd(kOpRead, f, offset, length, token, out);
}
bool buildFileWrite(const CalibFile& f, std::uint32_t offset, int length, std::uint8_t token,
                    std::uint8_t* out) {
    return fileCmd(kOpWrite, f, offset, length, token, out);
}
bool buildFileWriteCommit(std::uint8_t token, std::uint8_t* out) {
    std::memset(out, 0, kCmdBytes);
    out[0] = token;
    out[1] = kOpCommit;
    return true;
}
int fileLengthQuerySteps() { return 2; }
bool buildFileLengthQuery(int step, const CalibFile& f, std::uint8_t token, std::uint8_t* out) {
    if (!fileCmd(kOpLength, f, 0, kChunk, token, out)) return false;
    out[6] = static_cast<std::uint8_t>(step);
    return true;
}
bool decodeFileLength(const std::uint8_t* d, int, std::uint32_t& length) {
    length = static_cast<std::uint32_t>(d[0]) | (static_cast<std::uint32_t>(d[1]) << 8);
    return true;
}
}  // namespace layout
}  // namespace esp876
}  // namespace cndcam

// --- A simulated module --------------------------------------------------------
namespace {

using Key = std::tuple<int, int, int>;   // region, user, slot
Key keyOf(const CalibFile& f) {
    return {static_cast<int>(f.region), f.group == CalibGroup::kUser, f.slot};
}

struct Module {
    std::map<Key, std::vector<std::uint8_t>> files;     // what the filesystem records
    std::map<Key, std::vector<std::uint8_t>> staged;    // written, not yet committed
    std::uint8_t pending[kCmdBytes] = {};
    std::uint8_t token = 0x40;
    bool held = false;

    // Counters a test checks.
    int write_chunks = 0, commits = 0;
    std::vector<Key> committed;                          // in commit order

    // Failure injection: refuse the data phase of the n-th write chunk sent
    // (counting from 1) -- once, or on every later chunk too.
    int fail_write_chunk = 0;
    bool fail_from_then_on = false;
    // Silently drop every commit of this file (the firmware's dropped write).
    bool drop_commits = false;
    Key drop_key{};

    bool query(std::uint8_t sel, std::uint8_t req, std::uint8_t* d, int len) {
        if (sel == kSelMutex) {
            if (req == UVC_GET_CUR) { d[0] = held ? 0 : ++token; held = d[0] != 0; return true; }
            held = false;
            return true;
        }
        if (!held) return false;
        if (sel == kSelCommand && req == UVC_SET_CUR) {
            std::memcpy(pending, d, kCmdBytes);
            if (pending[1] == kOpCommit) {
                ++commits;
                for (auto& [k, chunks] : staged) {
                    if (drop_commits && k == drop_key) continue;
                    if (files.count(k)) { files[k] = chunks; committed.push_back(k); }
                }
                staged.clear();
            }
            return pending[0] == token;
        }
        if (sel != kSelData || len != kChunk) return false;
        const Key k{pending[2], pending[3], pending[4]};
        const std::size_t at = static_cast<std::size_t>(pending[5]) * kChunk;
        switch (pending[1]) {
            case kOpRegion:
                std::memset(d, 0, kChunk);
                return true;
            case kOpLength: {
                std::memset(d, 0, kChunk);
                const auto it = files.find(k);
                const std::uint32_t n = it == files.end() ? 0 : static_cast<std::uint32_t>(it->second.size());
                d[0] = n & 0xFF;
                d[1] = (n >> 8) & 0xFF;
                return true;
            }
            case kOpRead: {
                const auto it = files.find(k);
                if (it == files.end() || at + kChunk > it->second.size()) return false;   // STALL
                std::memcpy(d, it->second.data() + at, kChunk);
                return true;
            }
            case kOpWrite: {
                ++write_chunks;
                if (fail_write_chunk && (write_chunks == fail_write_chunk ||
                                         (fail_from_then_on && write_chunks > fail_write_chunk)))
                    return false;
                auto& s = staged[k];
                if (s.empty()) s = files.count(k) ? files[k] : std::vector<std::uint8_t>(at + kChunk);
                if (s.size() < at + kChunk) s.resize(at + kChunk);
                std::memcpy(s.data() + at, d, kChunk);
                return true;
            }
        }
        return false;
    }
};

std::vector<std::uint8_t> pattern(std::size_t n, std::uint8_t seed) {
    std::vector<std::uint8_t> v(n);
    for (std::size_t i = 0; i < n; ++i) v[i] = static_cast<std::uint8_t>(seed + i * 7);
    return v;
}

const CalibFile kRect{Region::kRectifyTable, CalibGroup::kFactory, 1};
const CalibFile kZd{Region::kZdTable, CalibGroup::kFactory, 1};
const CalibFile kLog{Region::kCalibration, CalibGroup::kFactory, 1};

// A module holding the three files of slot 1, Factory only -- a CND's layout.
Module freshModule() {
    Module m;
    m.files[keyOf(kRect)] = pattern(64, 1);
    m.files[keyOf(kZd)] = pattern(128, 2);
    m.files[keyOf(kLog)] = pattern(96, 3);
    return m;
}

void attach(FlashReader& fr, Module& m) {
    fr.setTransportForTest([&m](std::uint8_t s, std::uint8_t r, std::uint8_t* d, int n) {
        return m.query(s, r, d, n);
    });
}

using W = FlashReader::WriteResult;
using S = FlashReader::SetResult;

std::vector<FlashReader::FileWrite> slotSet(const Module& m, std::uint8_t seed) {
    return {
        {kRect, m.files.at(keyOf(kRect)), pattern(64, seed)},
        {kZd, m.files.at(keyOf(kZd)), pattern(128, static_cast<std::uint8_t>(seed + 1))},
        {kLog, m.files.at(keyOf(kLog)), pattern(96, static_cast<std::uint8_t>(seed + 2))},
    };
}

}  // namespace

NXTEST_CASE(esp876_write) {
    // One file: written, committed once, read back.
    {
        Module m = freshModule();
        FlashReader fr;
        attach(fr, m);
        const auto next = pattern(64, 9);
        CHECK(fr.writeFile(kRect, m.files[keyOf(kRect)], next) == W::kOk);
        CHECK(m.files[keyOf(kRect)] == next);
        CHECK(m.write_chunks == 2);
        CHECK(m.commits == 1);
    }
    // One file: refused before anything is sent.
    {
        Module m = freshModule();
        FlashReader fr;
        attach(fr, m);
        const auto before = m.files[keyOf(kRect)];
        CHECK(fr.writeFile(kRect, pattern(64, 99), pattern(64, 9)) == W::kNotExpected);
        CHECK(fr.writeFile(kRect, before, pattern(32, 9)) == W::kWrongSize);
        const CalibFile user{Region::kRectifyTable, CalibGroup::kUser, 1};
        CHECK(fr.writeFile(user, pattern(64, 1), pattern(64, 9)) == W::kNotRecorded);
        CHECK(m.write_chunks == 0 && m.commits == 0);
        CHECK(m.files[keyOf(kRect)] == before);
    }
    // One file: a dropped commit is caught by the readback.
    {
        Module m = freshModule();
        m.drop_commits = true;
        m.drop_key = keyOf(kRect);
        FlashReader fr;
        attach(fr, m);
        CHECK(fr.writeFile(kRect, m.files[keyOf(kRect)], pattern(64, 9)) == W::kVerifyFailed);
    }
    // One file: a chunk that fails is not committed.
    {
        Module m = freshModule();
        m.fail_write_chunk = 2;
        FlashReader fr;
        attach(fr, m);
        const auto before = m.files[keyOf(kRect)];
        CHECK(fr.writeFile(kRect, before, pattern(64, 9)) == W::kTransferFailed);
        CHECK(m.commits == 0);
        CHECK(m.files[keyOf(kRect)] == before);
    }

    // A set: every file written; one whose data equals its expected is not sent.
    {
        Module m = freshModule();
        FlashReader fr;
        attach(fr, m);
        auto set = slotSet(m, 50);
        set[1].data = set[1].expected;   // ZD unchanged
        FlashReader::SetReport rep;
        CHECK(fr.writeFiles(set, &rep) == S::kOk);
        CHECK(m.files[keyOf(kRect)] == set[0].data);
        CHECK(m.files[keyOf(kZd)] == set[1].expected);
        CHECK(m.files[keyOf(kLog)] == set[2].data);
        CHECK(rep.written == std::vector<int>({0, 2}));
        CHECK(m.commits == 2);
    }
    // A set: one bad expected refuses the whole set, nothing sent.
    {
        Module m = freshModule();
        FlashReader fr;
        attach(fr, m);
        auto set = slotSet(m, 50);
        set[2].expected = pattern(96, 77);
        const auto before = m.files;
        FlashReader::SetReport rep;
        CHECK(fr.writeFiles(set, &rep) == S::kRefused);
        CHECK(rep.failed_index == 2 && rep.failed_result == W::kNotExpected);
        CHECK(m.write_chunks == 0 && m.commits == 0);
        CHECK(m.files == before);
    }
    // A set: the same file twice is refused.
    {
        Module m = freshModule();
        FlashReader fr;
        attach(fr, m);
        auto set = slotSet(m, 50);
        set.push_back(set[0]);
        FlashReader::SetReport rep;
        CHECK(fr.writeFiles(set, &rep) == S::kRefused);
        CHECK(rep.failed_index == 3);
        CHECK(m.write_chunks == 0);
    }
    // A set: the second file fails mid-transfer. The first is rolled back, the
    // second too (part of it was sent), newest first; the third is never sent.
    {
        Module m = freshModule();
        m.fail_write_chunk = 2 + 2;   // rectify is 2 chunks; fail ZD's second
        FlashReader fr;
        attach(fr, m);
        const auto before = m.files;
        const auto set = slotSet(m, 50);
        FlashReader::SetReport rep;
        CHECK(fr.writeFiles(set, &rep) == S::kRolledBack);
        CHECK(rep.failed_index == 1 && rep.failed_result == W::kTransferFailed);
        CHECK(rep.written == std::vector<int>({0, 1}));
        CHECK(rep.unrestored.empty());
        CHECK(m.files == before);
        // Commits: rectify (new), then the restores of ZD and rectify.
        CHECK(m.committed.size() == 3);
        if (m.committed.size() == 3) {
            CHECK(m.committed[0] == keyOf(kRect));
            CHECK(m.committed[1] == keyOf(kZd));
            CHECK(m.committed[2] == keyOf(kRect));
        }
    }
    // A set: the rollback itself cannot write. Reported, with what to restore.
    {
        Module m = freshModule();
        m.fail_write_chunk = 2 + 2;
        m.fail_from_then_on = true;
        FlashReader fr;
        attach(fr, m);
        const auto set = slotSet(m, 50);
        FlashReader::SetReport rep;
        CHECK(fr.writeFiles(set, &rep) == S::kRollbackFailed);
        CHECK(rep.failed_index == 1);
        CHECK(rep.unrestored == std::vector<int>({1, 0}));
        CHECK(m.files[keyOf(kRect)] == set[0].data);   // left as written: the caller restores
    }

    return nxtest::report("esp876_write");
}
