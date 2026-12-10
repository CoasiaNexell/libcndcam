// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// esp876::restoreEach(): writing saved register values back, against a
// simulated register file. No device and no layout; the indices and values
// are made up here.
#include "check.hpp"
#include "backends/esp876/esp876_restore.hpp"

#include <cerrno>
#include <cstdint>
#include <vector>

using cndcam::esp876::RestoreReport;
using cndcam::esp876::restoreEach;

namespace {
struct FakeRegs {
    std::vector<std::uint8_t> saved, chip;
    std::vector<int> write_errno, read_errno;  // per entry, 0: works
    std::vector<bool> sticky;                  // write accepted but does not change the value
    int writes = 0;

    explicit FakeRegs(int n)
        : saved(n), chip(n, 0xEE), write_errno(n, 0), read_errno(n, 0), sticky(n, false) {
        for (int i = 0; i < n; ++i) saved[i] = static_cast<std::uint8_t>(0x10 + i);
    }
    RestoreReport restore() {
        return restoreEach(
            static_cast<int>(saved.size()),
            [this](int i) {
                ++writes;
                if (write_errno[i]) return write_errno[i];
                if (!sticky[i]) chip[i] = saved[i];
                return 0;
            },
            [this](int i, std::uint8_t& v) {
                if (read_errno[i]) return read_errno[i];
                v = chip[i];
                return 0;
            },
            [this](int i) { return saved[i]; });
    }
};
}  // namespace

NXTEST_CASE(esp876_restore) {
    {   // Everything holds.
        FakeRegs f(6);
        const RestoreReport r = f.restore();
        CHECK(r.ok());
        CHECK(r.total == 6 && r.failed_count == 0 && r.first_error == 0);
        CHECK(f.chip == f.saved);
    }
    {   // A read-back mismatch early on does not stop the entries after it.
        FakeRegs f(6);
        f.sticky[1] = true;
        const RestoreReport r = f.restore();
        CHECK(!r.ok());
        CHECK(f.writes == 6);
        CHECK(r.failed_count == 1 && r.failed[0] == 1);
        CHECK(r.first_error == EIO);
        for (int i = 0; i < 6; ++i)
            if (i != 1) CHECK(f.chip[i] == f.saved[i]);
    }
    {   // Several failures of different kinds: all listed in order, the first one's errno kept.
        FakeRegs f(8);
        f.write_errno[2] = ENODEV;
        f.read_errno[4] = EPIPE;
        f.sticky[7] = true;
        const RestoreReport r = f.restore();
        CHECK(r.failed_count == 3);
        CHECK(r.failed[0] == 2 && r.failed[1] == 4 && r.failed[2] == 7);
        CHECK(r.first_error == ENODEV);
        CHECK(f.writes == 8);
        CHECK(f.chip[0] == f.saved[0] && f.chip[5] == f.saved[5] && f.chip[6] == f.saved[6]);
    }
    {   // More failures than the report lists: counted, first kMax indices kept.
        const int n = RestoreReport::kMax + 4;
        FakeRegs f(n);
        for (int i = 0; i < n; ++i) f.sticky[i] = true;
        const RestoreReport r = f.restore();
        CHECK(r.failed_count == n);
        CHECK(r.failed[RestoreReport::kMax - 1] == RestoreReport::kMax - 1);
    }
    {   // An empty snapshot is a successful no-op.
        FakeRegs f(0);
        const RestoreReport r = f.restore();
        CHECK(r.ok() && r.total == 0 && f.writes == 0);
    }
    return nxtest::report("esp876_restore");
}
