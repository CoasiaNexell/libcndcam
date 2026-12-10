// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Writing a set of saved register values back, and what did not hold.
//
// Kept apart from the transport so the rule can be tested without a device:
// every entry is written and read back even after one fails. Stopping at the
// first failure leaves the entries after it at whatever they held, which is
// the half-restored state this exists to avoid.
#include <cerrno>
#include <cstdint>

namespace cndcam {
namespace esp876 {

struct RestoreReport {
    static constexpr int kMax = 16;
    int total = 0;           // entries attempted
    int failed_count = 0;    // entries that did not hold
    int failed[kMax] = {};   // their indices, in order (the first kMax of them)
    int first_error = 0;     // errno of the first failure; EIO: read back differed
    bool ok() const { return failed_count == 0; }
};

// write(i) and read(i, value) return 0 or an errno; expected(i) is entry i's
// saved value.
template <class Write, class Read, class Expected>
RestoreReport restoreEach(int count, Write write, Read read, Expected expected) {
    RestoreReport r;
    r.total = count;
    for (int i = 0; i < count; ++i) {
        int err = write(i);
        if (err == 0) {
            std::uint8_t check = 0;
            err = read(i, check);
            if (err == 0 && check != expected(i)) err = EIO;
        }
        if (err == 0) continue;
        if (r.failed_count == 0) r.first_error = err;
        if (r.failed_count < RestoreReport::kMax) r.failed[r.failed_count] = i;
        ++r.failed_count;
    }
    return r;
}

}  // namespace esp876
}  // namespace cndcam
