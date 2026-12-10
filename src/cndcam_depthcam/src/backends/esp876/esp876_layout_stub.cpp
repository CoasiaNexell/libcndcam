// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "esp876_layout.hpp"

// Compiled when no private layout module is supplied, i.e. in any build made
// from the public repository alone. Everything reports absent, so the eSP876
// backend declines to open rather than half-working, and every other backend is
// unaffected. See esp876_layout.hpp on how to supply the layout.
namespace cndcam {
namespace esp876 {
namespace layout {

bool available() { return false; }
bool registerAccess(RegisterAccess&) { return false; }
bool registerAddress(Register, std::uint16_t&, bool&) { return false; }
bool buildPostProcessValue(bool, std::uint8_t, std::uint8_t&, bool&) { return false; }
bool postProcessEnabled(std::uint8_t) { return false; }
int interleaveSetup(const RegisterWrite**) { return 0; }
bool interleaveEnableValue(bool, std::uint8_t&) { return false; }
bool selectors(Selectors&) { return false; }
bool limits(Limits&) { return false; }
bool calibLayout(CalibLayout&) { return false; }
bool calibOffsetShift(const std::uint8_t*, std::size_t, int&) { return false; }
bool regionExtent(Region, std::uint32_t&, std::uint32_t&) { return false; }
bool buildRead(Region, std::uint32_t, int, std::uint8_t, std::uint8_t*) { return false; }
Status status(const std::uint8_t*, int) { return Status::kUnknown; }

} // namespace layout
} // namespace esp876
} // namespace cndcam
