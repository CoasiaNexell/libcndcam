// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Synthetic USB/UVC descriptors: no device, private layout, or vendor values.
#include "check.hpp"
#include "backends/esp876/esp876_descriptor_win.hpp"

#include <algorithm>
#include <vector>

using cndcam::esp876::XuInfo;
using cndcam::esp876::detail::decodeXuDescriptor;

namespace {
constexpr std::uint8_t kGuid[16] = {
    0x11, 0x22, 0x33, 0x44, 0x55, 0x66, 0x77, 0x88,
    0x99, 0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff, 0x00};
constexpr std::size_t kXuAt = 9; // The interface descriptor precedes the XU.

std::vector<std::uint8_t> descriptor(int interface_number = 0, int unit = 7) {
    std::vector<std::uint8_t> bytes = {
        9, 4, static_cast<std::uint8_t>(interface_number), 0, 0, 0x0e, 1, 0, 0};
    std::vector<std::uint8_t> xu(26, 0);
    xu[0] = 26; // bLength
    xu[1] = 0x24; // CS_INTERFACE
    xu[2] = 0x06; // VC_EXTENSION_UNIT
    xu[3] = static_cast<std::uint8_t>(unit);
    std::copy(kGuid, kGuid + 16, xu.begin() + 4);
    xu[20] = 3; // bNumControls
    xu[21] = 1; // bNrInPins
    xu[22] = 1; // baSourceID[0]
    xu[23] = 1; // bControlSize
    xu[24] = 5; // bmControls[0]
    bytes.insert(bytes.end(), xu.begin(), xu.end());
    return bytes;
}

bool decode(const std::vector<std::uint8_t>& bytes, XuInfo& out, int interface_number = 0) {
    return decodeXuDescriptor(bytes.data(), bytes.size(), kGuid, interface_number, out);
}

bool rejected(const std::vector<std::uint8_t>& bytes, int interface_number = 0) {
    XuInfo out;
    return !decode(bytes, out, interface_number) && !out.descriptor_read;
}

} // namespace

NXTEST_CASE(esp876_descriptor) {
    auto bytes = descriptor();
    XuInfo out;
    CHECK(decode(bytes, out) && out.descriptor_read);
    CHECK(out.unit_id == 7 && out.num_controls == 3 && out.control_size == 1);
    CHECK(out.bm_controls[0] == 5 && out.bm_controls[1] == 0);
    CHECK(out.guid == "44332211-6655-8877-99aa-bbccddeeff00");

    // Choose the requested VideoControl interface, even with the same GUID.
    auto other = descriptor(2, 9);
    bytes.insert(bytes.end(), other.begin(), other.end());
    CHECK(decode(bytes, out, 2) && out.unit_id == 9);
    CHECK(rejected(bytes, 3));

    // Skip unrelated extension units and class-specific audio descriptors.
    bytes = descriptor();
    bytes[kXuAt + 4] ^= 1; // Another XU GUID.
    other = descriptor(0, 8);
    bytes.insert(bytes.end(), other.begin(), other.end());
    CHECK(decode(bytes, out) && out.unit_id == 8);
    bytes = descriptor();
    bytes[5] = 1; // Audio interface class.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes[0] = 0; // A descriptor cannot have zero length.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes.pop_back(); // Truncated XU descriptor.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes[kXuAt] = 3; // Too short for the fixed XU fields.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes[kXuAt + 21] = 255; // bNrInPins points beyond the descriptor.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes[kXuAt + 23] = 2; // bControlSize disagrees with bLength.
    CHECK(rejected(bytes));

    bytes = descriptor();
    bytes.resize(kXuAt + 34);
    bytes[kXuAt] = 34;
    bytes[kXuAt + 23] = 9; // Valid length, but bitmap exceeds XuInfo storage.
    CHECK(rejected(bytes));

    out = {};
    CHECK(!decodeXuDescriptor(nullptr, 0, kGuid, 0, out));
    CHECK(!decodeXuDescriptor(bytes.data(), bytes.size(), nullptr, 0, out));
    return nxtest::report("esp876_descriptor");
}
