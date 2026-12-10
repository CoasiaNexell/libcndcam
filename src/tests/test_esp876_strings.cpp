// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// The module's string table: a USB string-descriptor chain inside the flash
// block Region::kDeviceStrings reads. The block below is shaped like a CND110's
// -- a header of its own first, then the language-ID descriptor and the strings
// -- so the decoder is held to finding the chain rather than to an offset.
#include "check.hpp"
#include "backends/esp876/esp876_flash.hpp"

#include <string>
#include <vector>

using namespace cndcam::esp876;

namespace {

void addString(std::vector<std::uint8_t>& b, const std::string& s) {
    b.push_back(static_cast<std::uint8_t>(2 + 2 * s.size()));
    b.push_back(3);
    for (char c : s) { b.push_back(static_cast<std::uint8_t>(c)); b.push_back(0); }
}

}  // namespace

NXTEST_CASE(esp876_strings) {
    std::vector<std::uint8_t> block = {0x75, 0x23, 0x10, 0xd1, 0x00, 0x00, 0x15, 'A', 'R', '0'};
    block.resize(0x36, 0);
    block.push_back(0x06);
    block.insert(block.end(), {0x04, 0x03, 0x09, 0x04});   // language IDs: en-US
    addString(block, "CoAsia");
    addString(block, "CoAsia Nexell Depth Camera CND110");
    addString(block, "8102ECAE600002");
    addString(block, "CoAsia Nexell Depth Camera CND110");
    addString(block, "");
    addString(block, "AR0130_Parallel_Etron");
    addString(block, "Coco-ES-B01-3LU-B20-005");
    block.resize(1024, 0);

    const std::vector<std::string> s = decodeDeviceStrings(block);
    CHECK(s.size() == 8);
    if (s.size() == 8) {
        CHECK(s[0].empty());
        CHECK(s[1] == "CoAsia");
        CHECK(s[3] == "8102ECAE600002");
        CHECK(s[5].empty());
        CHECK(s[7] == "Coco-ES-B01-3LU-B20-005");
    }

    // No chain at all -- a blank or mis-addressed read -- gives nothing, not garbage.
    CHECK(decodeDeviceStrings(std::vector<std::uint8_t>(1024, 0)).empty());
    CHECK(decodeDeviceStrings(std::vector<std::uint8_t>(1024, 0xFF)).empty());

    // A descriptor claiming to run past the block ends the chain there.
    std::vector<std::uint8_t> cut = {0x04, 0x03, 0x09, 0x04, 0x40, 0x03, 'x', 0};
    const auto c = decodeDeviceStrings(cut);
    CHECK(c.size() == 1);

    return nxtest::report("esp876_strings");
}
