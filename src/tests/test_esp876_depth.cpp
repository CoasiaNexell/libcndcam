// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Validates the eSP876 depth decode against the worked examples in the vendor's
// "Depth and ZD Table format" note, which is the only independent check
// available for these formats short of hardware.
#include "check.hpp"
#include "backends/esp876/esp876_depth.hpp"

#include <cstring>
#include <vector>

using namespace cndcam::esp876;

namespace {

// A ZD table with the note's two documented entries populated:
//   ZD[8]    -> 0x4000 = 16384 mm   (the D8 example, disparity 1 << 3)
//   ZD[602]  -> 0x01AA = 426 mm     (the D11 example, 0x25A)
// Entries are 14-bit BIG-endian, unlike the pixel formats.
std::vector<std::uint8_t> makeZdTable() {
    std::vector<std::uint8_t> zd(kZdTableBytes, 0);
    zd[8 * 2] = 0x40;      zd[8 * 2 + 1] = 0x00;
    zd[602 * 2] = 0x01;    zd[602 * 2 + 1] = 0xAA;
    return zd;
}

// Z14: "First pixel value :0111(Hex) -> 273(Dec) => Distance is 273mm",
// "Second pixel : 01EB(Hex)->491(Dec)". The buffer reads 11 01 EB 01, so the
// low byte comes first.
void testZ14WorkedExample() {
    const std::uint8_t px[] = {0x11, 0x01, 0xEB, 0x01};
    CHECK(decodeZ14Pixel(px) == 273);
    CHECK(decodeZ14Pixel(px + 2) == 491);

    std::uint16_t out[2] = {0, 0};
    // false: this is a format check on two bytes, not a device frame, so the
    // counter region does not apply.
    CHECK(decodeDepthToZ16(px, sizeof(px), DepthFormat::kZ14, 2, 1, nullptr, out, false));
    CHECK(out[0] == 273);
    CHECK(out[1] == 491);
}

// Only 14 of the 16 bits are distance, so the top two must be masked off rather
// than inflating the reading.
void testZ14MasksTopBits() {
    const std::uint8_t px[] = {0xFF, 0xFF};
    CHECK(decodeZ14Pixel(px) == 0x3FFF);   // 16383, not 65535
}

// D11: "First pixel value :25A(Hex) -> 602(Dec) ... ZD[2x602=1204][1205]=0x01AA
// => 426mm". Two bytes, low byte first, top five bits zero.
void testD11WorkedExample() {
    const std::vector<std::uint8_t> zd = makeZdTable();
    const std::uint8_t px[] = {0x5A, 0x02};
    CHECK(decodeD11Disparity(px) == 602);

    std::uint16_t out = 0;
    CHECK(decodeDepthToZ16(px, sizeof(px), DepthFormat::kD11, 1, 1, zd.data(), &out, false));
    CHECK(out == 426);
}

void testD11MasksTopBits() {
    const std::uint8_t px[] = {0xFF, 0xFF};
    CHECK(decodeD11Disparity(px) == 0x07FF);   // 2047, the table's last index
}

// D8: a one-byte code is shifted left three to reach the 11-bit disparity it
// stands for, so the stored 0x01 means disparity 8 and indexes the table's
// entry 8. The table this test builds puts a known value there.
void testD8WorkedExample() {
    const std::vector<std::uint8_t> zd = makeZdTable();
    const std::uint8_t px[] = {0x01};
    CHECK(decodeD8Disparity(px) == 8);

    std::uint16_t out = 0;
    CHECK(decodeDepthToZ16(px, sizeof(px), DepthFormat::kD8, 1, 1, zd.data(), &out, false));
    CHECK(out == 16384);
}

// Disparity 0 is the chip's "unknown" -- a dead zone, a smooth surface, or a
// point it could not resolve. It must stay invalid rather than becoming
// whatever ZD[0] happens to hold.
void testDisparityZeroStaysInvalid() {
    std::vector<std::uint8_t> zd = makeZdTable();
    zd[0] = 0x12; zd[1] = 0x34;            // a non-zero ZD[0], to prove it is not used
    const std::uint8_t d11[] = {0x00, 0x00};
    const std::uint8_t d8[] = {0x00};
    std::uint16_t out = 0xFFFF;
    CHECK(decodeDepthToZ16(d11, sizeof(d11), DepthFormat::kD11, 1, 1, zd.data(), &out, false));
    CHECK(out == 0);
    out = 0xFFFF;
    CHECK(decodeDepthToZ16(d8, sizeof(d8), DepthFormat::kD8, 1, 1, zd.data(), &out, false));
    CHECK(out == 0);
}

// ZD entries are big-endian, the opposite of the pixel formats.
void testZdLookupIsBigEndian() {
    std::vector<std::uint8_t> zd(kZdTableBytes, 0);
    zd[10] = 0x01; zd[11] = 0x02;          // entry 5
    CHECK(zdLookup(zd.data(), 5) == 0x0102);
    CHECK(zdLookup(zd.data(), kZdTableEntries) == 0);   // out of range
    CHECK(zdLookup(nullptr, 5) == 0);
}

// The 0xF0 byte decides the payload format, so the mapping has to be right or
// the decode is applied to the wrong bytes.
void testModeToFormat() {
    CHECK(depthFormatOf(DepthMode::kZ14Rectified) == DepthFormat::kZ14);
    CHECK(depthFormatOf(DepthMode::kZ14Raw) == DepthFormat::kZ14);
    CHECK(depthFormatOf(DepthMode::kZ14RectInterleave) == DepthFormat::kZ14);
    CHECK(depthFormatOf(DepthMode::kZ14RectInterleaveHalf) == DepthFormat::kZ14);
    CHECK(depthFormatOf(DepthMode::kD11Rectified) == DepthFormat::kD11);
    CHECK(depthFormatOf(DepthMode::kD11RectInterleaveHalf) == DepthFormat::kD11);
    CHECK(depthFormatOf(DepthMode::kColorOnlyRaw) == DepthFormat::kNone);
    CHECK(depthFormatOf(DepthMode::kColorOnlyRectified) == DepthFormat::kNone);

    CHECK(!depthModeIsInterleaved(DepthMode::kZ14Rectified));
    CHECK(depthModeIsInterleaved(DepthMode::kZ14RectInterleave));
    CHECK(depthModeIsInterleaved(DepthMode::kD11RectInterleaveHalf));

    CHECK(depthBytesPerPixel(DepthFormat::kZ14) == 2);
    CHECK(depthBytesPerPixel(DepthFormat::kD11) == 2);
    CHECK(depthBytesPerPixel(DepthFormat::kD8) == 1);
    CHECK(depthBytesPerPixel(DepthFormat::kNone) == 0);
}

// A short buffer or a missing ZD table must be refused, not read past.
void testRejectsBadArguments() {
    const std::vector<std::uint8_t> zd = makeZdTable();
    const std::uint8_t px[] = {0x11, 0x01};
    std::uint16_t out[4] = {0};
    CHECK(!decodeDepthToZ16(px, sizeof(px), DepthFormat::kZ14, 2, 1, nullptr, out, false));
    CHECK(!decodeDepthToZ16(px, sizeof(px), DepthFormat::kD11, 1, 1, nullptr, out, false));
    CHECK(!decodeDepthToZ16(nullptr, 4, DepthFormat::kZ14, 1, 1, nullptr, out, false));
    CHECK(!decodeDepthToZ16(px, sizeof(px), DepthFormat::kZ14, 0, 1, nullptr, out, false));
    CHECK(!decodeDepthToZ16(px, sizeof(px), DepthFormat::kNone, 1, 1, zd.data(), out, false));
}

// The counter is the least-significant bit of each of the first 16 bytes, byte
// 0 being the LSB. This is the note's own example, which decodes to 430.
void testFrameCounterWorkedExample() {
    const std::uint8_t f[16] = {0x52, 0x81, 0x53, 0x87, 0x52, 0x81, 0x54, 0x87,
                                0x55, 0x80, 0x54, 0x86, 0x54, 0x80, 0x52, 0x86};
    CHECK(frameCounterFromRaw(f, sizeof(f)) == 430);
    CHECK(frameCounterFromRaw(f, 15) == 0);      // too short to hold a counter
    CHECK(frameCounterFromRaw(nullptr, 16) == 0);
}

// The frame counter overwrites the LSB of each of the first 16 bytes, so the
// pixels it lands in carry destroyed data and must come back invalid. Measured
// on a G100+: with a truly-zero first pixel, counter 1 makes it read 1 mm and
// counter 2 makes it read 256 mm -- values downstream code would treat as real
// depth. They cannot be repaired, because masking the LSBs off also clears
// bit 8 and would turn a true 500 mm into 244 mm.
void testFrameCounterPixelsAreInvalidated() {
    CHECK(frameCounterPixels(DepthFormat::kZ14) == 8);    // 16 bytes / 2
    CHECK(frameCounterPixels(DepthFormat::kD11) == 8);
    CHECK(frameCounterPixels(DepthFormat::kD8) == 16);    // 16 bytes / 1
    CHECK(frameCounterPixels(DepthFormat::kNone) == 0);

    // Ten Z14 pixels all reading a valid 500 mm. The first eight must be
    // dropped regardless, and the rest must survive untouched.
    std::vector<std::uint8_t> src(10 * 2);
    for (int i = 0; i < 10; ++i) { src[i * 2] = 0xF4; src[i * 2 + 1] = 0x01; }  // 0x01F4
    std::uint16_t out[10];
    std::memset(out, 0xAB, sizeof(out));
    CHECK(decodeDepthToZ16(src.data(), src.size(), DepthFormat::kZ14, 10, 1, nullptr, out));
    for (int i = 0; i < 8; ++i) CHECK(out[i] == 0);
    CHECK(out[8] == 500);
    CHECK(out[9] == 500);

    // The counter's own bit patterns, which is what produced the phantom
    // readings on hardware: a 1 in the low byte and a 1 in the high byte.
    std::vector<std::uint8_t> bogus(9 * 2, 0);
    bogus[0] = 0x01;   // counter bit 0 -> would decode as 1 mm
    bogus[1] = 0x01;   // counter bit 1 -> would decode as 256 mm
    bogus[16] = 0x2C; bogus[17] = 0x01;   // pixel 8, a real 300 mm
    std::uint16_t out2[9] = {0};
    CHECK(decodeDepthToZ16(bogus.data(), bogus.size(), DepthFormat::kZ14, 9, 1, nullptr, out2));
    CHECK(out2[0] == 0);      // not 257
    CHECK(out2[8] == 300);    // the first real pixel is unaffected

    // The default must be on, so a capture path that forgets the argument is
    // still safe. Asking for the format-only behaviour lets the value through.
    std::uint16_t out3 = 0;
    CHECK(decodeDepthToZ16(bogus.data(), 2, DepthFormat::kZ14, 1, 1, nullptr, &out3, false));
    CHECK(out3 == 257);       // what the counter fabricated, visible only opt-in
}

// A frame shorter than the counter region must still be handled, not walked off.
void testFrameCounterPixelsClampToFrame() {
    const std::uint8_t src[4] = {0xF4, 0x01, 0xF4, 0x01};
    std::uint16_t out[2] = {0xAAAA, 0xAAAA};
    CHECK(decodeDepthToZ16(src, sizeof(src), DepthFormat::kZ14, 2, 1, nullptr, out));
    CHECK(out[0] == 0);
    CHECK(out[1] == 0);
}

} // namespace

NXTEST_CASE(esp876_depth) {
    testZ14WorkedExample();
    testZ14MasksTopBits();
    testD11WorkedExample();
    testD11MasksTopBits();
    testD8WorkedExample();
    testDisparityZeroStaysInvalid();
    testZdLookupIsBigEndian();
    testModeToFormat();
    testRejectsBadArguments();
    testFrameCounterWorkedExample();
    testFrameCounterPixelsAreInvalidated();
    testFrameCounterPixelsClampToFrame();
    return nxtest::report("esp876_depth");
}
