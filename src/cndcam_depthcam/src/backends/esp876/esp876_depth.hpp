// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// eSP876 depth payload decoding.
//
// The chip emits depth in one of three formats, selected by the byte written to
// the depth-format register (see esp876_layout.hpp). They are not
// interchangeable:
//
//   Z14  2 bytes/px, 14-bit distance in millimetres. Decodes on its own.
//   D11  2 bytes/px, 11-bit disparity. Needs the unit's ZD table to become mm.
//   D8   1 byte/px, 8-bit disparity, which is an 11-bit disparity with its low
//        three bits dropped -- the value is shifted left by 3 before lookup.
//        Half the bandwidth of the other two, and 8x coarser.
//
// Z14 carries no more information than D11: the chip produces it by looking
// D11 up in the same 2048-entry ZD table, so its 1 mm steps are a finer
// *representation* of the same disparity quantization, not finer measurement.
// What Z14 buys is that the host needs no ZD table, and therefore no per-unit
// calibration provisioning and no flash access.
//
// Header-only and dependency-free so it can be unit tested without hardware,
// following nsdnet_input_pack.hpp.
#include <algorithm>
#include <cstddef>
#include <cstdint>

namespace cndcam {
namespace esp876 {

// The byte written to the depth-format register, which selects the whole output
// configuration. Take it from the row of the shipped mode table you are opening
// rather than composing one.
//
// The register they are written to lives in the layout module.
//
// Three properties are encoded in each value, and all three change how the
// payload must be handled:
//
//   format      Z14 = 2 bytes/px of distance in mm, decodes alone.
//               D11 = 2 bytes/px of 11-bit disparity, needs the unit's ZD table.
//   rectified   Rectified output is already epipolar-aligned and undistorted, so
//               it pairs with the rectified colour stream and needs no further
//               warping. Raw output is not, and its disparity does not
//               correspond to the colour image pixel-for-pixel.
//   layout      Two independent UVC pins (colour on one node, depth on another,
//               matched by the embedded frame counter), or interleaved -- one
//               stream carrying colour and depth in alternating frames.
//
// One absence worth knowing, verified against the module's own mode table: the
// 8-bit disparity format is not selectable on this module, so no enumerator
// below offers it. The decoder further down implements D8 anyway, because it is
// cheap and other eSP876 modules may expose it.
enum class DepthMode : std::uint8_t {
    // Depth off, raw colour. The depth pin produces nothing; the colour stream
    // is unrectified sensor output.
    kColorOnlyRaw = 0,

    // Z14, rectified, two independent pins. 2 bytes/px of millimetre distance,
    // no ZD table, aligned to the rectified colour stream. The most common Z14
    // mode and the default this backend opens.
    kZ14Rectified = 2,

    // D11, rectified, two independent pins. 2 bytes/px of 11-bit disparity;
    // needs the ZD table to reach millimetres. Choose this over Z14 only when
    // raw disparity is wanted, or when a row has no Z14 variant -- and some
    // resolution/fps combinations have none.
    kD11Rectified = 4,

    // Depth off, rectified colour. Colour is undistorted and aligned but no
    // depth is produced. What CndUsbStereoSource uses for a hardware-rectified
    // stereo pair.
    kColorOnlyRectified = 5,

    // Z14, raw (unrectified), two independent pins. Distance in millimetres,
    // but computed on unrectified images, so it does not register against a
    // rectified colour frame.
    kZ14Raw = 7,

    // D11, raw (unrectified), two independent pins.
    kD11Raw = 9,

    // Z14, rectified, interleaved: colour and depth alternate as frames of a
    // SINGLE stream, so one node delivers both and consecutive buffers are not
    // the same kind. The frame counter is what tells them apart. Not implemented
    // here -- it needs a different grab loop.
    kZ14RectInterleave = 18,

    // D11, rectified, interleaved.
    kD11RectInterleave = 20,

    // As kZ14RectInterleave, but at the depth-scale-down resolution: the depth
    // stream is HALF the height of the colour stream, so the two cannot be
    // indexed with the same coordinates without scaling.
    kZ14RectInterleaveHalf = 50,

    // As kD11RectInterleave at depth-scale-down (half height).
    kD11RectInterleaveHalf = 52,
};

// Payload format a mode produces, which is what decides the decode.
enum class DepthFormat { kNone, kZ14, kD11, kD8 };

inline DepthFormat depthFormatOf(DepthMode mode) {
    switch (mode) {
        case DepthMode::kZ14Rectified:
        case DepthMode::kZ14Raw:
        case DepthMode::kZ14RectInterleave:
        case DepthMode::kZ14RectInterleaveHalf:
            return DepthFormat::kZ14;
        case DepthMode::kD11Rectified:
        case DepthMode::kD11Raw:
        case DepthMode::kD11RectInterleave:
        case DepthMode::kD11RectInterleaveHalf:
            return DepthFormat::kD11;
        case DepthMode::kColorOnlyRaw:
        case DepthMode::kColorOnlyRectified:
            return DepthFormat::kNone;
    }
    return DepthFormat::kNone;
}

inline bool depthModeIsInterleaved(DepthMode mode) {
    return mode == DepthMode::kZ14RectInterleave || mode == DepthMode::kD11RectInterleave ||
           mode == DepthMode::kZ14RectInterleaveHalf || mode == DepthMode::kD11RectInterleaveHalf;
}

// Depth-scale-down modes deliver a depth stream half the height of the colour
// stream, so a caller cannot index the two with the same coordinates.
inline bool depthModeIsHalfHeight(DepthMode mode) {
    return mode == DepthMode::kZ14RectInterleaveHalf || mode == DepthMode::kD11RectInterleaveHalf;
}

// Rectified output is epipolar-aligned and undistorted and therefore registers
// against the rectified colour frame; raw output does not.
inline bool depthModeIsRectified(DepthMode mode) {
    switch (mode) {
        case DepthMode::kZ14Rectified:
        case DepthMode::kD11Rectified:
        case DepthMode::kColorOnlyRectified:
        case DepthMode::kZ14RectInterleave:
        case DepthMode::kD11RectInterleave:
        case DepthMode::kZ14RectInterleaveHalf:
        case DepthMode::kD11RectInterleaveHalf:
            return true;
        case DepthMode::kColorOnlyRaw:
        case DepthMode::kZ14Raw:
        case DepthMode::kD11Raw:
            return false;
    }
    return false;
}

inline int depthBytesPerPixel(DepthFormat f) {
    switch (f) {
        case DepthFormat::kZ14:
        case DepthFormat::kD11: return 2;
        case DepthFormat::kD8:  return 1;
        case DepthFormat::kNone: return 0;
    }
    return 0;
}

// The ZD table: 2048 entries for an 11-bit disparity, two bytes each, so 4096
// bytes. Entries are 14-bit BIG-endian millimetres -- note the disagreement
// with the pixel formats, which are little-endian. Entry 0 is the distance for
// disparity 0, which the chip uses to mean "unknown": a dead zone, a smooth
// surface, or a point whose disparity could not be resolved.
//
// What the table actually contains, read off a G100+ and fitted over all 2029
// non-saturated entries:
//
//     z_mm(code) = 8 * fx * B / (code - 1)
//
// with fx and B this unit's own rectified focal length and baseline (587.4132 px
// and 59.8556 mm, so fx*B = 35160 mm*px). The fit is exact: K / (fx*B) came out
// 8.0000, K itself 281280 against 8*fx*B = 281280, difference 0.000%, and the
// residuals are +-0.356% at worst with a median of 0.000% -- which is just the
// 1 mm integer rounding of each entry. So the table is a pure derivation from
// the unit's calibration, not an independent per-module measurement. This unit
// also reports depth_comp_pars {0, 0}, i.e. no programmed disparity
// compensation, so there is no extra correction hiding in it either.
//
// Two things follow.
//
// It is PER CAMERA. fx and B come from that module's factory stereo
// calibration -- its lenses and its mounting -- so two modules of the same
// model get different tables, differing exactly as much as their fx*B differs.
// One table cannot be shipped for all units. (How large that spread is across
// modules is unmeasured here: only one camera was available.)
//
// And it can be reconstructed without reading flash. Given a rectification
// YAML for the unit, the formula above reproduces the flash table to rounding,
// which is a far easier route than an XU flash read for provisioning the
// disparity formats.
//
// The factor of 8 also explains D8, which had been taken on faith: the 11-bit
// code is a SUB-PIXEL disparity in units of 1/8 px, so dropping the low three
// bits is exactly a conversion to whole pixels, and the vendor's "shift left by
// 3 before lookup" restores the scale rather than being an arbitrary rule. The
// -1 is the invalid code being reserved: code 1 is disparity 0, not code 0.
constexpr std::size_t kZdTableEntries = 2048;
constexpr std::size_t kZdTableBytes = kZdTableEntries * 2;

inline std::uint16_t zdLookup(const std::uint8_t* zd_table, std::uint16_t disparity_11bit) {
    if (!zd_table || disparity_11bit >= kZdTableEntries) return 0;
    const std::size_t i = static_cast<std::size_t>(disparity_11bit) * 2;
    return static_cast<std::uint16_t>((zd_table[i] << 8) | zd_table[i + 1]);  // big-endian
}

// Z14: two little-endian bytes per pixel, already millimetres, 14 bits used.
// The byte order is our measurement, not an assumption: decoding a frame both
// ways and comparing neighbour differences separates them by 25x, because the
// wrong order destroys local smoothness. See the probe tool's endianness check.
inline std::uint16_t decodeZ14Pixel(const std::uint8_t* p) {
    return static_cast<std::uint16_t>((p[0] | (p[1] << 8)) & 0x3FFF);
}

// D11: two little-endian bytes per pixel, 11 bits used, top five zero. The
// value indexes the ZD table directly.
inline std::uint16_t decodeD11Disparity(const std::uint8_t* p) {
    return static_cast<std::uint16_t>((p[0] | (p[1] << 8)) & 0x07FF);
}

// D8: one byte per pixel, shifted left three to reach the 11-bit disparity the
// ZD table is indexed by.
inline std::uint16_t decodeD8Disparity(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0] << 3);
}

// Pixels destroyed by the embedded frame counter at the start of every frame.
//
// The counter overwrites the least-significant bit of each of the first 16
// bytes, so for a 2-byte format it lands in the first 8 pixels, two bits per
// pixel. Measured on a G100+ with a scene whose first pixels are all invalid:
//   counter 0 -> pixel 0 = 0     counter 2 -> pixel 0 = 256
//   counter 1 -> pixel 0 = 1     counter 3 -> pixel 0 = 257
//   counter 4 -> pixel 1 = 1     counter 5 -> pixels 0 and 1 = 1
// One of the two bits is the low byte's LSB (worth 1 mm) and the other is the
// high byte's LSB (worth 256 mm).
//
// These pixels cannot be repaired. The counter *overwrites* the original bits
// rather than adding to them, so masking the LSBs off does not recover the
// value -- it clears bit 8 as well, turning a true 500 mm into 244 mm. The only
// correct treatment is to mark them invalid, which costs 8 pixels of 921600 and
// prevents a frame's first pixels from reporting a phantom 1 mm or 256 mm
// reading that downstream code would take for real depth.
//
// The chip's documentation raises the LSB overwrite only as a caveat for
// byte-for-byte comparisons against sensor output. For depth it is a
// correctness issue.
inline std::size_t frameCounterPixels(DepthFormat format) {
    const int bpp = depthBytesPerPixel(format);
    return bpp > 0 ? static_cast<std::size_t>(16 / bpp) : 0;
}

// Convert one depth frame to Z16 millimetres, which is what Frame::depth
// carries. `zd_table` may be null for Z14 and must be a kZdTableBytes buffer
// for D11/D8. Disparity 0 becomes 0, i.e. invalid, preserving the chip's own
// "unknown" marking.
//
// `src_is_frame_start` says whether `src` points at the first byte of a frame
// as the device delivered it, in which case the pixels the embedded counter
// overwrote are marked invalid too -- see frameCounterPixels(). It defaults to
// true because that is what a capture path always passes, and the failure modes
// are asymmetric: forgetting it lets a phantom 1 mm or 256 mm reading through as
// real depth, whereas setting it on a buffer that is not frame-aligned only
// costs eight leading pixels. Pass false to decode a sub-region or a synthetic
// buffer, where no counter is present.
//
// Returns false on a size or argument mismatch.
inline bool decodeDepthToZ16(const std::uint8_t* src, std::size_t src_size, DepthFormat format,
                             int width, int height, const std::uint8_t* zd_table,
                             std::uint16_t* dst, bool src_is_frame_start = true) {
    if (!src || !dst || width <= 0 || height <= 0) return false;
    const int bpp = depthBytesPerPixel(format);
    if (bpp == 0) return false;
    const std::size_t need = static_cast<std::size_t>(width) * height * bpp;
    if (src_size < need) return false;
    if (format != DepthFormat::kZ14 && !zd_table) return false;

    const std::size_t count = static_cast<std::size_t>(width) * height;
    const std::size_t counter_pixels =
        src_is_frame_start ? std::min(frameCounterPixels(format), count) : 0;
    for (std::size_t i = 0; i < counter_pixels; ++i) dst[i] = 0;
    for (std::size_t i = counter_pixels; i < count; ++i) {
        const std::uint8_t* p = src + i * bpp;
        switch (format) {
            case DepthFormat::kZ14:
                dst[i] = decodeZ14Pixel(p);
                break;
            case DepthFormat::kD11: {
                const std::uint16_t d = decodeD11Disparity(p);
                dst[i] = d ? zdLookup(zd_table, d) : 0;
                break;
            }
            case DepthFormat::kD8: {
                const std::uint16_t d = decodeD8Disparity(p);
                dst[i] = d ? zdLookup(zd_table, d) : 0;
                break;
            }
            case DepthFormat::kNone:
                return false;
        }
    }
    return true;
}

// Decode the 16-bit frame counter the chip embeds in the least-significant bit
// of each of the first 16 bytes of a raw (non-MJPEG) frame: byte i's LSB is bit
// i of the counter, byte 0 being the LSB. No bytes are appended and no row is
// reserved, so buffer sizes are unaffected -- width * height * bytes-per-pixel
// stays correct. What it does mean is that the first 16 bytes have had their
// LSBs overwritten, which matters only if the payload is ever compared
// byte-for-byte against raw sensor output.
//
// This is how the two-node modes are synchronised: the colour and depth pins are
// independent UVC streams, and matching counters is what says two dequeued
// buffers belong to the same instant. Verified on a G100+, where consecutive
// frames read 0, 1, 2, 3 on both pins simultaneously.
//
// An MJPEG colour stream differs -- bytes 6-7 carry a plain big-endian counter
// with no bit-level embedding -- but the depth path is never MJPEG.
inline std::uint16_t frameCounterFromRaw(const std::uint8_t* frame, std::size_t size) {
    if (!frame || size < 16) return 0;
    std::uint16_t counter = 0;
    for (int i = 0; i < 16; ++i)
        counter |= static_cast<std::uint16_t>(frame[i] & 1u) << i;
    return counter;
}

} // namespace esp876
} // namespace cndcam
