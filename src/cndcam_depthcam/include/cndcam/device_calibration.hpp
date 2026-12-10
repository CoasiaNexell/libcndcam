// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Reading a camera module's own stereo calibration.
//
// An eSP876 module carries one in flash. It comes back in the same struct a
// calibration file and a GMSL module's EEPROM produce -- see
// CALIBRATION_FORMAT.md -- so a consumer does not care which of the three it
// got, only what it says and (through identity.source) where it came from.
//
// Reading needs no vendor SDK. It does need the layout module, without which
// the eSP876 backend cannot be opened either; see
// src/backends/esp876/esp876_layout.hpp.

#include "cndcam/export.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace cndcam {

// True when this build can read an eSP876's flash at all. False means no layout
// module was linked in, and readEsp876Calibration() will always decline.
CNDCAM_API bool esp876CalibrationAvailable();

// Read and decode the module's calibration block.
//
// `video_path` is the node owning the VideoControl interface -- the colour pin
// on these modules; the others answer ENOTTY. Pass an empty string to use the
// first eSP876 found.
//
// False when the device cannot be reached, the read fails, or the decoded block
// does not pass the consistency checks. It does not throw and does not touch
// `out` unless it succeeds.
//
// Lengths are metres, including the two that are easy to miss: P2[3] is
// fx * T[0] and Q[3][2] is 1/baseline_m. The block stores millimetres; the
// decoder converts.
CNDCAM_API bool readEsp876Calibration(const std::string& video_path,
                                      StereoRectifyParams& out);

// Decode a calibration block that has already been read -- a saved backup, say,
// or a block obtained some other way. Same decoder and same checks as the call
// above, which is what makes a backup verifiable without the camera present.
CNDCAM_API bool decodeEsp876CalibrationBlock(const std::vector<std::uint8_t>& block,
                                             StereoRectifyParams& out);

// Export the rectified camera model as parameters: fx, fy and a principal
// point for the frame the device is streaming, and nothing else.
//
// Separate from readEsp876Calibration() above by what it returns, not by who
// asks. That one hands back a whole stereo rig -- baseline, P2, Q -- and
// refuses a block whose parts disagree, because a rig that is wrong in one
// term produces a point cloud that looks plausible and is not. This returns a
// projection and carries no baseline, so the terms that decode refuses over
// are terms this one never hands out. The checks it skips are the checks about
// the parts it does not return.
//
// A module keeps one calibration log per output resolution -- a slot each --
// and the chip rectifies a mode with the slot made for its size. When one of
// the module's slots is for `frame_width`x`frame_height`, its projection comes
// back unchanged; otherwise the first slot is scaled and centre-cropped onto
// the frame given. On a CND110 every depth mode has a slot of its own.
//
// A second entry point earns its place because of what these blocks hold. In
// every slot measured so far P2[3] is computed from K's focal length rather
// than P1's, and in one of them the dimension field and K describe the
// calibrated frame while P1 describes the smaller one the chip emits. A rig
// assembled from parts in different frames is wrong and the full decode is
// right to decline it; the projection on its own is still well formed.
//
// The frame a slot's P1 was written for is not stated in the block; it is
// recovered from the principal point. `frame_width`/`frame_height` are what
// the device is streaming per eye; 0 returns the first slot in its own frame.
//
// False when the device cannot be reached, the read fails, or the principal
// point fits no frame the block could describe. `out` is untouched unless it
// succeeds.
CNDCAM_API bool readEsp876RectifiedIntrinsics(const std::string& video_path,
                                              int frame_width, int frame_height,
                                              Intrinsics& out);

// --- Calibration slots -------------------------------------------------------
//
// A module keeps one calibration per output resolution, a slot each: on a
// CND100 or CND110, slot 0 is 1280x960, 1 is 1280x720 and 2 is 640x480. The
// slots are separate solves -- K and T differ between them -- so each is a rig
// of its own rather than a crop of one solve. `video_path` is as for
// readEsp876Calibration(); empty means the first eSP876 found.

// The control node of the eSP876 whose USB serial contains `serial` -- the
// first one found when `serial` is empty. Node numbers move with every re-plug,
// so a serial is how one module is named across them.
CNDCAM_API bool findEsp876ControlNode(const std::string& serial, std::string& video_path);

// The slots this module holds, in order. A module calibrated for N resolutions
// fills 0..N-1. False when none can be read.
CNDCAM_API bool listEsp876CalibrationSlots(const std::string& video_path,
                                           std::vector<int>& slots);

// One slot's whole stereo rig, with the same checks as readEsp876Calibration().
// left.width is the input window K is written in; rect_width the rectified
// frame P1 is written in, when the two differ.
CNDCAM_API bool readEsp876SlotCalibration(const std::string& video_path, int slot,
                                          StereoRectifyParams& out);

// The rig of the slot made for a `width`x`height` depth frame, and which slot
// that was. False when no slot is made for that size: there is no nearest
// match, because a rig for another resolution produces depth that looks right
// and is not. readEsp876RectifiedIntrinsics() is the call that scales.
CNDCAM_API bool readEsp876CalibrationForFrame(const std::string& video_path, int width,
                                              int height, StereoRectifyParams& out,
                                              int* slot = nullptr);

// One slot's files exactly as stored, for a backup: the calibration log, the
// disparity table, the rectify table and the Y-offset table, Factory copies.
// A file the module does not keep comes back empty -- no module measured so far
// keeps a Y-offset table. False when the log itself cannot be read.
struct Esp876SlotFiles {
    int slot = -1;
    std::vector<std::uint8_t> log;
    std::vector<std::uint8_t> zd;
    std::vector<std::uint8_t> rectify;
    std::vector<std::uint8_t> yoffset;
};
CNDCAM_API bool readEsp876SlotFiles(const std::string& video_path, int slot,
                                    Esp876SlotFiles& out);

// The module's firmware build string, read from the module's string table in
// flash. `video_path` empty: the first module found. False when the layout
// module cannot say where the string is.
CNDCAM_API bool readEsp876FirmwareVersion(const std::string& video_path, std::string& out);

// The chip's firmware SRAM, `length` bytes from `address`. Diagnostics: nothing in this library needs a value from it.
CNDCAM_API bool readEsp876Sram(const std::string& video_path, std::uint16_t address,
                               std::size_t length, std::vector<std::uint8_t>& out);

// Write firmware SRAM. Volatile -- the module forgets
// it at the next reset -- but it is the firmware's working memory, so a write
// to an address whose meaning is not known can stop the module until it is
// re-plugged. Bytes sharing the last transfer chunk are read and written back
// unchanged; see esp876::FlashReader::writeSram().
CNDCAM_API bool writeEsp876Sram(const std::string& video_path, std::uint16_t address,
                                const std::vector<std::uint8_t>& data);

// Bring a camera model from the size it was calibrated at to the size a mode
// delivers.
//
// A module is calibrated once and streams several geometries: a CND110 is
// calibrated at 1920x1440 and streams 1280x720. The chip scales uniformly until
// the frame is covered and centre-crops the remainder -- 1920x1440 by 2/3 is
// 1280x960, cropped to 720 by dropping 120 rows at each edge.
//
// Uniform in both axes, so the scale is the larger of the two ratios and not
// each axis on its own: scaling them separately would stretch the image, and a
// focal length from a stretched model is wrong in a way that still looks like a
// focal length.
//
// False, leaving `intr` untouched, when the result puts the principal point far
// from the centre of the delivered frame -- that means the chip did something
// else and the caller should not pretend otherwise. Also false for
// non-positive sizes. True with nothing changed when the sizes already agree.
CNDCAM_API bool scaleIntrinsicsToStream(Intrinsics& intr, int calib_w, int calib_h,
                                        int stream_w, int stream_h);

} // namespace cndcam
