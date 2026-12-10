// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Reading and writing the stereo calibration file, in the schema
// CALIBRATION_FORMAT.md defines, and turning one of its modes into the
// per-resolution StereoRectifyParams the rectifier consumes. The model itself is
// in cndcam/stereo_calibration.hpp, in core, because an eSP876 module's flash
// produces a StereoRectifyParams too and that path does not build this library.

#include "cndcam/export.hpp"
#include "cndcam/stereo_calibration.hpp"

#include <cstddef>
#include <string>

namespace cndcam {

// Reads a calibration file. Returns false, leaving `out` untouched and saying
// why in `why` when given, if the document is not this schema or breaks one of
// the rules in CALIBRATION_FORMAT.md section 6.
CNDCAM_API bool loadStereoCalibrationYaml(const std::string& path, StereoCalibration& out,
                                          std::string* why = nullptr);

// The same, for a document already in memory -- the text read out of an EEPROM.
CNDCAM_API bool parseStereoCalibrationYaml(const std::string& text, StereoCalibration& out,
                                           std::string* why = nullptr);

// Writes the schema. Refuses (returns false / empty) a calibration that would
// not load back, so nothing this writes can be rejected by its own reader.
CNDCAM_API bool saveStereoCalibrationYaml(const std::string& path, const StereoCalibration& cal,
                                          std::string* why = nullptr);
CNDCAM_API std::string emitStereoCalibrationYaml(const StereoCalibration& cal,
                                                 std::string* why = nullptr);

// The rules a file must satisfy, applied to a calibration in memory.
CNDCAM_API bool validateStereoCalibration(const StereoCalibration& cal, std::string* why = nullptr);

// Which mode to open. Zero / -1 fields match anything. A camera opening a
// sensor mode knows all of them: the mode number, the window the driver reads,
// and the size it wants out.
struct CalibrationModeQuery {
    int sensor_mode = -1;
    int read_x = -1, read_y = -1;
    int read_w = 0, read_h = 0;
    int out_w = 0, out_h = 0;
};

constexpr int kNoCalibrationMode = -1;
constexpr int kAmbiguousCalibrationMode = -2;

// Index of the one mode matching `query`, kNoCalibrationMode when none does and
// kAmbiguousCalibrationMode when more than one does. There is no nearest match:
// a calibration for another resolution looks fine in the image and is wrong.
CNDCAM_API int findCalibrationMode(const StereoCalibration& cal, const CalibrationModeQuery& query);

// Mode `index` of `cal` as runtime parameters: K moved by the window offset,
// P1/P2/Q built from the mode's rectified frame and R2*T. Plain arithmetic --
// the result equals the per-resolution file the producer would have written.
CNDCAM_API bool expandCalibrationMode(const StereoCalibration& cal, std::size_t index,
                                      StereoRectifyParams& out);

// findCalibrationMode + expandCalibrationMode, with a reason when it fails
// that lists the modes the file does carry.
CNDCAM_API bool selectStereoRectifyParams(const StereoCalibration& cal,
                                          const CalibrationModeQuery& query,
                                          StereoRectifyParams& out, std::string* why = nullptr);

// The mode of `cal` that expands to `params` -- the same window, the same
// rectified frame and the same rectification, correction included -- or
// kNoCalibrationMode. For asking whether a document is the one a stream is
// being rectified with before writing anything over it.
CNDCAM_API int findCalibrationModeOf(const StereoCalibration& cal, const StereoRectifyParams& params);

// "1920x1440 [mode 2, read 40,30 1920x1440, qc pass]; ..." for messages.
CNDCAM_API std::string describeCalibrationModes(const StereoCalibration& cal);

// Name <-> enum for the distortion_model key. toString never returns empty.
CNDCAM_API const char* toString(DistortionModel model);
CNDCAM_API bool parseDistortionModel(const std::string& name, DistortionModel& out);

} // namespace cndcam
