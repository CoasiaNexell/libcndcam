// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// Where a camera module keeps its own calibration, and one interface over the
// kinds of place there are.
//
// Two kinds, told apart by how the module stores it rather than by product:
//
//   Esp876Flash   CND100, CND110   the eSP876's flash, one calibration slot per
//                                  output resolution, each a separate solve.
//                                  Read over the kernel's UVC Extension Unit,
//                                  no vendor SDK. Not written: how the chip's
//                                  rectify table is generated is not known.
//   GmslEeprom    CNS100, CNS101   an EEPROM on the module, holding one
//                                  calibration document (CALIBRATION_FORMAT.md)
//                                  verbatim: one solve and the modes cropped
//                                  from it. Read and written.
//
// The two do not share a representation and are not made to: an eSP876 slot is
// a rig of its own, which a document of one solve and its crops cannot hold
// without loss. What they share is what a consumer asks of either -- the rig for
// the mode it is running, and the bytes the part holds, as a backup.

#include "cndcam/calib_status.hpp"
#include "cndcam/calib_eeprom.hpp"
#include "cndcam/device_calibration.hpp"
#include "cndcam/export.hpp"
#include "cndcam/rectify_correction.hpp"
#include "cndcam/stereo_calibration.hpp"
#include "cndcam/types.hpp"

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace cndcam {

enum class CalibStorage { Esp876Flash, GmslEeprom };

CNDCAM_API const char* toString(CalibStorage storage);

// Where `model` keeps its calibration.
CNDCAM_API CalibStorage calibStorageOf(DeviceModel model);

// The mode a rig is wanted for.
struct CalibModeRequest {
    int width = 0, height = 0;   // the rectified frame the mode delivers, per eye
    // GMSL only: the driver's sensor mode. Two modes can deliver the same size
    // -- a crop and a wide read of 1920x1440 -- and differ only by this. -1 when
    // not known, which then has to be unambiguous by size.
    int sensor_mode = -1;
};

// One file as the part holds it.
struct CalibFileImage {
    std::string name;                 // e.g. "slot0_log.bin", "eeprom_left.bin"
    std::vector<std::uint8_t> bytes;
};

class CNDCAM_API ICalibStore {
public:
    virtual ~ICalibStore() = default;

    virtual CalibStorage storage() const = 0;

    // The node or file being read, for messages.
    virtual std::string location() const = 0;

    // The module's serial as the module states it. Empty when it does not.
    virtual std::string serial() const = 0;

    // The rig for one mode. False with `error` set when the module holds none
    // made for it; there is no nearest match.
    virtual bool rectifyParamsFor(const CalibModeRequest& mode, StereoRectifyParams& out,
                                  std::string& error) = 0;

    // Every calibration file the part holds, untouched. The backup to take
    // before anything is ever written to a module.
    virtual bool readFiles(std::vector<CalibFileImage>& out, std::string& error) = 0;

    // Status forms of the two calls above (calib_status.hpp): the same operation,
    // the reason as a cndcam::Status instead of an out-parameter string.
    Status loadRectifyParams(const CalibModeRequest& mode, StereoRectifyParams& out) {
        std::string e;
        return detail::calibStatus(rectifyParamsFor(mode, out, e), e, StatusCode::CalibError);
    }
    Status loadFiles(std::vector<CalibFileImage>& out) {
        std::string e;
        return detail::calibStatus(readFiles(out, e), e, StatusCode::IoError);
    }
};

// --- eSP876 flash (CND100, CND110) -------------------------------------------

class CNDCAM_API Esp876FlashStore final : public ICalibStore {
public:
    // False when this build carries no eSP876 layout module, in which case
    // open() fails too.
    static bool available();

    // `video_path` is the node owning the VideoControl interface; empty means
    // the first eSP876 found, or the first whose USB serial contains `serial`.
    bool open(const std::string& video_path, std::string& error,
              const std::string& serial = std::string());

    // The slots the module holds, in order -- one per output resolution.
    const std::vector<int>& slots() const { return slots_; }

    bool readSlot(int slot, StereoRectifyParams& out, std::string& error);
    bool readSlotFiles(int slot, Esp876SlotFiles& out, std::string& error);

    Status openStore(const std::string& video_path, const std::string& serial = std::string()) {
        std::string e;
        return detail::calibStatus(open(video_path, e, serial), e, StatusCode::DeviceNotFound);
    }
    Status loadSlot(int slot, StereoRectifyParams& out) {
        std::string e;
        return detail::calibStatus(readSlot(slot, out, e), e, StatusCode::CalibError);
    }
    Status loadSlotFiles(int slot, Esp876SlotFiles& out) {
        std::string e;
        return detail::calibStatus(readSlotFiles(slot, out, e), e, StatusCode::CalibError);
    }

    CalibStorage storage() const override { return CalibStorage::Esp876Flash; }
    std::string location() const override { return path_; }
    std::string serial() const override { return serial_; }
    // By size; sensor_mode is not used.
    bool rectifyParamsFor(const CalibModeRequest& mode, StereoRectifyParams& out,
                          std::string& error) override;
    bool readFiles(std::vector<CalibFileImage>& out, std::string& error) override;

private:
    std::string path_;
    std::string serial_;
    std::vector<int> slots_;
};

// --- GMSL EEPROM (CNS100, CNS101) --------------------------------------------

class CNDCAM_API GmslEepromStore final : public ICalibStore {
public:
    // `path`, when not empty, is a bench file standing in for the part; see
    // CalibEeprom::open().
    bool open(CameraSide side, std::string& error, const std::string& path = std::string());

    // The part itself, for what this interface does not cover: info(), erase(),
    // raw header bytes.
    CalibEeprom& part() { return part_; }
    const CalibEeprom& part() const { return part_; }

    // The stored document, both as the text it is and as what it says.
    bool readDocument(std::string& text, StereoCalibration& calibration, std::string& error);

    // Store a calibration document verbatim. It is parsed first, so a part
    // cannot be left holding something that is not a calibration; `serial`
    // goes into the container header.
    bool writeDocument(const std::string& text, const std::string& serial, std::string& error);

    // writeDocument() over a document already stored, keeping a way back:
    // CalibEeprom::replace(), after the same check that `text` is a calibration.
    bool replaceDocument(const std::string& text, const std::string& serial,
                         const std::string& backup_path, std::string& error);

    // A recalibration into the stored document: storeRectifyCorrection()
    // (rectify_correction.hpp) on what the part holds, then replaceDocument().
    // `absolute` is relative to the solve as measured, as
    // RecalibrationStatus::absolute is. With `measured_on`, the rectification
    // the correction was measured against, the document is refused unless one
    // of its modes is that rectification: a correction measured on one
    // calibration means nothing on top of another.
    bool storeCorrection(const RectifyCorrection& absolute, CorrectionStorage how,
                         const CalibrationCorrection& meta, const std::string& backup_path,
                         std::string& error, const StereoRectifyParams* measured_on = nullptr);

    // Status forms (calib_status.hpp). Different names, not overloads: with the
    // trailing parameters defaulted, an overload would be easy to call by mistake.
    Status openStore(CameraSide side, const std::string& path = std::string()) {
        std::string e;
        return detail::calibStatus(open(side, e, path), e, StatusCode::DeviceNotFound);
    }
    Status loadDocument(std::string& text, StereoCalibration& calibration) {
        std::string e;
        return detail::calibStatus(readDocument(text, calibration, e), e, StatusCode::CalibError);
    }
    Status saveDocument(const std::string& text, const std::string& serial) {
        std::string e;
        return detail::calibStatus(writeDocument(text, serial, e), e, StatusCode::IoError);
    }
    Status replaceStoredDocument(const std::string& text, const std::string& serial,
                                 const std::string& backup_path) {
        std::string e;
        return detail::calibStatus(replaceDocument(text, serial, backup_path, e), e, StatusCode::IoError);
    }
    Status saveCorrection(const RectifyCorrection& absolute, CorrectionStorage how,
                          const CalibrationCorrection& meta, const std::string& backup_path,
                          const StereoRectifyParams* measured_on = nullptr) {
        std::string e;
        return detail::calibStatus(storeCorrection(absolute, how, meta, backup_path, e, measured_on),
                                   e, StatusCode::CalibError);
    }

    CalibStorage storage() const override { return CalibStorage::GmslEeprom; }
    std::string location() const override { return part_.path(); }
    std::string serial() const override;
    bool rectifyParamsFor(const CalibModeRequest& mode, StereoRectifyParams& out,
                          std::string& error) override;
    // The header page and the stored payload, as one image.
    bool readFiles(std::vector<CalibFileImage>& out, std::string& error) override;

private:
    CalibEeprom part_;
};

// What to open. Only the fields of the model's storage are read.
struct CalibStoreTarget {
    std::string video_path;          // eSP876: the control node; empty for the first
    std::string serial;              // eSP876: picks one of several modules
    CameraSide  side = CameraSide::Left;   // GMSL: Left opens the module's one calibration EEPROM
    std::string eeprom_path;         // GMSL: bench file in place of the part
};

// Open the storage `model` keeps its calibration in. Null with `error` set when
// it cannot be reached.
CNDCAM_API std::unique_ptr<ICalibStore> openCalibStore(DeviceModel model,
                                                       const CalibStoreTarget& target,
                                                       std::string& error);

// The same, with the reason as a Status. On failure `out` is left null.
inline Status createCalibStore(DeviceModel model, const CalibStoreTarget& target,
                               std::unique_ptr<ICalibStore>& out) {
    std::string e;
    out = openCalibStore(model, target, e);
    return detail::calibStatus(out != nullptr, e, StatusCode::DeviceNotFound);
}

}  // namespace cndcam
