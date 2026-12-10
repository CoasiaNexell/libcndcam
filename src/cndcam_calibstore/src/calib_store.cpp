// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/calib_store.hpp"

#include "cndcam/rectify_params.hpp"

#include <cstdio>
#include <sstream>

namespace cndcam {

namespace {

// A sysfs attribute of the USB device owning a video node, e.g. "serial".
std::string usbAttrOf(const std::string& video_path, const char* attr) {
    const std::size_t slash = video_path.find_last_of('/');
    const std::string node =
        slash == std::string::npos ? video_path : video_path.substr(slash + 1);
    const std::string path = "/sys/class/video4linux/" + node + "/device/../" + attr;
    std::FILE* f = std::fopen(path.c_str(), "r");
    if (!f) return {};
    char buf[128] = {0};
    const bool got = std::fgets(buf, sizeof buf, f) != nullptr;
    std::fclose(f);
    if (!got) return {};
    std::string s(buf);
    while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
    return s;
}

std::string slotFileName(int slot, const char* what) {
    return "slot" + std::to_string(slot) + "_" + what + ".bin";
}

}  // namespace

const char* toString(CalibStorage storage) {
    switch (storage) {
        case CalibStorage::Esp876Flash: return "esp876_flash";
        case CalibStorage::GmslEeprom:  return "gmsl_eeprom";
    }
    return "unknown";
}

CalibStorage calibStorageOf(DeviceModel model) {
    switch (model) {
        case DeviceModel::CND100:
        case DeviceModel::CND110: return CalibStorage::Esp876Flash;
        case DeviceModel::CNS100:
        case DeviceModel::CNS101: return CalibStorage::GmslEeprom;
    }
    return CalibStorage::GmslEeprom;
}

// --- eSP876 flash ------------------------------------------------------------

bool Esp876FlashStore::available() { return esp876CalibrationAvailable(); }

bool Esp876FlashStore::open(const std::string& video_path, std::string& error,
                            const std::string& serial) {
    path_.clear();
    serial_.clear();
    slots_.clear();
    if (!available()) {
        error = "this build carries no eSP876 layout module, so the flash cannot be read";
        return false;
    }
    std::string path = video_path;
    if (path.empty() && !findEsp876ControlNode(serial, path)) {
        error = serial.empty() ? "no eSP876 module found"
                               : "no eSP876 module whose serial contains '" + serial + "'";
        return false;
    }
    std::vector<int> slots;
    if (!listEsp876CalibrationSlots(path, slots)) {
        error = path + ": no calibration slot could be read";
        return false;
    }
    path_ = path;
    serial_ = usbAttrOf(path, "serial");
    slots_ = std::move(slots);
    return true;
}

bool Esp876FlashStore::readSlot(int slot, StereoRectifyParams& out, std::string& error) {
    if (path_.empty()) { error = "not open"; return false; }
    if (!readEsp876SlotCalibration(path_, slot, out)) {
        error = path_ + ": slot " + std::to_string(slot) + " did not read or decode";
        return false;
    }
    return true;
}

bool Esp876FlashStore::readSlotFiles(int slot, Esp876SlotFiles& out, std::string& error) {
    if (path_.empty()) { error = "not open"; return false; }
    if (!readEsp876SlotFiles(path_, slot, out)) {
        error = path_ + ": slot " + std::to_string(slot) + " files did not read";
        return false;
    }
    return true;
}

bool Esp876FlashStore::rectifyParamsFor(const CalibModeRequest& mode, StereoRectifyParams& out,
                                        std::string& error) {
    if (path_.empty()) { error = "not open"; return false; }
    if (!readEsp876CalibrationForFrame(path_, mode.width, mode.height, out)) {
        std::ostringstream os;
        os << path_ << ": no calibration slot is made for " << mode.width << "x" << mode.height;
        error = os.str();
        return false;
    }
    return true;
}

bool Esp876FlashStore::readFiles(std::vector<CalibFileImage>& out, std::string& error) {
    if (path_.empty()) { error = "not open"; return false; }
    std::vector<CalibFileImage> files;
    for (int slot : slots_) {
        Esp876SlotFiles f;
        if (!readSlotFiles(slot, f, error)) return false;
        files.push_back({slotFileName(slot, "log"), std::move(f.log)});
        if (!f.zd.empty()) files.push_back({slotFileName(slot, "zd"), std::move(f.zd)});
        if (!f.rectify.empty()) files.push_back({slotFileName(slot, "rectify"), std::move(f.rectify)});
        if (!f.yoffset.empty()) files.push_back({slotFileName(slot, "yoffset"), std::move(f.yoffset)});
    }
    out = std::move(files);
    return true;
}

// --- GMSL EEPROM -------------------------------------------------------------

bool GmslEepromStore::open(CameraSide side, std::string& error, const std::string& path) {
    return part_.open(side, path, error);
}

std::string GmslEepromStore::serial() const {
    CalibEepromInfo info;
    return part_.isOpen() && part_.info(info) && info.valid ? info.serial : std::string();
}

bool GmslEepromStore::readDocument(std::string& text, StereoCalibration& calibration,
                                   std::string& error) {
    if (!part_.isOpen()) { error = "not open"; return false; }
    std::string t;
    if (!part_.read(t, error)) return false;
    StereoCalibration c;
    if (!parseStereoCalibrationYaml(t, c, &error)) {
        error = part_.path() + " holds text that is not a calibration: " + error;
        return false;
    }
    c.identity.source = CalibrationSource::DeviceEeprom;
    text = std::move(t);
    calibration = std::move(c);
    return true;
}

bool GmslEepromStore::writeDocument(const std::string& text, const std::string& serial,
                                    std::string& error) {
    if (!part_.isOpen()) { error = "not open"; return false; }
    StereoCalibration probe;
    if (!parseStereoCalibrationYaml(text, probe, &error)) {
        error = "not a calibration document: " + error;
        return false;
    }
    return part_.write(text, serial, error);
}

bool GmslEepromStore::replaceDocument(const std::string& text, const std::string& serial,
                                      const std::string& backup_path, std::string& error) {
    if (!part_.isOpen()) { error = "not open"; return false; }
    StereoCalibration probe;
    if (!parseStereoCalibrationYaml(text, probe, &error)) {
        error = "not a calibration document: " + error;
        return false;
    }
    return part_.replace(text, serial, backup_path, error);
}

bool GmslEepromStore::storeCorrection(const RectifyCorrection& absolute, CorrectionStorage how,
                                      const CalibrationCorrection& meta, const std::string& backup_path,
                                      std::string& error, const StereoRectifyParams* measured_on) {
    std::string text;
    StereoCalibration cal;
    if (!readDocument(text, cal, error)) return false;
    if (measured_on && findCalibrationModeOf(cal, *measured_on) == kNoCalibrationMode) {
        error = "the module holds another calibration than the one the stream is rectified with (" +
                describeCalibrationModes(cal) + ")";
        return false;
    }
    if (!storeRectifyCorrection(cal, absolute, how, meta, &error)) return false;
    const std::string next = emitStereoCalibrationYaml(cal, &error);
    if (next.empty()) return false;
    return replaceDocument(next, cal.identity.serial_num, backup_path, error);
}

bool GmslEepromStore::rectifyParamsFor(const CalibModeRequest& mode, StereoRectifyParams& out,
                                       std::string& error) {
    std::string text;
    StereoCalibration c;
    if (!readDocument(text, c, error)) return false;
    CalibrationModeQuery q;
    q.sensor_mode = mode.sensor_mode;
    q.out_w = mode.width;
    q.out_h = mode.height;
    return selectStereoRectifyParams(c, q, out, &error);
}

bool GmslEepromStore::readFiles(std::vector<CalibFileImage>& out, std::string& error) {
    if (!part_.isOpen()) { error = "not open"; return false; }
    CalibFileImage img;
    img.name = std::string("eeprom_") + toString(part_.side()) + ".bin";
    img.bytes.resize(CalibEeprom::kHeaderSize);
    if (!part_.readHeaderBytes(img.bytes.data(), error)) return false;
    // The payload as far as the header says it runs; a blank part has none.
    CalibEepromInfo info;
    if (part_.info(info) && info.valid && info.length > 0 &&
        info.length <= CalibEeprom::kPayloadMax) {
        std::vector<std::uint8_t> payload(info.length);
        if (!part_.readPayloadBytes(payload.data(), payload.size(), error)) return false;
        img.bytes.insert(img.bytes.end(), payload.begin(), payload.end());
    }
    out.clear();
    out.push_back(std::move(img));
    return true;
}

// --- factory -----------------------------------------------------------------

std::unique_ptr<ICalibStore> openCalibStore(DeviceModel model, const CalibStoreTarget& target,
                                            std::string& error) {
    switch (calibStorageOf(model)) {
        case CalibStorage::Esp876Flash: {
            auto s = std::make_unique<Esp876FlashStore>();
            if (!s->open(target.video_path, error, target.serial)) return nullptr;
            return s;
        }
        case CalibStorage::GmslEeprom: {
            auto s = std::make_unique<GmslEepromStore>();
            if (!s->open(target.side, error, target.eeprom_path)) return nullptr;
            return s;
        }
    }
    error = "unknown storage";
    return nullptr;
}

}  // namespace cndcam
