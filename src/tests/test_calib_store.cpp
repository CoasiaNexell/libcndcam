// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Module calibration storage, where it can be exercised without a camera.
//
// The GMSL side runs end to end against a bench file standing in for the
// EEPROM: the container, the schema check before a write, mode selection and
// the backup image are all there to check. The eSP876 side needs the module
// itself, so what is checked is that it declines cleanly without one.
#include "check.hpp"
#include "cndcam/calib_store.hpp"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace cndcam;

namespace {

std::string readText(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    std::ostringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

// A blank part: kUsableBytes of 0xFF, which is what an erased EEPROM reads.
std::string makeBenchPart() {
    char name[] = "/tmp/cndcam_calibstore_XXXXXX";
    const int fd = mkstemp(name);
    if (fd < 0) return {};
    std::FILE* f = fdopen(fd, "wb");
    const std::vector<unsigned char> blank(CalibEeprom::kUsableBytes, 0xFF);
    std::fwrite(blank.data(), 1, blank.size(), f);
    std::fclose(f);
    return name;
}

void testStorageOfModel() {
    CHECK(calibStorageOf(DeviceModel::CND100) == CalibStorage::Esp876Flash);
    CHECK(calibStorageOf(DeviceModel::CND110) == CalibStorage::Esp876Flash);
    CHECK(calibStorageOf(DeviceModel::CNS100) == CalibStorage::GmslEeprom);
    CHECK(calibStorageOf(DeviceModel::CNS101) == CalibStorage::GmslEeprom);
}

void testGmslRoundTrip() {
    const std::string doc = readText(CNDCAM_TEST_DATA_DIR "/gmsl_calib.yaml");
    CHECK(!doc.empty());
    const std::string bench = makeBenchPart();
    CHECK(!bench.empty());

    CalibStoreTarget t;
    t.side = CameraSide::Left;
    t.eeprom_path = bench;
    std::string error;
    auto store = openCalibStore(DeviceModel::CNS100, t, error);
    CHECK(store != nullptr);
    if (!store) return;
    CHECK(store->storage() == CalibStorage::GmslEeprom);
    CHECK(store->location() == bench);
    auto* gmsl = dynamic_cast<GmslEepromStore*>(store.get());
    CHECK(gmsl != nullptr);
    if (!gmsl) return;

    // Blank: nothing to read, no serial, and the backup is the bare header page.
    std::string text;
    StereoCalibration cal;
    CHECK(!gmsl->readDocument(text, cal, error));
    CHECK(gmsl->serial().empty());
    std::vector<CalibFileImage> files;
    CHECK(gmsl->readFiles(files, error));
    CHECK(files.size() == 1 && files[0].bytes.size() == CalibEeprom::kHeaderSize);

    // Text that is not a calibration never reaches the part.
    CHECK(!gmsl->writeDocument("not: a calibration\n", "L6-001", error));
    CHECK(!gmsl->readDocument(text, cal, error));

    // A real document comes back byte for byte, and says what it said.
    CHECK(gmsl->writeDocument(doc, "L6-001", error));
    CHECK(gmsl->readDocument(text, cal, error));
    CHECK(text == doc);
    CHECK(cal.identity.serial_num == "L6-001");
    CHECK(cal.identity.source == CalibrationSource::DeviceEeprom);
    CHECK(gmsl->serial() == "L6-001");

    // Mode selection: by sensor mode, and by size where the size is unique.
    StereoRectifyParams p;
    CalibModeRequest m;
    m.width = 1280; m.height = 720; m.sensor_mode = 5;
    CHECK(store->rectifyParamsFor(m, p, error));
    CHECK(p.outputWidth() == 1280 && p.outputHeight() == 720);
    m.sensor_mode = -1;
    CHECK(store->rectifyParamsFor(m, p, error));
    // No mode is made for this size, and there is no nearest match.
    m.width = 1000; m.height = 700;
    CHECK(!store->rectifyParamsFor(m, p, error));

    // The backup is the header page and the payload the header promises.
    CHECK(gmsl->readFiles(files, error));
    CalibEepromInfo info;
    CHECK(gmsl->part().info(info) && info.valid);
    CHECK(files.size() == 1 &&
          files[0].bytes.size() == CalibEeprom::kHeaderSize + info.length);

    std::remove(bench.c_str());
}

// A recalibration written to the part: the old document backed up first, the
// new one read back, and a correction measured on another calibration refused.
void testGmslStoreCorrection() {
    const std::string doc = readText(CNDCAM_TEST_DATA_DIR "/gmsl_calib.yaml");
    const std::string bench = makeBenchPart();
    CHECK(!doc.empty() && !bench.empty());
    const std::string backup = bench + ".backup.yaml";
    GmslEepromStore s;
    std::string error;
    CHECK(s.open(CameraSide::Left, error, bench));

    // Blank: nothing to replace.
    CHECK(!s.replaceDocument(doc, "L6-001", backup, error));
    CHECK(s.writeDocument(doc, "L6-001", error));

    StereoRectifyParams on;
    CalibModeRequest m;
    m.width = 1280; m.height = 720; m.sensor_mode = 5;
    CHECK(s.rectifyParamsFor(m, on, error));
    RectifyCorrection c;
    c.pitch_rad = 0.0012;
    c.roll_rad = -0.0008;
    CalibrationCorrection meta;
    meta.method = "test";

    // Measured on something else: refused, part and backup untouched.
    StereoRectifyParams other = on;
    other.P1[2] += 5.0;
    CHECK(!s.storeCorrection(c, CorrectionStorage::Block, meta, backup, error, &other));
    CHECK(!error.empty());
    std::string text;
    StereoCalibration cal;
    CHECK(s.readDocument(text, cal, error) && text == doc);
    CHECK(readText(backup).empty());

    // As a block: format 2, and the old document is in the backup.
    CHECK(s.storeCorrection(c, CorrectionStorage::Block, meta, backup, error, &on));
    CHECK(readText(backup) == doc);
    CHECK(s.readDocument(text, cal, error));
    CHECK(cal.identity.format_version == 2 && cal.correction.present);
    CHECK(cal.correction.value.pitch_rad == c.pitch_rad && cal.correction.method == "test");

    // The stream now rectifies with the block; folding the same correction
    // over it gives format 1 and the same rectification.
    StereoRectifyParams with_block;
    CHECK(s.rectifyParamsFor(m, with_block, error));
    CHECK(s.storeCorrection(c, CorrectionStorage::FoldIntoSolve, meta, backup, error, &with_block));
    CHECK(s.readDocument(text, cal, error));
    CHECK(cal.identity.format_version == 1 && !cal.correction.present);
    StereoRectifyParams folded;
    CHECK(s.rectifyParamsFor(m, folded, error));
    for (int i = 0; i < 9; ++i) CHECK(std::fabs(folded.R2[i] - with_block.R2[i]) < 1e-9);

    std::remove(bench.c_str());
    std::remove(backup.c_str());
}

void testBenchPathMustExist() {
    GmslEepromStore s;
    std::string error;
    CHECK(!s.open(CameraSide::Left, error, "/tmp/cndcam_calibstore_does_not_exist"));
    CHECK(!error.empty());
}

void testEsp876DeclinesWithoutModule() {
    Esp876FlashStore s;
    std::string error;
    // A node that is not an eSP876: open fails with a reason, and nothing reads.
    CHECK(!s.open("/dev/null", error));
    CHECK(!error.empty());
    CHECK(s.slots().empty());
    StereoRectifyParams p;
    CHECK(!s.readSlot(0, p, error));
    std::vector<CalibFileImage> files;
    CHECK(!s.readFiles(files, error));
}

}  // namespace

NXTEST_CASE(calib_store) {
    testStorageOfModel();
    testGmslRoundTrip();
    testGmslStoreCorrection();
    testBenchPathMustExist();
    testEsp876DeclinesWithoutModule();
    return nxtest::report("calib_store");
}
