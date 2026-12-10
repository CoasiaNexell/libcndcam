// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Read and write a GMSL module's calibration EEPROM.
//
// The container is byte-compatible with the yaml_eeprom tool that established
// it, so a part written by either is readable by both. What this adds is the
// schema in CALIBRATION_FORMAT.md: a file is parsed before it is stored, so a
// part cannot be left holding something that is not a calibration, and `read`
// can report what it found rather than just handing back text.
#include "cndcam/calib_eeprom.hpp"
#include "cndcam/rectify_params.hpp"

#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace cndcam;

namespace {

void usage(const char* argv0) {
    std::printf(
        "usage: %s [-l|-r] <command> [args]\n"
        "\n"
        "  -l, -r              which camera. Required for anything touching a part.\n"
        "\n"
        "no hardware needed\n"
        "  show FILE           parse FILE and print what the schema understood\n"
        "\n"
        "on the part\n"
        "  info                header summary; never touches the payload\n"
        "  read [FILE]         read the stored calibration ('-' or omitted: stdout)\n"
        "  write FILE [SERIAL] store FILE. Parsed first; payload then header\n"
        "  roundtrip FILE      write, read back, compare field by field\n"
        "  erase               fill the usable area with 0xFF, verified\n"
        "  raw                 what is physically stored; no CRC check, on purpose\n",
        argv0);
}

std::string slurp(const char* path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return {};
    std::ostringstream os;
    os << in.rdbuf();
    return os.str();
}

void describe(const StereoCalibration& c) {
    std::printf("  serial        %s\n", c.identity.serial_num.c_str());
    std::printf("  model         %s\n",
                c.identity.stereo_model.empty() ? "(unset)" : c.identity.stereo_model.c_str());
    std::printf("  calibrated    %s\n",
                c.identity.calibrated_at.empty() ? "(unset)" : c.identity.calibrated_at.c_str());
    std::printf("  source        %s\n", toString(c.identity.source));
    std::printf("  solve         %dx%d at %d,%d of %dx%d  distortion %s (%d terms)\n",
                c.solve_window[2], c.solve_window[3], c.solve_window[0], c.solve_window[1],
                c.sensor_width, c.sensor_height, toString(c.distortion_model), c.left.num_dist);
    std::printf("  left          fx %.4f fy %.4f cx %.4f cy %.4f\n",
                c.left.fx, c.left.fy, c.left.cx, c.left.cy);
    std::printf("  baseline      %.6f m\n", c.baseline_m);
    const auto& q = c.quality;
    if (q.present) {
        // In-sample: it says the model fits the views it was built from, not
        // that it rectifies. The per-mode epipolar figures below answer that.
        std::printf("  fits input    %d views", q.num_views);
        if (isQualityMeasured(q.rms_stereo)) std::printf(", rms %.4f (in-sample)", q.rms_stereo);
        std::printf("\n");
        if (isQualityMeasured(q.z_min_m) && isQualityMeasured(q.z_max_m))
            std::printf("  span          %.3f - %.3f m", q.z_min_m, q.z_max_m);
        else
            std::printf("  span          not measured");
        if (isQualityMeasured(q.dist_ratio_z)) std::printf("  ratio %.3f", q.dist_ratio_z);
        if (isQualityMeasured(q.z_band_min))   std::printf("  thinnest band %d", int(q.z_band_min));
        std::printf("\n");
    }
    if (!c.qc_tool.empty() || !c.qc_at.empty())
        std::printf("  judged by     %s at %s\n", c.qc_tool.empty() ? "?" : c.qc_tool.c_str(),
                    c.qc_at.empty() ? "?" : c.qc_at.c_str());
    for (const CalibrationMode& m : c.modes) {
        std::printf("  mode %-2d       %4dx%-4d read %d,%d %dx%d  rect f %.2f", m.sensor_mode,
                    m.rect_width, m.rect_height, m.read[0], m.read[1], m.read[2], m.read[3],
                    m.rect_f);
        if (!m.qc.present) { std::printf("  qc not measured\n"); continue; }
        std::printf("  qc %s", m.qc.pass ? "pass" : "FAIL");
        if (isQualityMeasured(m.qc.epipolar_dy[0]))
            std::printf("  epi %.3f/%.3f", m.qc.epipolar_dy[0], m.qc.epipolar_dy[1]);
        for (std::size_t i = 0; i < m.qc.failed.size(); ++i)
            std::printf("%s%s", i ? "," : "  failed ", m.qc.failed[i].c_str());
        std::printf("\n");
    }
}

int cmdShow(const char* path) {
    StereoCalibration p;
    std::string why;
    if (!loadStereoCalibrationYaml(path, p, &why)) {
        std::printf("%s: not a calibration this schema understands: %s\n", path, why.c_str());
        return 1;
    }
    std::printf("%s\n", path);
    describe(p);
    return 0;
}

int cmdInfo(const CalibEeprom& ee) {
    CalibEepromInfo meta;
    if (!ee.info(meta)) { std::printf("  %s\n", meta.reason.c_str()); return 1; }
    std::printf("  node          %s (%s)\n", ee.path().c_str(),
                ee.viaNvmem() ? "nvmem" : "debugfs");
    if (!meta.valid) { std::printf("  state         %s\n", meta.reason.c_str()); return 1; }
    std::printf("  version       %u\n", meta.version);
    std::printf("  payload       %u bytes%s (text %u)\n", meta.length,
                meta.compressed ? ", deflate" : "", meta.ulen);
    std::printf("  crc32         0x%08X\n", meta.crc);
    std::printf("  side          %s\n", meta.side ? "right" : "left");
    std::printf("  serial        %s\n", meta.serial.empty() ? "(unset)" : meta.serial.c_str());
    return 0;
}

int cmdRead(const CalibEeprom& ee, const char* out) {
    std::string text, error;
    if (!ee.read(text, error)) { std::printf("read failed: %s\n", error.c_str()); return 1; }
    if (!out || std::strcmp(out, "-") == 0) { std::fputs(text.c_str(), stdout); return 0; }
    std::ofstream f(out, std::ios::binary);
    if (!f) { std::printf("cannot write %s\n", out); return 1; }
    f << text;
    std::printf("wrote %zu bytes to %s\n", text.size(), out);
    return 0;
}

int cmdWrite(CalibEeprom& ee, const char* path, const char* serial) {
    // Parsed before it is stored: a part should never end up holding something
    // that is not a calibration, and finding that out on read is too late.
    StereoCalibration p;
    std::string why;
    if (!loadStereoCalibrationYaml(path, p, &why)) {
        std::printf("%s: not a calibration this schema understands (%s); refusing to store it\n",
                    path, why.c_str());
        return 1;
    }
    const std::string text = slurp(path);
    if (text.empty()) { std::printf("%s: empty\n", path); return 1; }

    // The file verbatim, not a re-emit: what comes back out should be what the
    // producer wrote, down to the bytes.
    std::string use_serial = serial ? serial : p.identity.serial_num;
    std::string error;
    if (!ee.write(text, use_serial, error)) {
        std::printf("write failed: %s\n", error.c_str());
        return 1;
    }
    std::printf("stored %zu bytes on the %s part, serial %s\n",
                text.size(), toString(ee.side()),
                use_serial.empty() ? "(unset)" : use_serial.c_str());
    describe(p);
    return 0;
}

int cmdRoundtrip(CalibEeprom& ee, const char* path) {
    const std::string before = slurp(path);
    if (cmdWrite(ee, path, nullptr) != 0) return 1;
    std::string after, error;
    if (!ee.read(after, error)) { std::printf("read back failed: %s\n", error.c_str()); return 1; }

    std::printf("\n  bytes         %s (%zu in, %zu out)\n",
                before == after ? "identical" : "DIFFER", before.size(), after.size());

    StereoCalibration a, b;
    const bool pa = loadStereoCalibrationYaml(path, a);
    const bool pb = parseStereoCalibrationYaml(after, b);
    if (!pa || !pb) { std::printf("  fields        could not parse both sides\n"); return 1; }
    // Every field, through the writer: two calibrations that emit the same
    // document are the same calibration.
    const bool same = emitStereoCalibrationYaml(a) == emitStereoCalibrationYaml(b);
    std::printf("  fields        %s\n", same ? "identical" : "DIFFER");
    return (before == after && same) ? 0 : 1;
}

int cmdRaw(const CalibEeprom& ee) {
    std::uint8_t header[CalibEeprom::kHeaderSize];
    std::string error;
    if (!ee.readHeaderBytes(header, error)) { std::printf("%s\n", error.c_str()); return 1; }
    std::printf("  header\n");
    for (std::size_t i = 0; i < sizeof header; i += 16) {
        std::printf("    %04zx  ", i);
        for (std::size_t j = 0; j < 16; ++j) std::printf("%02x ", header[i + j]);
        std::printf(" ");
        for (std::size_t j = 0; j < 16; ++j) {
            const std::uint8_t c = header[i + j];
            std::printf("%c", (c >= 0x20 && c < 0x7F) ? c : '.');
        }
        std::printf("\n");
    }
    CalibEepromInfo meta;
    ee.info(meta);
    const std::size_t n = meta.valid ? std::min<std::size_t>(meta.length, 128) : 128;
    std::vector<std::uint8_t> body(n);
    if (ee.readPayloadBytes(body.data(), n, error)) {
        std::printf("  payload, first %zu bytes\n    ", n);
        for (std::size_t i = 0; i < n; ++i) {
            const std::uint8_t c = body[i];
            std::printf("%c", (c >= 0x20 && c < 0x7F) ? c : (c == '\n' ? '\n' : '.'));
            if (c == '\n') std::printf("    ");
        }
        std::printf("\n");
    }
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    CameraSide side = CameraSide::Left;
    bool side_given = false;
    int i = 1;
    for (; i < argc; ++i) {
        const std::string a = argv[i];
        if (a == "-l") { side = CameraSide::Left;  side_given = true; }
        else if (a == "-r") { side = CameraSide::Right; side_given = true; }
        else break;
    }
    if (i >= argc) { usage(argv[0]); return 2; }
    const std::string cmd = argv[i++];
    const char* arg1 = i < argc ? argv[i++] : nullptr;
    const char* arg2 = i < argc ? argv[i++] : nullptr;

    if (cmd == "show") {
        if (!arg1) { usage(argv[0]); return 2; }
        return cmdShow(arg1);
    }
    if (!side_given) {
        std::printf("%s needs -l or -r\n", cmd.c_str());
        return 2;
    }

    CalibEeprom ee;
    std::string error;
    if (!ee.open(side, error)) { std::printf("%s\n", error.c_str()); return 1; }
    std::printf("%s camera: %s\n", toString(side), ee.path().c_str());

    if (cmd == "info")      return cmdInfo(ee);
    if (cmd == "read")      return cmdRead(ee, arg1);
    if (cmd == "write")     { if (!arg1) { usage(argv[0]); return 2; } return cmdWrite(ee, arg1, arg2); }
    if (cmd == "roundtrip") { if (!arg1) { usage(argv[0]); return 2; } return cmdRoundtrip(ee, arg1); }
    if (cmd == "raw")       return cmdRaw(ee);
    if (cmd == "erase")     {
        if (!ee.erase(error)) { std::printf("erase failed: %s\n", error.c_str()); return 1; }
        std::printf("erased\n");
        return 0;
    }
    usage(argv[0]);
    return 2;
}
