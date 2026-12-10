// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

// A calibration document in a GMSL module's EEPROM.
//
// Part of cndcam_calibstore, which is where module calibration storage lives;
// calib_store.hpp is the interface over it and the eSP876 flash alike. This
// file depends on nothing but zlib, so a tool that will not link the SDK can
// compile it as it stands.
//
// Two things live here and only two: reaching the part, and the container that
// makes the bytes on it trustworthy. Nothing in this file understands a
// calibration -- it moves a string in and hands the same string back. The text
// is stored VERBATIM, so what comes out is byte-identical to what went in: no
// float re-rendering, no reordered keys, no lost comments. Understanding it is
// rectify_params.hpp's job, which is also what decides the schema a writer
// should emit (see CALIBRATION_FORMAT.md).
//
// That separation is what lets the schema change without touching the
// container, and it is why the payload is text rather than a packed struct: a
// hexdump of the part stays readable, and a field added next year does not need
// a new header version.
//
// Layout on the part, little-endian:
//
//   0x0000  magic    "3LUY"     4B
//   0x0004  version  u16        = 1
//   0x0006  flags    u16        bit0: payload is deflate-compressed
//   0x0008  length   u32        payload bytes as stored
//   0x000C  crc32    u32        over the payload as stored
//   0x0010  ulen     u32        text length once uncompressed
//   0x0014  side     u8         0 = left, 1 = right
//   0x0015  rsvd     u8[3]
//   0x0018  serial   char[24]   module serial, NUL padded
//   0x0030  rsvd     u8[16]
//   0x0040  payload
//
// Byte-compatible with the yaml_eeprom tool that established it, so a part
// written by either is readable by both.

#include "cndcam/calib_status.hpp"
#include "cndcam/export.hpp"

#include <cstddef>
#include <cstdint>
#include <string>

namespace cndcam {

enum class CameraSide { Left, Right };

CNDCAM_API const char* toString(CameraSide side);

// What the header says. `valid` is false when the part is blank or its contents
// cannot be trusted, and `reason` then says why.
struct CalibEepromInfo {
    bool          valid = false;
    std::string   reason;
    std::uint16_t version = 0;
    bool          compressed = false;
    std::uint32_t length = 0;   // payload bytes as stored
    std::uint32_t ulen = 0;     // text length once uncompressed
    std::uint32_t crc = 0;
    std::uint8_t  side = 0;
    std::string   serial;
};

class CNDCAM_API CalibEeprom {
public:
    // Usable bytes. NOT the 16 KB the part would otherwise give: A13 is not
    // decoded on the parts fitted to this board, so the upper half mirrors the
    // lower and writing there corrupts the calibration. Every access is bounded
    // to this so a caller cannot reach the mirror by accident.
    static constexpr std::size_t kUsableBytes = 8192;
    static constexpr std::size_t kPageBytes   = 64;
    static constexpr std::size_t kHeaderSize  = kPageBytes;
    static constexpr std::size_t kPayloadMax  = kUsableBytes - kHeaderSize;
    static constexpr std::size_t kSerialLen   = 24;

    CalibEeprom() = default;

    // Finds the node for this side and checks it can be opened. Prefers nvmem
    // and falls back to the older debugfs node. False with `error` set when
    // there is none, which usually means the sensor driver was built without
    // the EEPROM enabled.
    bool open(CameraSide side, std::string& error);

    // The same, on a file standing in for the part: a bench copy of
    // kUsableBytes, so the write ordering and the read-back can be exercised
    // where there is no camera. Empty `path` means the part itself. The file is
    // never created here, so a mistyped path fails instead of quietly writing
    // somewhere new.
    bool open(CameraSide side, const std::string& path, std::string& error);

    // Status forms of the calls above and below: same behaviour, the reason as a
    // cndcam::Status (calib_status.hpp). Different names, not overloads, because
    // open(side, path) would otherwise be mistaken for open(side, error).
    Status openEeprom(CameraSide side, const std::string& path = std::string()) {
        std::string e;
        return detail::calibStatus(path.empty() ? open(side, e) : open(side, path, e), e,
                                   StatusCode::DeviceNotFound);
    }
    Status writeText(const std::string& text, const std::string& serial) {
        std::string e;
        return detail::calibStatus(write(text, serial, e), e, StatusCode::IoError);
    }
    Status replaceText(const std::string& text, const std::string& serial,
                       const std::string& backup_path) {
        std::string e;
        return detail::calibStatus(replace(text, serial, backup_path, e), e, StatusCode::IoError);
    }
    Status readText(std::string& text) const {
        std::string e;
        return detail::calibStatus(read(text, e), e, StatusCode::CalibError);
    }
    Status eraseEeprom() {
        std::string e;
        return detail::calibStatus(erase(e), e, StatusCode::IoError);
    }

    bool isOpen() const { return !path_.empty(); }
    CameraSide side() const { return side_; }
    const std::string& path() const { return path_; }
    bool viaNvmem() const { return via_nvmem_; }

    // Store `text`, header last and every step read back, so a part that fails
    // mid-write is left without a valid header rather than with one that
    // promises bytes it does not have.
    bool write(const std::string& text, const std::string& serial, std::string& error);

    // write() over what is stored, keeping a way back: the stored text goes to
    // `backup_path` first, and the part is not touched if that fails; then
    // `text`, and the part is read back and compared. A part holding nothing
    // valid is refused -- there is nothing to keep, and write() is the call for
    // a blank one. On a failure after the backup, `error` names it.
    bool replace(const std::string& text, const std::string& serial,
                 const std::string& backup_path, std::string& error);

    // The stored text. False when the part is blank, the magic is wrong, or the
    // CRC does not match.
    bool read(std::string& text, std::string& error) const;

    // Header only. Cheap, and never fails for a blank part -- it reports one.
    bool info(CalibEepromInfo& out) const;

    // Fill the usable area with 0xFF, verified.
    bool erase(std::string& error);

    // Raw bytes, for showing what is physically stored. No interpretation and no
    // CRC check, on purpose: a part whose CRC does not check out is exactly the
    // one worth looking at.
    bool readHeaderBytes(std::uint8_t* dst, std::string& error) const;
    bool readPayloadBytes(std::uint8_t* dst, std::size_t len, std::string& error) const;

private:
    bool readRaw(std::size_t off, std::uint8_t* dst, std::size_t len, std::string& error) const;
    bool writeRaw(std::size_t off, const std::uint8_t* src, std::size_t len, std::string& error);
    bool writeVerified(std::size_t off, const std::uint8_t* src, std::size_t len,
                       const char* what, std::string& error);

    CameraSide  side_ = CameraSide::Left;
    std::string path_;
    bool        via_nvmem_ = false;
};

} // namespace cndcam
