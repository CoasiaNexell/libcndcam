// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/calib_eeprom.hpp"

#include <zlib.h>

#include <cerrno>
#include <cstring>
#include <glob.h>
#include <fcntl.h>
#include <unistd.h>

#include <fstream>
#include <sstream>
#include <vector>

namespace cndcam {
namespace {

constexpr char     kMagic[4]  = {'3', 'L', 'U', 'Y'};
constexpr std::uint16_t kVersion = 1;
constexpr std::uint16_t kFlagDeflate = 0x0001;

// Header field offsets, matching the map in the header file.
constexpr std::size_t kOffMagic = 0x00, kOffVersion = 0x04, kOffFlags = 0x06;
constexpr std::size_t kOffLength = 0x08, kOffCrc = 0x0C, kOffUlen = 0x10;
constexpr std::size_t kOffSide = 0x14, kOffSerial = 0x18;

void put16(std::uint8_t* p, std::uint16_t v) { p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; }
void put32(std::uint8_t* p, std::uint32_t v) {
    p[0] = v & 0xFF; p[1] = (v >> 8) & 0xFF; p[2] = (v >> 16) & 0xFF; p[3] = (v >> 24) & 0xFF;
}
std::uint16_t get16(const std::uint8_t* p) { return std::uint16_t(p[0] | (p[1] << 8)); }
std::uint32_t get32(const std::uint8_t* p) {
    return std::uint32_t(p[0]) | (std::uint32_t(p[1]) << 8) |
           (std::uint32_t(p[2]) << 16) | (std::uint32_t(p[3]) << 24);
}

// One glob match whose path contains `want`. The node names carry the I2C
// address, which is what distinguishes the two modules.
std::string globOne(const char* pattern, const char* want) {
    glob_t g{};
    std::string found;
    if (::glob(pattern, 0, nullptr, &g) == 0) {
        for (std::size_t i = 0; i < g.gl_pathc; ++i) {
            const std::string p = g.gl_pathv[i];
            if (p.find(want) != std::string::npos) { found = p; break; }
        }
    }
    ::globfree(&g);
    return found;
}

std::string discover(CameraSide side, bool& via_nvmem, std::string& error) {
    const char* want = (side == CameraSide::Right) ? "-0012/" : "-0011/";

    std::string p = globOne("/sys/bus/nvmem/devices/s5k3lu-*-00[12][12]/nvmem", want);
    if (!p.empty()) { via_nvmem = true; return p; }

    p = globOne("/sys/kernel/debug/s5k3lu-*-00[12][12]/eeprom", want);
    if (!p.empty()) { via_nvmem = false; return p; }

    std::ostringstream os;
    os << "no EEPROM node for the " << toString(side) << " camera. Looked for "
          "/sys/bus/nvmem/devices/s5k3lu-*/nvmem and "
          "/sys/kernel/debug/s5k3lu-*/eeprom -- is the sensor driver loaded, and "
          "was it built with the EEPROM enabled?";
    error = os.str();
    return {};
}

std::string errnoText(const char* what, const std::string& path) {
    std::ostringstream os;
    os << what << " " << path << ": " << std::strerror(errno);
    return os.str();
}

// RAII so an early return cannot leak the descriptor.
class Fd {
public:
    Fd(const std::string& path, int flags) : fd_(::open(path.c_str(), flags)) {}
    ~Fd() { if (fd_ >= 0) ::close(fd_); }
    Fd(const Fd&) = delete;
    Fd& operator=(const Fd&) = delete;
    int get() const { return fd_; }
    bool ok() const { return fd_ >= 0; }
private:
    int fd_;
};

bool deflateText(const std::string& in, std::vector<std::uint8_t>& out) {
    uLongf cap = ::compressBound(static_cast<uLong>(in.size()));
    out.resize(cap);
    if (::compress2(out.data(), &cap,
                    reinterpret_cast<const Bytef*>(in.data()),
                    static_cast<uLong>(in.size()), Z_BEST_COMPRESSION) != Z_OK)
        return false;
    out.resize(cap);
    return true;
}

bool inflateText(const std::uint8_t* in, std::size_t len, std::size_t ulen, std::string& out) {
    out.assign(ulen, '\0');
    uLongf got = static_cast<uLongf>(ulen);
    if (::uncompress(reinterpret_cast<Bytef*>(&out[0]), &got, in,
                     static_cast<uLong>(len)) != Z_OK)
        return false;
    out.resize(got);
    return true;
}

} // namespace

const char* toString(CameraSide side) {
    return side == CameraSide::Right ? "right" : "left";
}

bool CalibEeprom::open(CameraSide side, std::string& error) {
    side_ = side;
    path_ = discover(side, via_nvmem_, error);
    if (path_.empty()) return false;

    // Fail here rather than on the first transfer, so a permission problem reads
    // as one instead of surfacing halfway through a write.
    Fd probe(path_, O_RDONLY);
    if (!probe.ok()) {
        error = errnoText("cannot open", path_);
        path_.clear();
        return false;
    }
    return true;
}

bool CalibEeprom::open(CameraSide side, const std::string& path, std::string& error) {
    if (path.empty()) return open(side, error);
    side_ = side;
    via_nvmem_ = false;
    Fd probe(path, O_RDONLY);
    if (!probe.ok()) {
        error = errnoText("cannot open", path);
        path_.clear();
        return false;
    }
    path_ = path;
    return true;
}

bool CalibEeprom::readRaw(std::size_t off, std::uint8_t* dst, std::size_t len,
                          std::string& error) const {
    if (len == 0) { error = "zero-length transfer"; return false; }
    if (off >= kUsableBytes || len > kUsableBytes - off) {
        std::ostringstream os;
        os << "0x" << std::hex << off << " + " << std::dec << len
           << " bytes runs past the usable " << kUsableBytes
           << "; above that mirrors the low half on this board";
        error = os.str();
        return false;
    }
    Fd fd(path_, O_RDONLY);
    if (!fd.ok()) { error = errnoText("cannot open", path_); return false; }
    std::size_t done = 0;
    while (done < len) {
        const ssize_t n = ::pread(fd.get(), dst + done, len - done,
                                  static_cast<off_t>(off + done));
        if (n < 0) { if (errno == EINTR) continue; error = errnoText("read", path_); return false; }
        if (n == 0) { error = "short read"; return false; }
        done += static_cast<std::size_t>(n);
    }
    return true;
}

bool CalibEeprom::writeRaw(std::size_t off, const std::uint8_t* src, std::size_t len,
                           std::string& error) {
    if (len == 0) { error = "zero-length transfer"; return false; }
    if (off >= kUsableBytes || len > kUsableBytes - off) {
        error = "write runs past the usable area";
        return false;
    }
    Fd fd(path_, O_WRONLY);
    if (!fd.ok()) { error = errnoText("cannot open for writing", path_); return false; }
    std::size_t done = 0;
    while (done < len) {
        const ssize_t n = ::pwrite(fd.get(), src + done, len - done,
                                   static_cast<off_t>(off + done));
        if (n < 0) { if (errno == EINTR) continue; error = errnoText("write", path_); return false; }
        if (n == 0) { error = "short write"; return false; }
        done += static_cast<std::size_t>(n);
    }
    return true;
}

bool CalibEeprom::writeVerified(std::size_t off, const std::uint8_t* src, std::size_t len,
                                const char* what, std::string& error) {
    if (!writeRaw(off, src, len, error)) return false;
    std::vector<std::uint8_t> back(len);
    if (!readRaw(off, back.data(), len, error)) return false;
    if (std::memcmp(src, back.data(), len) != 0) {
        std::ostringstream os;
        os << what << " did not read back as written";
        error = os.str();
        return false;
    }
    return true;
}

bool CalibEeprom::write(const std::string& text, const std::string& serial,
                        std::string& error) {
    if (!isOpen()) { error = "no EEPROM open"; return false; }
    if (text.empty()) { error = "nothing to write"; return false; }
    if (serial.size() > kSerialLen) {
        error = "serial is longer than " + std::to_string(kSerialLen) + " characters";
        return false;
    }

    // Store the text as it is when it fits, so a plain hexdump of the part stays
    // readable. Compress only when it has to.
    std::vector<std::uint8_t> payload(text.begin(), text.end());
    bool compressed = false;
    if (payload.size() > kPayloadMax) {
        std::vector<std::uint8_t> packed;
        if (!deflateText(text, packed)) { error = "compression failed"; return false; }
        if (packed.size() > kPayloadMax) {
            std::ostringstream os;
            os << "calibration is " << text.size() << " bytes, " << packed.size()
               << " compressed, and the part holds " << kPayloadMax;
            error = os.str();
            return false;
        }
        payload.swap(packed);
        compressed = true;
    }

    // Payload first, header last. A write that dies in the middle then leaves a
    // part with no valid header rather than one promising bytes it does not
    // have -- which reads as blank, and blank is recoverable.
    if (!writeVerified(kHeaderSize, payload.data(), payload.size(), "payload", error))
        return false;

    std::uint8_t header[kHeaderSize] = {};
    std::memcpy(header + kOffMagic, kMagic, sizeof kMagic);
    put16(header + kOffVersion, kVersion);
    put16(header + kOffFlags, compressed ? kFlagDeflate : 0);
    put32(header + kOffLength, static_cast<std::uint32_t>(payload.size()));
    put32(header + kOffCrc, static_cast<std::uint32_t>(
              ::crc32(::crc32(0L, Z_NULL, 0), payload.data(),
                      static_cast<uInt>(payload.size()))));
    put32(header + kOffUlen, static_cast<std::uint32_t>(text.size()));
    header[kOffSide] = side_ == CameraSide::Right ? 1 : 0;
    std::memcpy(header + kOffSerial, serial.data(), serial.size());

    return writeVerified(0, header, kHeaderSize, "header", error);
}

bool CalibEeprom::info(CalibEepromInfo& out) const {
    out = CalibEepromInfo{};
    if (!isOpen()) { out.reason = "no EEPROM open"; return false; }

    std::uint8_t header[kHeaderSize] = {};
    std::string error;
    if (!readRaw(0, header, kHeaderSize, error)) { out.reason = error; return false; }

    if (std::memcmp(header + kOffMagic, kMagic, sizeof kMagic) != 0) {
        const bool blank = header[0] == 0xFF && header[1] == 0xFF;
        out.reason = blank ? "blank part" : "magic does not match; not a calibration";
        return true;   // reported, not a failure to read
    }
    out.version    = get16(header + kOffVersion);
    out.compressed = (get16(header + kOffFlags) & kFlagDeflate) != 0;
    out.length     = get32(header + kOffLength);
    out.crc        = get32(header + kOffCrc);
    out.ulen       = get32(header + kOffUlen);
    out.side       = header[kOffSide];
    const char* s  = reinterpret_cast<const char*>(header + kOffSerial);
    out.serial.assign(s, ::strnlen(s, kSerialLen));

    if (out.version != kVersion) {
        out.reason = "header version " + std::to_string(out.version) +
                     ", this build understands " + std::to_string(kVersion);
        return true;
    }
    if (out.length == 0 || out.length > kPayloadMax) {
        out.reason = "payload length " + std::to_string(out.length) + " is out of range";
        return true;
    }
    out.valid = true;
    return true;
}

bool CalibEeprom::replace(const std::string& text, const std::string& serial,
                          const std::string& backup_path, std::string& error) {
    std::string current;
    if (!read(current, error)) {
        error = "nothing stored to replace: " + error;
        return false;
    }
    {
        std::ofstream b(backup_path, std::ios::binary);
        b << current;
        if (!b.flush()) {
            error = "could not write the backup " + backup_path + "; the part is unchanged";
            return false;
        }
    }
    if (!write(text, serial, error)) {
        error += "; the previous content is in " + backup_path;
        return false;
    }
    std::string back;
    if (!read(back, error) || back != text) {
        error = "the part reads back differently; the previous content is in " + backup_path;
        return false;
    }
    return true;
}

bool CalibEeprom::read(std::string& text, std::string& error) const {
    CalibEepromInfo meta;
    if (!info(meta)) { error = meta.reason; return false; }
    if (!meta.valid) { error = meta.reason; return false; }

    std::vector<std::uint8_t> payload(meta.length);
    if (!readRaw(kHeaderSize, payload.data(), payload.size(), error)) return false;

    const std::uint32_t crc = static_cast<std::uint32_t>(
        ::crc32(::crc32(0L, Z_NULL, 0), payload.data(), static_cast<uInt>(payload.size())));
    if (crc != meta.crc) {
        std::ostringstream os;
        os << "CRC mismatch: stored 0x" << std::hex << meta.crc << ", computed 0x" << crc;
        error = os.str();
        return false;
    }

    if (!meta.compressed) {
        text.assign(payload.begin(), payload.end());
        return true;
    }
    if (!inflateText(payload.data(), payload.size(), meta.ulen, text)) {
        error = "payload is marked compressed but does not inflate";
        return false;
    }
    return true;
}

bool CalibEeprom::erase(std::string& error) {
    if (!isOpen()) { error = "no EEPROM open"; return false; }
    std::vector<std::uint8_t> ff(kPageBytes, 0xFF);
    for (std::size_t off = 0; off < kUsableBytes; off += kPageBytes)
        if (!writeVerified(off, ff.data(), ff.size(), "erase", error)) return false;
    return true;
}

bool CalibEeprom::readHeaderBytes(std::uint8_t* dst, std::string& error) const {
    return readRaw(0, dst, kHeaderSize, error);
}

bool CalibEeprom::readPayloadBytes(std::uint8_t* dst, std::size_t len, std::string& error) const {
    return readRaw(kHeaderSize, dst, len, error);
}

} // namespace cndcam
