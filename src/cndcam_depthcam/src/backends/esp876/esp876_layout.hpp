// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// Boundary between this backend and its device-specific values.
//
// Values the device reports itself -- the Extension Unit id and its control
// selectors -- stay in public code. Register addresses, register-space flags,
// the depth output mode byte and the flash access layout live behind this
// interface, in a module that is not in this repository.
//
//   public   esp876_layout.hpp          this file: declarations, no values
//   public   esp876_layout_stub.cpp     available() == false
//   private  esp876_layout.cpp          the device-specific values
//
// Callers name things, never numbers -- Register::kDepthFormat rather than an
// address, Region::kCalibration rather than an offset. So a
// new register or region changes the private module and no public caller.
//
// CONSEQUENCE WORTH KNOWING BEFORE YOU BUILD
//
// The register addresses are on the private side, and opening an eSP876 needs
// them. A build from this repository alone therefore compiles and links, and
// reports the eSP876 as unavailable rather than half-working. Supply the layout
// to drive the device: drop an architecture-matched archive into
// prebuilt/esp876_layout/, or point CNDCAM_ESP876_LAYOUT_LIB / _SRC at one.
// Every other backend is unaffected.
//
// The private module is designed to become a prebuilt library
// (libcndcam_esp876_layout) so a release can ship the capability without
// shipping the values as source.
#include <cstddef>
#include <cstdint>

namespace cndcam {
namespace esp876 {
namespace layout {

// --- Register access ---------------------------------------------------------
//
// Two register spaces ride on one control selector, told apart by a flag byte.
// Which flag means which, and the busy bit, are the private module's business;
// so is every address.

// Bytes needed for one register transfer, plus the flag values, opaque to the
// caller: it copies them into the payload the private module describes.
struct RegisterAccess {
    std::uint8_t selector = 0;     // the control both spaces ride on
    int          payload_bytes = 0;
    std::uint8_t flag_fw = 0;      // 1-byte address space
    std::uint8_t flag_hw = 0;      // 2-byte address space
    std::uint8_t flag_read = 0;    // OR into a flag to arm a read
    std::uint8_t busy_mask = 0;    // tested against the first returned byte
};

bool registerAccess(RegisterAccess& out);

// Registers this backend touches, by role rather than address.
enum class Register {
    kDepthFormat,     // selects the depth output mode; see DepthMode
    kInterleave,      // one stream carrying both kinds, or two independent pins
    kHwPostProcess,   // hardware post-process block, written after STREAMON
    kCalibSelect,     // which calibration group the firmware loads for camera
                      // operation: Factory or User. Volatile, and it powers up
                      // selecting Factory -- so a host that never writes it runs
                      // on Factory even after the User copy has been updated.
                      // Set it during open, not alongside some other feature.
};


// `is_hw` says which flag the address needs. False for the 1-byte space.
bool registerAddress(Register reg, std::uint16_t& address, bool& is_hw);

// --- Hardware post-process ---------------------------------------------------
//
// The block that has to be enabled explicitly for good depth quality and
// is not on by default. Enabling it means writing a value derived from
// the register's current contents; the derivation lives in the layout module,
// so the caller hands over what it read and gets back what to write.
//
// `precondition_held` is always true now. Kept so the signature matches the
// archives already built.
bool buildPostProcessValue(bool enable, std::uint8_t current, std::uint8_t& out,
                           bool& precondition_held);

// Whether a value read back from that register means the block is on.
bool postProcessEnabled(std::uint8_t value);

// --- Interleaved modes -------------------------------------------------------
//
// An interleaved mode needs a block of registers written before Probe-and-Commit
// on top of the format byte. It does not need a different grab loop: both pins
// keep carrying their own kind afterwards.
//
// The engine receives the steps as opaque values and replays them in order.
struct RegisterWrite {
    std::uint16_t address = 0;
    std::uint8_t  value = 0;
    bool          is_hw = false;   // which address space; see registerAccess()
};

// Points `steps` at the sequence and returns its length, or 0 when this module
// needs no extra setup. The order matters and the array is already in it.
int interleaveSetup(const RegisterWrite** steps);

// Value for Register::kInterleave: whether one is even needed, and what.
bool interleaveEnableValue(bool enable, std::uint8_t& out);

// --- Depth-quality settings --------------------------------------------------
//
// A per-product register block written once a depth stream is delivering.
// Each step is a read-modify-write that keeps the bits outside `mask`:
//
//     new = (current & ~mask) | value
//
// `value` is not masked. Steps are in order, which matters.
struct MaskedWrite {
    std::uint16_t address = 0;
    std::uint8_t  mask = 0;
    std::uint8_t  value = 0;
    bool          is_hw = false;   // which address space; see registerAccess()
};

// Points `steps` at the sequence for this USB product and returns its length,
// or 0 when the layout has none for it. Added after the first archives were
// built: an older archive links against a default that returns 0.
int depthQualitySetup(std::uint16_t product_id, const MaskedWrite** steps);

// --- Sparse mode -------------------------------------------------------------
//
// The chip can leave a pixel whose match fails its confidence checks empty
// instead of filling it: the sparse mode, four switches plus seven tuning
// fields. The caller gets the bits and never an address.
//
// A field is the bits of `mask` in one register; its value is stored shifted
// up to the mask's lowest set bit, so its range is 0 .. (mask >> shift).
struct RegisterField {
    std::uint16_t address = 0;
    std::uint8_t  mask = 0;
    bool          is_hw = false;   // which address space; see registerAccess()
};

struct SparseModeLayout {
    // Written in this order to turn the mode on; `on` is the field's value
    // (in place, within its mask) that means on. Off is not a value of its
    // own: the caller restores what the registers held before.
    static constexpr int kSwitchCount = 4;
    RegisterField switches[kSwitchCount];
    std::uint8_t  on[kSwitchCount] = {};
    // The tuning fields, in the order of cndcam::SparseParam.
    static constexpr int kParamCount = 7;
    RegisterField params[kParamCount];
};

// False when this module does not know the sparse mode. Added after the
// first archives were built: an older archive links against a default that
// returns false.
bool sparseModeLayout(SparseModeLayout& out);

// --- Calibration field layout ------------------------------------------------
//
// The calibration block is fixed-point, and the scale differs FIELD BY FIELD
// inside the same matrix: the principal point is coarser than the focal length.
// That is the whole reason this table exists rather than one global scale.
//
// Offsets and scales live in the layout module; the arithmetic and the
// validation that consumes them are in the public decoder.
struct CalibFieldSpec {
    std::uint16_t offset = 0;       // byte offset within Region::kCalibration
    std::uint8_t  frac_bits = 0;    // fixed-point fractional bits
    std::uint8_t  count = 0;        // element count
    std::uint8_t  stride = 4;       // bytes between elements
    bool          millimetres = false;  // stored in mm; metres need /1000
};

struct CalibLayout {
    CalibFieldSpec left_fx, left_fy, left_cx, left_cy;
    CalibFieldSpec right_fx, right_fy, right_cx, right_cy;
    CalibFieldSpec left_d, right_d;   // 8 distortion coefficients each
    CalibFieldSpec r, t;              // stereo extrinsics; t in millimetres
    CalibFieldSpec r1, r2;            // rectification rotations, 9 each
    CalibFieldSpec p1, p2;            // 3x4 projections, 12 each; p2[3] in mm
    CalibFieldSpec q;                 // 4x4 reprojection, 16; q[3][2] is 1/mm
    // Output image dimensions, as four 16-bit values: in width, in height,
    // out width, out height. The last two are what the chip actually emits and
    // what the rectified model describes.
    CalibFieldSpec dims;
};

// False when this module's calibration layout is unknown, in which case the
// caller falls back to a calibration file.
bool calibLayout(CalibLayout& out);

// The offsets in CalibLayout assume one particular table count. A module with a
// different count shifts every one of them, and reading the old offsets off a
// new module yields numbers that are wrong without looking it.
//
// Returns the shift to add to every offset in CalibLayout for this particular
// block, or false when the block's header does not describe a calibration log.
// Apply it before reading any field.
bool calibOffsetShift(const std::uint8_t* block, std::size_t len, int& shift_bytes);

// --- Flash regions -----------------------------------------------------------
//
// Named flash regions. The mapping to a memory type, bank and address is the
// private module's business.
enum class Region {
    kSerial,           // module serial string, used to prove a read really landed
    kDeviceStrings,    // manufacturer/product strings and the calibration profile name
    kFilesystemTable,  // the module's own directory of stored objects
    kCalibration,      // stereo calibration: K, D, R, T per eye. Through
                       // regionExtent()/buildRead() this is the Factory copy in
                       // slot 0 -- what the firmware loads at power-up for a mode
                       // in that slot. Other slots and the User copy: CalibFile.
    kCalibrationFactory,  // the same Factory slot-0 file, named for callers that
                       // mean the Factory copy specifically. An earlier layout
                       // aimed this one File ID below kCalibration, which is a
                       // file no module has.
    kZdTable,          // disparity-to-Z table, Factory slot 0 through buildRead()
    // Appended, so the values above keep their numbers in an older archive.
    kRectifyTable,     // the rectification table the chip itself runs on
    kYOffset,          // per-row vertical offset table
};

// --- Calibration files -------------------------------------------------------
//
// The per-unit tables are files in the module's own filesystem, and there is
// not one of each: every table exists once per calibration SLOT -- a slot per
// output resolution the module is calibrated for -- and every slot exists in two
// GROUPS. Factory is the baseline the module left the line with; User is the
// copy field re-calibration is meant to write, a little longer for a checksum
// tail on modules with protected flash. A CND module has neither: its Factory
// files are not write-protected, and a CND100 records no User file at all (its
// filesystem table, below). Which group the firmware loads is Register::kCalibSelect,
// and it powers up on Factory.
//
// The slot a mode uses is a property of the mode, not of the module. For the
// vendor's own modules a mode table states it; for ours nothing does, so it is
// measured: each slot's calibration log records the output size it was made
// for (CalibLayout::dims), and a mode uses the slot whose size it streams.
enum class CalibGroup { kFactory, kUser };

constexpr int kCalibSlots = 5;

struct CalibFile {
    Region     region = Region::kCalibration;  // kCalibration, kZdTable,
                                                // kRectifyTable or kYOffset
    CalibGroup group = CalibGroup::kFactory;
    int        slot = 0;                        // 0 .. kCalibSlots-1
};

// Size of that file in bytes, the same for both groups: the checksum tail some
// modules append to a User copy is a protected-flash feature a CND does not
// have. False for a region that is not a calibration file, a slot out of range,
// or a build whose layout module predates calibration files.
//
// True says the layout can address the file, not that the module holds it: a
// slot a module was never calibrated for has no file, and reading it fails at
// the data phase. Such a read is not free on this device -- see FlashReader.
bool fileExtent(const CalibFile& file, std::uint32_t& size);

// buildRead() for a calibration file. Same contract: `out` is
// Limits::command_bytes long, `length` is Limits::chunk_bytes, read-only.
bool buildFileRead(const CalibFile& file, std::uint32_t offset, int length,
                   std::uint8_t mutex_token, std::uint8_t* out);

// --- Filesystem table --------------------------------------------------------
//
// The firmware's own record of which File IDs exist and how long each is. Unlike fileExtent(), this is the module's answer, not the
// layout's: it says whether the module holds the file at all.
//
// A query is fileLengthQuerySteps() commands sent under one mutex hold, each
// followed by one data-phase read of Limits::chunk_bytes. Step `step` of the
// query for `file` is built into `out` (Limits::command_bytes long). Read-only.
// The length is in the last step's data. Added after the first archives were
// built; an older archive links against defaults that return 0 / false.
int  fileLengthQuerySteps();
bool buildFileLengthQuery(int step, const CalibFile& file, std::uint8_t mutex_token,
                          std::uint8_t* out);
bool decodeFileLength(const std::uint8_t* data, int len, std::uint32_t& length);

// --- Calibration file writes -------------------------------------------------
//
// A whole file under one mutex hold: per chunk, the command buildFileWrite()
// builds and its data, then the commit buildFileWriteCommit() builds. No step
// reports an outcome, so a write is only judged by reading the file again.
//
// PERSISTENT, and nothing on the device guards it: a CND module's Factory files
// are not write-protected. FlashReader::writeFile() is the only caller and holds
// the checks. Same contract as buildFileRead(). Added after the first archives
// were built; an older archive links against defaults that return false.
bool buildFileWrite(const CalibFile& file, std::uint32_t offset, int length,
                    std::uint8_t mutex_token, std::uint8_t* out);
bool buildFileWriteCommit(std::uint8_t mutex_token, std::uint8_t* out);

// --- Rectifier homography ----------------------------------------------------
//
// The chip rectifies each eye of a rectified mode by mapping every output pixel
// through a 3x3 homography iM = (P[:3,:3] * R)^-1, with P and R that eye's
// projection and rectification rotation from the slot's calibration log. The
// nine elements sit in HW registers, row-major, each a little-endian two's
// complement field; the firmware loads them from the slot's Rectify table at
// every stream start, so a write lasts until the next one.
//
// Element i is round(iM[i] * 2^frac_bits / (by_ratio ? ratio : 1)), masked to
// `bits` and stored in `bytes` consecutive registers. `ratio` is per eye and per
// slot and is not in the log; a caller recovers it from the table itself.
struct HomographyElement {
    std::uint8_t bytes = 0;
    std::uint8_t bits = 0;
    std::uint8_t frac_bits = 0;
    bool         by_ratio = false;
};
struct RectifierHomography {
    std::uint16_t left = 0, right = 0;   // address of element 0; the rest follow
    HomographyElement element[9];
};

// Added after the first archives were built; an older archive links against a
// default that returns false.
bool rectifierHomography(RectifierHomography& out);

// --- Device strings ----------------------------------------------------------
//
// Region::kDeviceStrings holds the module's string table as a chain of USB
// string descriptors -- the language-ID descriptor, then one per string, each
// bLength, bDescriptorType 3, UTF-16LE text -- which the public decoder walks.
// Which entry is which is the layout's: index 0 is the language-ID descriptor.
enum class DeviceString {
    kFirmwareVersion,   // the firmware build string
};

// Added after the first archives were built; an older archive links against a
// default that returns false.
bool deviceStringIndex(DeviceString which, int& index);

// --- Firmware SRAM -----------------------------------------------------------
//
// The chip's internal firmware SRAM, through the same mutex/command/data
// transaction as a flash read but another memory type. Volatile: a write lasts
// until the module resets. The builders refuse anything but SRAM, so a flash
// write cannot be assembled from them; that is buildFileWrite()'s alone.
//
// Same contract as buildRead(): `out` is Limits::command_bytes long and `length`
// is Limits::chunk_bytes -- the kernel's length cache holds the data selector to
// one size for the session, the same one flash reads use. A write sends its
// `length` bytes through the data selector after the command.
bool buildSramRead(std::uint16_t address, int length, std::uint8_t mutex_token, std::uint8_t* out);
bool buildSramWrite(std::uint16_t address, int length, std::uint8_t mutex_token, std::uint8_t* out);

// Microseconds to wait between an SRAM read's command and its data phase. Added
// after the first archives; the default is 0.
int sramReadSettleMicros();

// Status of a completed command, as the device reports it.
enum class Status { kOk, kFailed, kBusy, kReady, kUnknown };

// The three control selectors the transaction uses.
struct Selectors {
    std::uint8_t mutex = 0;
    std::uint8_t command = 0;
    std::uint8_t data = 0;
};

// Fixed sizes the transaction is built around.
struct Limits {
    int command_bytes = 0;   // payload size of the command selector
    int chunk_bytes = 0;     // bytes per data transfer; see esp876_flash.hpp on
                             // why this must stay constant for a whole session
};

// False when no private layout module is linked in, in which case every other
// function here returns false and the flash feature reports itself unavailable.
bool available();

bool selectors(Selectors& out);
bool limits(Limits& out);

// Byte offset and length of a region, or false when this device has no such
// region. Offsets are region-relative; the engine only chunks through them.
bool regionExtent(Region region, std::uint32_t& offset, std::uint32_t& size);

// Build the command payload for one chunked read. `out` is `Limits::command_bytes`
// long. Read-only; the one flash write is buildFileWrite(), for calibration files
// only, and FlashReader::writeFile() holds the checks around it.
bool buildRead(Region region, std::uint32_t offset, int length,
               std::uint8_t mutex_token, std::uint8_t* out);

// Interpret the command selector's status payload.
Status status(const std::uint8_t* payload, int len);

} // namespace layout
} // namespace esp876
} // namespace cndcam
