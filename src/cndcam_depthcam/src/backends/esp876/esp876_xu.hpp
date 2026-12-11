// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
// eSP876 UVC Extension Unit transport, through the kernel's uvcvideo driver
// (UVCIOC_CTRL_QUERY): no libusb and no custom driver.
//
// The device-specific values (which control, flags, addresses) live behind
// esp876_layout.hpp; everything here reports itself unusable when no layout
// module is supplied -- see that header.
#include "esp876_layout.hpp"
#include "esp876_restore.hpp"
#include "esp876_uvc_win.hpp"

#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace cndcam {
namespace esp876 {

// Extension Unit id, from the device's VC_EXTENSION_UNIT descriptor.
constexpr std::uint8_t kExtensionUnitId = 4;

// Which selector carries which operation, the register addresses and the flags
// are in the layout module. XuDevice reads them from there at open() and
// reports itself unusable when no layout module is supplied.

// Transfer sizes: uvcvideo requires each transfer to match the length the
// device reports for the control. Nothing here hardcodes the lengths; see
// esp876_flash.hpp for the one that must not be queried early.

// Result of interrogating the Extension Unit, for logging and for the probe
// tool. Lengths are 0 for a selector the device does not answer.
struct XuInfo {
    // UVC_GET_LEN per selector. -1 means "deliberately not queried": the flash
    // data selector's length is whatever the pending command says, so asking
    // with none pending latches a useless value into the driver's device-wide
    // cache and every later flash transfer fails with ENOBUFS until the module
    // is re-plugged. probe() skips it; see esp876_flash.hpp.
    int  length[256] = {};
    std::uint8_t caps[256] = {};  // UVC_GET_INFO per selector (bit0 GET, bit1 SET)
    bool present[256] = {};
    // Straight from VC_EXTENSION_UNIT. bNumControls is a count field and
    // bmControls a bitmap; on the G100+ they disagree -- see probe().
    std::uint8_t unit_id = 0;
    std::uint8_t num_controls = 0;
    std::uint8_t control_size = 0;
    std::uint8_t bm_controls[8] = {};
    std::string  guid;              // canonical 8-4-4-4-12 form
    std::uint16_t vendor_id = 0;    // confirms the descriptor belongs to the module
    std::uint16_t product_id = 0;
    bool         descriptor_read = false;
};

// Read a sysfs attribute of the USB device that owns a video node, e.g.
// "idVendor", "idProduct", "serial". Empty when the node or attribute is absent.
std::string readUsbAttr(const std::string& node_path, const char* attr);

// The eSP876's video-capture nodes, in pin order: [0] is the colour pin and
// also the only node that answers Extension Unit queries, [1] the depth pin.
// Metadata nodes are skipped. `serial_filter`, when non-empty, must appear in
// the device's USB serial, which is how one of several modules is chosen.
//
// Shared by the depth-camera and stereo-source backends: both need the same
// two nodes, and a second copy of this scan would be a place for them to drift
// apart.
bool findVideoNodes(const std::string& serial_filter, std::vector<std::string>& out);

// The USB interface a video node belongs to, as the kernel names it
// ("2-2:1.0"). Empty when the node is not a USB video node.
std::string usbInterfaceOf(const std::string& node_path);

// Clear uvcvideo's cached Extension Unit state without re-plugging the module,
// by unbinding the driver from the device's VideoControl interface and binding
// it again.
//
// What it recovers from: the driver learns a control's length from a single
// UVC_GET_LEN the first time anything touches that control, and from then on
// refuses every transfer of another size with ENOBUFS, for as long as it stays
// bound. The flash data selector's length is set by the pending command, so a
// query with none pending latches a useless length and every flash read fails
// until the binding goes -- see esp876_flash.hpp. A rebind is that, minus the
// cable. Verified by the vendor 100 times in a row (Q&A Rev. 0.3, Q4.2); the
// first flash command after it latches the right length again.
//
// Writing the driver's bind and unbind files needs root; without it this fails
// with `error` naming the two commands to run instead. Every video node of the
// device goes away and comes back, possibly under other numbers, so
// `control_node_after` is the control node as it reappeared. Nothing else may
// hold the device open while this runs.
bool rebindUvc(const std::string& node_path, std::string& control_node_after,
               std::string& error);

class XuDevice {
public:
    XuDevice() = default;
    ~XuDevice();
    XuDevice(const XuDevice&) = delete;
    XuDevice& operator=(const XuDevice&) = delete;

    // Only one video node of a multi-node device answers Extension Unit
    // queries -- the one that owns the VideoControl interface. On the G100+ that
    // is the first of four (/dev/video2 of 2..5); the others return ENOTTY.
    // Passing a directory-less device path, open() will not search for it.
    bool open(const std::string& device_path);
    void close();
#if defined(_WIN32)
    bool isOpen() const { return dev_ != nullptr; }
#else
    bool isOpen() const { return fd_ >= 0; }
#endif
    const std::string& path() const { return path_; }

    // Interrogate the unit: UVC_GET_LEN/UVC_GET_INFO per selector, plus the
    // VC_EXTENSION_UNIT descriptor via sysfs when it can be located.
    // Trust the descriptor's bmControls bitmap over its bNumControls count.
    bool probe(XuInfo& out) const;

    // Raw transport. `len` must equal the selector's UVC_GET_LEN.
    bool setCur(std::uint8_t selector, const std::uint8_t* data, int len) const;
    bool getCur(std::uint8_t selector, std::uint8_t* data, int len) const;

    // Register access. A write is followed by a busy check: read the same
    // control back and retry while the busy bit the layout names is set.
    // Named access. The address and which space it lives in come from the
    // layout, so no caller names a number and adding a register touches only
    // the layout module. False when no layout module is supplied.
    bool readRegister(layout::Register reg, std::uint8_t& value) const;
    bool writeRegister(layout::Register reg, std::uint8_t value) const;

    // Raw access, for diagnostics where the address genuinely comes from the
    // operator at runtime -- a debug tool taking a hex argument, say. Passing an
    // address here discloses nothing; the vendor's addresses are still only in
    // the layout module.
    //
    // Each is a request and a read on one selector, held under a lock like the
    // sensor pair below, so threads may share a device.
    bool readRawRegister(std::uint16_t address, bool is_hw, std::uint8_t& value) const;
    bool writeRawRegister(std::uint16_t address, bool is_hw, std::uint8_t value) const;

    // A 16-bit register of one of the image sensors behind the chip, through
    // its I2C pass-through. `port` is the chip's sensor port, 0 or 1; `slave`
    // the sensor's 8-bit I2C address.
    //
    // A read is two transfers on one selector, so the pair is held under a
    // lock: a write from another thread landing between them would hand the
    // read the write's echo. Safe across threads with each other; not against
    // close().
    bool readSensorRegister(int port, std::uint8_t slave, std::uint16_t address,
                            std::uint16_t& value) const;
    // A sensor holds what is written until it is powered down or something
    // else writes it -- the module's own AE loop, while that runs.
    bool writeSensorRegister(int port, std::uint8_t slave, std::uint16_t address,
                             std::uint16_t value) const;

    // Any other device on a sensor port's I2C bus -- an EEPROM, a temperature
    // sensor -- through the same pass-through, with the register address and
    // the data each 8 or 16 bits wide as that device wants. `port` and `slave`
    // are as above. An 8-bit value comes back in the low byte.
    //
    // A device that is not there is not an error here: the read still
    // succeeds, with every data bit set (0xFF, 0xFFFF), and no status bit says
    // otherwise. A caller looking for a device compares against that.
    bool readI2c(int port, std::uint8_t slave, std::uint16_t address, bool address16,
                 bool data16, std::uint16_t& value) const;

    // Enable the hardware post-process block. It is not on by default and is
    // stated to matter for depth quality, so the backend writes it after
    // STREAMON -- starting the stream reinitialises it.
    //
    // The value to write derives from what the register currently holds, and
    // that derivation is in the layout module, so nothing about it appears
    // here. `readback` is the post-write value; ask
    // layout::postProcessEnabled() what it means rather than testing a bit,
    // because the enable and disable patterns overlap. `precondition_held` is
    // vestigial -- see layout::buildPostProcessValue().
    bool setPostProcess(bool enable, std::uint8_t& readback, bool& precondition_held) const;

    // Write the layout's depth-quality block for this USB product once depth
    // is flowing; see layout::depthQualitySetup().
    // `total` is the block's length (0: the layout has none for this product),
    // `applied` how many steps read back as written. False at the first step
    // that fails; lastError() says how (EIO: read back
    // differed).
    bool applyDepthQuality(std::uint16_t product_id, int& applied, int& total) const;

    // The chip's sparse mode; see layout::sparseModeLayout(). False throughout
    // when the layout does not know it.
    //
    // There is no off value: off is what the registers held before. So the
    // caller reads them first (readSparseRegisters), turns the mode on, and to
    // turn it off writes that reading back (restoreRegisters). Starting a
    // stream resets them, which makes the reading stale.
    //
    // restoreRegisters writes every entry even after one fails, and reports
    // which did not hold in `report` (indices into the snapshot). False when
    // any failed; lastError() is the first failure's.
    struct RegisterSnapshot {
        static constexpr int kMax = 12;
        int           count = 0;
        std::uint16_t address[kMax] = {};
        bool          is_hw[kMax] = {};
        std::uint8_t  value[kMax] = {};
    };
    static bool sparseModeAvailable();
    // The largest value field `index` holds, or -1.
    static int sparseParamMax(int index);
    bool readSparseRegisters(RegisterSnapshot& out) const;
    bool restoreRegisters(const RegisterSnapshot& snapshot, RestoreReport* report = nullptr) const;
    // Turn the mode on with these field values (cndcam::SparseParam order).
    bool enableSparseMode(const int* params, int count) const;
    // One field, while the mode is on. EINVAL: out of its range.
    bool writeSparseParam(int index, int value) const;

    // Last errno from a failed transport call, for diagnostics.
    int lastError() const { return last_errno_; }

private:
    // Read-modify-write of one field, verified by reading it back (EIO).
    bool writeField(const layout::RegisterField& field, std::uint8_t in_place) const;
    bool query(std::uint8_t selector, std::uint8_t request,
               std::uint8_t* data, int len) const;

    int         fd_ = -1;
#if defined(_WIN32)
    // The device's shared media source; see esp876_uvc_win.hpp.
    std::shared_ptr<win::UvcDevice> dev_;
#endif
    std::string path_;
    mutable int last_errno_ = 0;
    // One SET_CUR/GET_CUR pair at a time across the whole device, sensor and
    // chip registers alike: the firmware answers both selectors from one
    // place, so a sensor read landing between a chip register's SET_CUR and
    // GET_CUR corrupts the register access.
    mutable std::mutex transfer_mutex_;
};

} // namespace esp876
} // namespace cndcam
