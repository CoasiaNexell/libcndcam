# cndcam_calibstore

Where a camera module keeps its own calibration, and one interface over the
kinds of place there are.

## Responsibilities

- `ICalibStore` -- the rig for a mode, and the bytes the part holds as a backup
- `Esp876FlashStore` -- CND100, CND110: the eSP876's flash, read over the
  kernel's UVC Extension Unit, no vendor SDK (writes go through
  `cndcam_esp876_xu_probe`, below)
- `GmslEepromStore` -- CNS100, CNS101: the module EEPROM holding one calibration
  document, read and written
- `CalibEeprom` -- the EEPROM container itself (header, CRC, compression)
- `openCalibStore(model, target)` -- the right one for a product

## The two storages

| | eSP876 flash (CND100, CND110) | GMSL EEPROM (CNS100, CNS101) |
|---|---|---|
| what is stored | one calibration log per output resolution (a slot each), plus the chip's disparity and rectify tables | one calibration document, `format_version` 1, or 2 with a recalibration correction (CALIBRATION_FORMAT.md) |
| between resolutions | separate solves: K and T differ per slot | one solve; the modes are crops of it |
| read | yes, per slot | yes |
| write | yes, a slot's files together or not at all, over the same transport -- the chip's tables come from the vendor's calibration tool (eSPCalibrator), since how its rectify table is generated is not known | yes, after a schema check |

They are not made to share a representation. An eSP876 slot is a rig of its
own, which a document of one solve and its crops cannot hold without loss, and
nothing needs it to: a consumer asks either for the rig of the mode it runs
(`rectifyParamsFor`) and for a backup (`readFiles`).

On a CND module the slot a mode uses comes from the product's sheet (the
vendor's mode table): 1280x960 slot 0, 1280x720 slot 1, 640x480 slot 2. A mode
no slot is made for gets no rig -- there is no nearest match.

## Usage

### From the command line

Both tools are built with the SDK (`src/standalone`), next to the libraries.

**CNS100, CNS101 -- `cndcam_gmsl_calib_eeprom`.** A module has one calibration
EEPROM; `-l` opens it.

```bash
cndcam_gmsl_calib_eeprom show calib.yaml            # no hardware: how the schema reads the file
cndcam_gmsl_calib_eeprom -l info                    # header summary; never touches the payload
cndcam_gmsl_calib_eeprom -l read out.yaml           # the stored document ('-' or none: stdout)
cndcam_gmsl_calib_eeprom -l write calib.yaml [SN]   # parsed first, then stored; SN defaults to serial_num
cndcam_gmsl_calib_eeprom -l roundtrip calib.yaml    # write, read back, compare field by field
cndcam_gmsl_calib_eeprom -l raw                     # what is physically stored; no CRC check
cndcam_gmsl_calib_eeprom -l erase                   # fill the usable area with 0xFF, verified
```

The container is byte-compatible with `calib_studio eeprom`
(cndcam_calibration_tool): a part written by either is read by both. Take
`read` before any `write` -- it is the only backup there is.

**CND100, CND110 -- `cndcam_esp876_xu_probe`.**

```bash
cndcam_esp876_xu_probe --fs-scan <dir>      # every file the module records: the complete backup
cndcam_esp876_xu_probe --calib-scan [dir]   # the slots and the output size each describes; saved to dir
cndcam_esp876_xu_probe --flash-dump <dir>   # every readable flash region
cndcam_esp876_xu_probe --recover-xu ...     # flash reads failing with ENOBUFS: rebind uvcvideo first (root)

# Writes. Each runs its checks and stops without --commit.
cndcam_esp876_xu_probe --espcal-write <eSPCalibrator run dir> --serial <S> --backup <dir> --commit
cndcam_esp876_xu_probe --slot-write f <slot> <expected dir> <new dir> --serial <S> --commit
```

`--dev /dev/videoN` picks the module when there is more than one.

A CND module's Factory calibration is not write-protected, and it is the only
group the module has, so a write replaces it. Take `--fs-scan <dir>` once per
module before the first write and keep it -- it is the way back
(`--slot-write f <slot> <current> <that dir>`).

- `--espcal-write` takes an eSPCalibrator run made with
  `b_write_buffer_to_flash: false` that passed its QC, made on the module
  connected, and writes its tables to the slot they were made for, after saving
  that slot to `--backup`. Run the tool with the flash write off: left on, it
  writes the module itself -- also when its QC fails, and partly when the run
  is cut short.
- `--slot-write` writes a slot's files from a directory laid out as `--fs-scan`
  saves them, provided the module holds what `<expected dir>` says.
- Both write the slot's files together or not at all: every file is checked
  first, each is read back, and a failure writes the ones already sent back. A
  power loss part way through is not covered.
- Check the result against a board before keeping it. A run that passed its QC
  can still be off in scale by a few percent.

### From code

Link `cndcam::calibstore` and include `cndcam/calib_store.hpp`. What every
storage answers is on `ICalibStore`:

```cpp
#include "cndcam/calib_store.hpp"
#include "cndcam/rectify.hpp"

std::string err;
cndcam::CalibStoreTarget target;        // GMSL: side (Left), eeprom_path
                                        // eSP876: video_path, serial (empty: the first)
auto store = cndcam::openCalibStore(cndcam::DeviceModel::CNS101, target, err);
if (!store) { /* err says why */ }

std::printf("%s at %s, serial %s\n", cndcam::toString(store->storage()),
            store->location().c_str(), store->serial().c_str());

// The rig for the mode about to run. Exact or nothing.
cndcam::CalibModeRequest mode;
mode.width = 1920; mode.height = 1080;  // the rectified frame, per eye
mode.sensor_mode = 3;                   // GMSL only; -1 when the size alone is unambiguous
cndcam::StereoRectifyParams params;
if (!store->rectifyParamsFor(mode, params, err)) { /* no mode made for it */ }
cndcam::Rectifier rectifier(params);

// The bytes as the part holds them -- the backup.
std::vector<cndcam::CalibFileImage> files;
store->readFiles(files, err);           // name + bytes, e.g. "slot0_log.bin"
```

What only one storage has is on its own class:

```cpp
// GMSL EEPROM: the document itself, and writing it.
if (auto* g = dynamic_cast<cndcam::GmslEepromStore*>(store.get())) {
    std::string text;
    cndcam::StereoCalibration calibration;
    g->readDocument(text, calibration, err);         // the YAML and what it says
    g->writeDocument(new_text, "L2F50-002", err);    // parsed first; refused if not a calibration
    cndcam::CalibEepromInfo info;
    g->part().info(info);                            // header: valid/reason, length, crc, serial
}

// eSP876 flash: the slots one by one.
if (auto* f = dynamic_cast<cndcam::Esp876FlashStore*>(store.get())) {
    for (int slot : f->slots()) {
        cndcam::StereoRectifyParams p;
        f->readSlot(slot, p, err);                   // that slot's rig
        cndcam::Esp876SlotFiles raw;
        f->readSlotFiles(slot, raw, err);            // log, zd, rectify, yoffset tables
    }
}
```

A bench file can stand in for the EEPROM (`target.eeprom_path`, or
`GmslEepromStore::open(side, err, path)`), so code that writes a part can be
tried without one.

`cndcam-viewer`'s CNS session uses this to open a camera without a
calibration file: with Calibration set to EEPROM (the default) a module that
holds a calibration is used, and a module without one fails the open (there is
no stand-in: another unit's calibration gives wrong depth that looks right); with
File, the file picked and not the module (apps/CNDCAM_VIEWER.md).

## Errors

Every call that can fail has two forms. The original `bool f(..., std::string& error)` stays; next to
it is a form that returns a `cndcam::Status` (`StatusCode` + message), declared in
`cndcam/calib_status.hpp`:

| `bool` form | `Status` form |
|---|---|
| `Esp876FlashStore::open(path, error, serial)` | `openStore(path, serial)` |
| `Esp876FlashStore::readSlot` / `readSlotFiles` | `loadSlot` / `loadSlotFiles` |
| `GmslEepromStore::open(side, error, path)` | `openStore(side, path)` |
| `readDocument` / `writeDocument` / `replaceDocument` / `storeCorrection` | `loadDocument` / `saveDocument` / `replaceStoredDocument` / `saveCorrection` |
| `ICalibStore::rectifyParamsFor` / `readFiles` | `loadRectifyParams` / `loadFiles` |
| `CalibEeprom::open` / `write` / `replace` / `read` / `erase` | `openEeprom` / `writeText` / `replaceText` / `readText` / `eraseEeprom` |
| `openCalibStore(model, target, error)` | `createCalibStore(model, target, out)` |

The `Status` forms have their own names, not overloads, because `open(side, path)` would otherwise be
taken for `open(side, error)`. The code is picked from the reason: a missing node or file is
`DeviceNotFound`, an OS refusal is `PermissionDenied` or `DeviceBusy`, a wrong magic or CRC is
`CalibError`, and a call on an unopened store is `InvalidParam`.

```cpp
cndcam::GmslEepromStore store;
if (cndcam::Status s = store.openStore(cndcam::CameraSide::Left); !s.ok())
    std::cerr << s.toString() << "\n";   // e.g. DeviceNotFound: cannot open /dev/...: No such file or directory
```

## Boundary

- the eSP876 decode lives in `cndcam_depthcam` (`device_calibration.hpp`); this
  module uses its public API only
- the calibration format lives in `cndcam_rectify` (`rectify_params.hpp`)
- `calib_eeprom.cpp` depends on nothing but zlib and its header, so a tool that
  will not link the SDK compiles it as it stands (cndcam_calibration_tool does)

Linux only: both storages are reached through Linux interfaces (uvcvideo, sysfs).
