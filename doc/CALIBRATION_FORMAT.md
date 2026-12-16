# Stereo calibration file format (format_version 1, and 2 with a correction)

**One file is one module's whole calibration**: the geometry that does not
depend on resolution, solved once, and per output mode only what differs. A GMSL
module's EEPROM holds this text verbatim.

It is an OpenCV `FileStorage` YAML document; matrices keep their
`!!opencv-matrix` form. The only implementation is
`cndcam_rectify/src/rectify_params.cpp` (`loadStereoCalibrationYaml`,
`parseStereoCalibrationYaml`, `saveStereoCalibrationYaml`,
`emitStereoCalibrationYaml`); `cndcam_calibration_tool` compiles the same file.

The earlier layout -- one flat file per resolution, `left_K` ... `Q` at the top
level -- was a trial and is not read.

---

## 1. Why one solve and a list of modes

Measured across six units, two distortion models and six modes each:

| field | difference between modes |
|---|---|
| `D`, `R`, `T`, `R1`, `R2`, `fx`, `fy`, baseline | **0** (`R1`/`R2` below 1e-16) |
| `K` principal point | shifted by exactly the sensor read-window origin |
| `P1`/`P2`/`Q` | the rectified frame's `f`, `cx`, `cy` (each mode's minimum crop) |
| size | the mode's output |

Every S5K3LU mode is a pure crop of the binned 2000x1500 frame (scale 1.000), so
the lens and pixel pitch are the same in every mode and only the window moves.
One solve plus, per mode, a window origin and three frame numbers rebuilds every
per-mode calibration to within 1.4e-14 -- the rule in section 5 is that
reconstruction.

Separate per-mode documents can disagree: one mode replaced by another
calibration and nothing notices. Here they cannot -- the numbers they would
disagree about exist once.

---

## 2. Shape

```yaml
%YAML:1.0
---
format_version: 1
serial_num: "L6-001"                  # required. Module identity
stereo_model: "cns100"                # optional
calibrated_at: "2026-10-15T08:38:45Z" # optional, ISO 8601 UTC
calibration_source: host_target       # optional: host_target | device_flash | device_eeprom | estimated
distortion_model: rational_polynomial # required: none | plumb_bob | rational_polynomial | equidistant

sensor: [ 2000, 1500 ]                # required. The frame all windows are in

solve:                                # required. Resolution-free geometry
   window: [ 0, 0, 2000, 1500 ]       # where the solve's images sat in the sensor frame, x y w h
   left_K: !!opencv-matrix ...        # relative to solve.window
   left_D: !!opencv-matrix ...
   right_K: !!opencv-matrix ...
   right_D: !!opencv-matrix ...
   R: !!opencv-matrix ...             # right relative to left
   T: !!opencv-matrix ...             # metres
   baseline_m: 0.0589
   R1: !!opencv-matrix ...            # rectifying rotations -- resolution-free
   R2: !!opencv-matrix ...
   quality: { ... }                   # optional, section 4.1

qc_at: "2026-10-16T09:12:00Z"         # optional. When the per-mode QC was taken
qc_tool: "calib_studio 0b901c2"         # optional. Which build judged it

modes:                                # required, at least one
   -
      sensor_mode: 2                  # the driver's sensor_mode; -1 when unknown
      read: [ 40, 30, 1920, 1440 ]    # window the sensor delivers, x y w h
      rect: [ 1920, 1440, 803.69, 944.97, 738.31 ]   # output w h, f cx cy
      qc: { ... }                     # optional, section 4.2
   -
      sensor_mode: 1                  # a wide read: 2000x1500 in, 1920x1440 out
      read: [ 0, 0, 2000, 1500 ]
      rect: [ 1920, 1440, 792.72, 935.29, 725.85 ]
```

Lengths are metres, angles degrees, windows and pixel coordinates are pixels of
the `sensor` frame.

### 2.1 S5K3LU windows (binned 2000x1500)

| sensor_mode | size | origin | max fps |
|---|---|---|---|
| 1 | 2000x1500 | 0, 0 | 30 |
| 2 | 1920x1440 | 40, 30 | 30 |
| 3 | 1920x1080 | 40, 210 | 30 |
| 4 | 1280x960 | 360, 270 | 60 |
| 5 | 1280x720 | 360, 390 | 60 |
| 6 | 640x480 | 680, 510 | 120 |

Every window is centred in the 2000x1500 frame. A mode is matched by its window,
so a file whose windows differ from the ones the driver reports finds no mode
and does not open. `queryCnsSensorModes()` (`cndcam/gmsl_device_probe.hpp`)
attaches the same origins (`read_x`, `read_y`) by size to the modes the driver
lists, and `CnsGmslAdapter::sensorModes()` publishes them. Mode 0 (4000x3000) is a
different scale and has no origin in this frame.

---

## 3. Fields

**`solve.window`** -- `left_K`/`right_K` are relative to it. A solve made from
1920x1440 frames has `[40, 30, 1920, 1440]`.

**`left_D`/`right_D`** carry 4 terms for `equidistant`, 5 for `plumb_bob`, 8 for
`rational_polynomial`; the count must match `distortion_model`.

**`R1`/`R2`** are stored because recomputing them needs `stereoRectify`. A
reader expands a mode with arithmetic only.

**`modes[].read`** is the rectifier's input size and position.
**`modes[].rect`** is its output: size, then the frame shared by both eyes. The
frame is the result of a search (the smallest crop with no black pixels, or for
a wide read the window that fits without zoom), so it is stored, never
recomputed. Modes are told apart by `read` plus the output size: the native
1920x1440 and the 1920x1440 read out of 2000x1500 are different modes.

Not in the file: per-view audits, depth-check bins, thresholds (they stay in the
producer's reports); the solve's own unrectified framing (`stereoRectify`
alpha=-1 rebuilds it from `K D R T`); a second distortion model.

---

## 4. Quality

### 4.1 `solve.quality` -- about the solve

| key | meaning |
|---|---|
| `num_views` | views in the solve |
| `rms_stereo` | the solver's residual on its own views. In-sample: never compare it across units |
| `z_min_m`, `z_max_m` | board-centre distance span. Outside it is extrapolation |
| `dist_ratio_z`, `z_log_ks`, `z_band_min`, `z_bands` | span and shape of the distance distribution |

### 4.2 `modes[].qc` -- measured in that mode

Modes from one solve do not share a verdict. The largest window shows the
distortion model's edge; the smallest loses board corners off-screen. So one
mode can fail while the others pass, and the module carries a verdict per mode, measured on frames cut to that mode's
window and rectified with that mode's frame.

| key | meaning |
|---|---|
| `verdict` | `pass` / `fail` by the producer's thresholds at `qc_tool` |
| `failed` | checks that did not pass |
| `views` | pairs with the board found in this window |
| `rms` | left, right reprojection rms in this window |
| `epipolar_dy` | vertical disagreement after rectification: median, p95 |
| `epipolar_edge` | the same on the outer tenth of the width: rms, max |
| `depth_error_max_pct` | board distance vs stereo distance, worst per-distance bin |
| `coverage` | left, right |
| `pose_diversity_deg` | pose spread of the views found in this window |
| `src_lost_pct` | left, right share of source pixels the frame discards |

**`epipolar_*` are the numbers to read.** `rms` says the model fits the views it
was built from; a rig that moved after the capture still fits perfectly, and
only the epipolar numbers on frames taken afterwards show the move.

**`epipolar_edge` splits the cause.** Edges bad while the median stays clean is
the distortion model running out of terms; both bad is extrinsic.

**A verdict belongs to its tool.** Thresholds change; the same numbers then
judge differently. `qc_at` and `qc_tool` say which judgement it is, and the
numbers are kept so it can be judged again.

**Absent is not passed.** A mode without `qc` was not measured. Only measured
values are written: a key that is missing was not measured, never zero.

---

## 5. Expanding a mode

A reader picks one mode and turns it into `StereoRectifyParams`, the
one-resolution struct the rectifier and depth pipeline consume
(`expandCalibrationMode`):

```
dx = solve.window.x - mode.read.x
dy = solve.window.y - mode.read.y

K            = solve.K with cx += dx, cy += dy        (each eye)
D R T R1 R2  = the solve's
input size   = mode.read w, h
output size  = mode.rect w, h

f, cx, cy    = mode.rect[2..4]
tx           = (R2 * T).x                              (rectified baseline, signed)
P1 = [ f 0 cx 0 ;  0 f cy 0 ;  0 0 1 0 ]
P2 = [ f 0 cx f*tx ;  0 f cy 0 ;  0 0 1 0 ]
Q  = [ 1 0 0 -cx ;  0 1 0 -cy ;  0 0 0 f ;  0 0 -1/tx 0 ]
```

`test_calib_format` checks this against `cv::stereoRectify` to 1e-9.

**Units cannot mix.** `P2[0][3]` and `Q[3][2]` are derived from `T`, so a file
cannot hold metres in one and millimetres in the other. What remains to check is
`T` itself: `|T|` must agree with `baseline_m` within 10%, which a millimetre `T`
fails by a factor of 1000.

---

## 6. What a reader refuses

1. `format_version` other than 1 or 2, or missing; a 2 without its `correction`
   block (section 10), or a correction larger than 3 degrees or 5 % of scale
2. a required key missing: `serial_num`, `distortion_model`, `sensor`, the
   `solve` matrices, at least one mode
3. `D` length that disagrees with `distortion_model`
4. `solve.window` or a `read` outside `sensor`
5. **a `read` outside `solve.window`** -- the distortion model has seen nothing
   there, and a polynomial extrapolated past its data is where it folds
6. two modes with the same `read` and output size
7. a `rect` with `f <= 0`, or `R2*T` with no x component
8. `|T|` and `baseline_m` disagreeing (section 5)

And when opening a camera:

- **No nearest mode.** If no mode matches what is being opened, do not open. A
  calibration for another resolution looks right in the image and is not.
- **Cross-check the window.** If the driver reports a different read window for
  that sensor mode than the file names, refuse: the calibration is off by the
  difference, which shows as a few pixels of disparity and nothing else.
- **Say when QC failed or is absent.** Whether to refuse such a mode is a product
  decision; saying so is not.

A file whose modes all have `sensor_mode: -1` (made before the mode was
recorded) is matched by read size alone.

---

## 7. Where a calibration is looked for

`cndcam-viewer`'s CNS session takes the first of these that answers, then picks
the mode for the sensor mode and size it is about to open (always the mode whose
output is the size it reads; a wide read is not offered):

1. Calibration **File** in the panel: that file, and the module is not asked
   (an image pair always takes a file)
2. Calibration **EEPROM** (the default): **the module's own calibration EEPROM**
   (one per module), then the product profile's path

It prints the mode, its window and where the calibration came from on every run.

---

## 8. Storage

| | |
|---|---|
| File | this document, `.yaml` |
| GMSL EEPROM | the same text **verbatim** in the `3LUY` container (magic, version, CRC32, length, side, serial, payload; deflate when needed), in the module's one calibration EEPROM. One solve with eight modes and their QC is about 6.3 KB uncompressed, inside the 8128-byte payload even without compression |
| eSP876 flash | the vendor's binary block, decoded straight into one `StereoRectifyParams` (section 9) |

Verbatim storage means the bytes read back are the bytes written.

---

## 9. eSP876 flash

The module's own block carries one resolution under vendor names.
`decodeEsp876CalibrationBlock()` fills a `StereoRectifyParams` directly; it does
not go through this file.

| this schema | eSP876 block | note |
|---|---|---|
| `left_K` / `right_K` | `CamMat1` / `CamMat2` | |
| `left_D` / `right_D` | `CamDist1` / `CamDist2` | 8 terms -> `rational_polynomial` |
| `R` / `T` | `RotaMat` / `TranMat` | T millimetres -> metres |
| `R1` / `R2` | `LRotaMat` / `RRotaMat` | |
| `P1` / `P2` | `NewCamMat1` / `NewCamMat2` | `P2[0][3]` mm*px -> m*px |
| `Q` | `ReprojMat` | `Q[3][2]` 1/mm -> 1/m |
| input size | `InOutDim` | frame width covers both eyes side by side |
| `serial_num` | the block's serial | |

Three lengths need converting and all hide inside a matrix: `T`, `P2[0][3]`,
`Q[3][2]`. `InOutDim` describes the frame, not an eye: 2560x720 for a 1280x720
model.

---

## 10. Recalibration correction (format_version 2)

A rig drifts after it is calibrated, and the rows of its rectified images stop
lining up. Recalibration measures that from ordinary frames and expresses it as a
small re-aim of the right eye's rectification (`cndcam/rectify_correction.hpp`):

```yaml
format_version: 2
...
correction:
   pitch_rad: 1.62e-03      # about the rectified x axis: rows shift
   roll_rad: -2.8e-03       # about the optical axis: rows tilt across the image
   vscale: 6.0e-04          # right-eye vertical scale relative to the left, minus 1
   measured_at: "2026-11-04T12:00:00Z"   # optional, and the rest below
   method: "calib_studio rectify, 30 frames"
   samples: 4911
   dy_rms_before: 1.15      # px, rows, without it
   dy_rms_after: 0.58       # and with it
   dy_median_before: 0.91   # px, |rows| median and p95, without and with it
   dy_median_after: 0.27
   dy_p95_before: 2.10
   dy_p95_after: 0.62
```

The `dy_*` figures are over scene matches, not board corners: they say what the
recalibration measured, and are not `modes[].qc`'s `epipolar_dy`.

The live tools measure it with one implementation,
`cndcam::RecalibrationSession` (`cndcam/recalibration_session.hpp`): the viewer's
Calibration view and `calib_studio rectify`. `cndcam_stereo_recal` runs the same
estimator over saved pairs ([usage](../src/tools/stereo_recal/README.md)). A GMSL
module's EEPROM is written through `GmslEepromStore::storeCorrection`, which backs
up what the part holds first and reads the result back.

`expandCalibrationMode` applies it as `R2' = M * R2`, with
`M = diag(1, 1 + vscale, 1) * Rz(roll_rad) * Rx(-pitch_rad)`, after building P1,
P2 and Q from the solve as it was measured -- so the baseline and the depth scale
are the measured ones, and a turn about the vertical axis (yaw), which shows only
in the depth scale, is not part of it. One correction serves every mode.

- **The solve is not changed.** Removing the block restores it exactly, and a
  file is written as version 1 whenever it carries no correction, so a reader
  that knows only version 1 keeps reading every file that does not need more.
- **Folding instead.** A writer may instead multiply the correction into
  `solve.R2` and write version 1 with no block (`CorrectionStorage::FoldIntoSolve`).
  This overwrites the calibration: every reader applies the result, nothing
  records what it was, and a later recalibration is measured against it. Keep
  the file from before if it may be wanted back. R2 is then not orthonormal when
  `vscale` is not 0, which nothing that consumes it requires.
- **`modes[].qc` is not carried over silently as if re-measured.** Storing a
  correction leaves each mode's `qc`, and `qc_at` / `qc_tool`, as they were: the
  verdict of the rectification before it. A mode's `qc` describes the stored
  rectification only when it was measured again after the correction -- with a
  ChArUco board, the way the factory QC measures (`calib_studio rectify`, board
  QC). That writes the `qc` of the one mode it ran in (its `views` are then the
  board pairs) and sets `qc_at` / `qc_tool`, as `calib_studio qc --write-back`
  does; the other modes keep their verdicts from before. `qc_at` is one per
  file, so it says when the last mode was judged, not that every mode was. With
  a block, `qc_at` earlier than `correction.measured_at` does mean no mode was
  judged with the correction. The tools also judge the scene's row
  error against the QC's rectification limits (`cndcam::judgeRowError`), but
  only to show: scene matches are not board corners, and yaw, which does not
  show in the rows, shows in the depth error only a board can measure.
- A change larger than 3 degrees or 5 % against what the calibration applies now
  is refused, whichever way it is stored: that is not drift but a different rig,
  to be recalibrated with a target. A block is also refused on reading when it
  is larger than that against the solve.

---

## 11. Calibration temperature & thermal drift metadata (optional `thermal`)

A calibration solve (and the EEPROM on CNS101 / CND modules) may carry an optional
`thermal` map recording the temperature at which the views were captured and/or
the model's thermal drift coefficients (focal expansion, vergence disparity shift,
and epipolar row shift). Absence leaves `thermal.present` false and does not
change `format_version`:

```yaml
thermal:
   model_profile: cns101
   t_cal_c: 29.4          # representative temperature across kept views (degC)
   t_min_c: 27.1
   t_max_c: 32.8
   samples: 45
   t_knee_c: 28.0
   t_upper_c: 40.5
   alpha_f_per_c: 2.19e-04
   dd_slope1_px_per_c: -4.28e-02
   dd_static_px: 0.0
   reference_fx_px: 780.0
   dy_slope_px_per_c: 2.20e-02
   measured_at: "2026-12-16T03:00:00Z"
   method: "capture_qc_log+thermal_drift"
```

