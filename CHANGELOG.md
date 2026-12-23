# Changelog

All notable changes to libcndcam are recorded in this file.

The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and versions follow
[Semantic Versioning](https://semver.org/spec/v2.0.0.html). Each version matches the `release_X.Y.Z` tag
it was built from, and the library reports the same number at run time (`cndcam::libraryReleaseVersion()`).

<!--
How to write an entry:
- One line per change a user can notice, not one per commit.
- Sections in this order, and only the sections that have entries:
  Added, Changed, Deprecated, Removed, Fixed, Security.
- Put **BREAKING:** at the start of a line when existing code, configuration or usage has to change.
- Name the product, the platform or the API the change applies to (CND100, CND110, CNS100, CNS101,
  Jetson, Linux PC, Windows, cndcam-viewer, SW ISP, Tutorials, C API).
- Under "Requires", list the versions of the separately shipped packages this release needs.
- Keep XU or register access to the CND chip, customer names, development board names and
  references to non-public material out of this file.
-->

## [Unreleased]

### Added

- Jetson NSDNet: support TensorRT engines that emit disparity and an FP32 confidence mask alongside
  existing disparity-only engines. For engines with confidence, the host and CUDA paths zero
  disparity inside the left confidence box and wherever confidence is below the cutoff before
  converting to metric depth. The box uses a 0.1 threshold and includes nearby black regions
  connected across short gaps within the left sixth of the image.
- cndcam-viewer (CNS): configure the NSDNet confidence cutoff with `startup.cns.depth_threshold`
  in `cndcam_config.yaml` (default 0.5). A value of 0 disables the per-pixel cutoff and keeps
  the confidence box.
- cndcam-viewer: add default-on `Surface triangles` for USB depth and GMSL stereo 3D views on
  host and CUDA paths. Connect adjacent depth-grid samples with perspective-correct surface
  interpolation to reduce gaps, and reject missing samples and depth discontinuities above
  `Max depth edge (m)` (default 0.05 m).

- CND110: the module's board temperature can be read in degrees Celsius (`IDeviceTemperature::readTemperature()`),
  from both `IDepthCamera` and `IStereoRawSource`.
- cndcam-viewer: the CND session's Log shows the module temperature under `[Temperature]`, refreshed once a second.
- CNS100, CNS101 (CS camera board): the board temperature can be read in degrees Celsius
  (`IStereoBoardTemperature::boardTemperature()`, `Result<double>`) from `IStereoRawSource`. It needs the camera
  driver 1.7.4 (`resource/driver` BSP 13d007b), which adds the read-only V4L2 control
  `camera_board_temperature`; an ES board has no sensor, and the source does not offer it there. A failed read
  says why: NotSupported, Disconnected, IoError or BackendError, with the driver's errno.
- cndcam-viewer: the CNS session's Log shows the camera board temperature under `[Temperature]`,
  refreshed once a second; `-` without a sensor, and a failed read is logged once per reason. In both
  sessions `[Temperature]` shows the value alone, without a Module or Board label.

### Changed

- **BREAKING:** Jetson NSDNet replaces the bundled v1.0 TensorRT engines with v1.2 engines for
  JetPack 6.2.1 and 7.2.2. Both the 20 mm and 60 mm baselines have disparity-only and confidence-map
  variants. The default cndcam-viewer config uses the v1.2 disparity-only engines. Update custom
  configs that reference the old bundled filenames.
- Tutorials: the stereo camera example (`config_from_cam.json`) now uses the NSDNet v1.2
  disparity-only engine for the 60 mm baseline.
- The Jetson NSDNet model READMEs report v1.2 accuracy, inference latency and estimated FPS for
  both JetPack versions, with separate performance figures for inference with a confidence map.
- cndcam-viewer: USB depth and GMSL stereo 3D views now use the same Z16 point-cloud processing on
  host and CUDA paths, including radius outlier filtering and optional voxel downsampling. The 3D
  view uses the 0.2–6 m depth range and keeps the first valid filtered cloud's centroid as its
  rotation and zoom pivot until Reset.

### Removed

- Jetson NSDNet: remove the v1.2 Small TensorRT engines at 640x480 for JetPack 6.2.1 and 7.2.2,
  for both 20 mm and 60 mm baselines, including disparity-only and confidence-map variants.
  Use the corresponding Nano engines at 640x480.

### Fixed

- cndcam-viewer (CND 3D): in `L'+R'+D` mode, use the rectified left image as the point-cloud
  texture instead of the combined left and right image.

## [1.0.0] - 2026-12-10

**Requires:** Jetson: Nexell SW ISP (`libnexell-swisp`) 0.10.x, the `+jp6` package on JetPack 6.2.1
(CUDA 12.6, OpenCV 4.10) or the `+jp7` package on JetPack 7.2.2 (CUDA 13.2, OpenCV 4.14), with OpenCV
in `/usr/local`.

### Added

- Python: the `cndcam` module (pybind11, `CNDCAM_BUILD_PYTHON`, default ON; skipped without the Python
  development files). It binds the CND and CNS cameras, `Pipeline` and `StereoPipeline`, the
  capabilities, depth, rectification, calibration storage and, in a SW ISP build, the ISP settings;
  images are numpy arrays and failures raise `cndcam.Error`. See `python/README.md`.
- ROS 2: the `cndcam_ros` package (Humble on JetPack 6, Jazzy on JetPack 7). CND100 and CND110 run as
  `usb_camera_node`; CNS100 and CNS101 as `gmsl_capture_isp_node` and `stereo_depth_node` in one
  container, under the same topic names. Width, height and fps come from the launch file or a
  parameters file. The CNS nodes refuse to start only without a usable calibration; odd values are
  logged once as warnings. See `ros2/README.md`.
- Jetson: JetPack 7.2.2 is supported beside JetPack 6.2.1. The configure step reads the JetPack
  (`-DCNDCAM_JETPACK_MAJOR=<6|7>` overrides it), takes the matching SW ISP package and points
  `resource/models` at `models_jetpack6.2.1` or `models_jetpack7.2.2`; a JetPack upgrade
  reconfigures on the next build. The Nexell SW ISP 0.10.0 comes as one package for each JetPack
  (`prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp6_arm64.deb`, `libnexell-swisp_0.10.0+jp7_arm64.deb`),
  where 0.9.2 had one for JetPack 6 (`libnexell-swisp_0.9.2_arm64.deb`).
- CNS100, CNS101: `resource/driver/tools/build.sh` builds the camera driver for JetPack 6 (L4T R36)
  or JetPack 7 (R39), detected or chosen with `--jetpack 6|7` (an unknown or missing JetPack stops
  the build instead of building for JetPack 6), and for the camera board with `--board ES|CS`
  (default ES; on a CS board the driver picks the module node from the board EEPROM). The `--install`
  package is named after both, for example
  `cndcam-camera_l4t36.4_ES_arm64.deb`.
- Linux, Jetson: `cmake --install` installs cndcam-viewer to `<prefix>/bin`, `cndcam_config.yaml` to
  `<prefix>/etc/cndcam/` (a relative prefix is resolved from the current directory) and, in a Jetson
  NSDNet build, the NSDNet engines for the build's JetPack to `<prefix>/lib/cndcam/models/`; the
  installed config names the installed engines, so the installed viewer runs without the source
  tree. A viewer built for one JetPack warns when it runs on another.
- Jetson, Linux PC: the SGBM depth backend runs on CUDA in a build with `CNDCAM_WITH_CUDA` and OpenCV
  `cudastereo` (`cv::cuda::StereoSGM`), and on the CPU in every other build; there is no run-time
  choice. Host input still returns host depth and colour; device input from `StereoPipeline` stays
  on the device (`Frame::cuda_depth`). `Frame::depth_compute` says which path ran,
  `sgbmCudaAvailable()` whether the build and machine have the CUDA one, and
  `ICalcDepth::deviceOutputForHostInput()` lets a backend keep host input on the host. On CUDA the
  disparity range is 64, 128 or 256, there is no WLS (cndcam-viewer hides the WLS rows), P1/P2 are
  `sgbm_cuda_p1`/`sgbm_cuda_p2`, and 8-path mode uses 4 paths, with one warning, where the matched
  size is too large for 8 (1920x1440 and 2000x1500 at 128 disparities).
- CND100, CND110, CNS100, CNS101: `Frame::disparity_baseline_m` is set for CND chip depth and SGBM
  depth too, so depth can be turned into disparity. The CNS SGBM engine publishes its
  disparity in `Frame::disparity`, on the depth grid.
- CNS100, CNS101: NSDNet can return raw FP32 disparity in `Frame::cuda_disparity` with
  `StereoParams::model_cuda_disparity_output` (default off).
- CND100, CND110: the stereo raw source (L+R) answers `IExposureControl` and `IWhiteBalanceControl`,
  and cndcam-viewer shows Auto Exposure, Exposure, Auto White Balance and White Balance in HW Controls
  for L+R as for the other CND modes.
- cndcam-viewer: the CND Sparse view has a Factory Reset button. It returns the camera to its default
  depth settings and every parameter to its default, and removes the saved values file, so the next
  Enable or the next open starts from the defaults too. Sparse mode stays on through it and turns off
  cleanly afterwards.
- cndcam-viewer (CNS 3D): every host stereo frame (SGBM and NSDNet) builds its point cloud from Z16
  depth, on the host and CUDA paths, with Point Cloud Filters for radius-based outlier removal and
  optional voxel downsampling.
- cndcam-viewer: the Validation tab's measured area can be 20, 40, 60 or 80% of the picture's width
  and height, chosen with ROI on the toolbar, and can be dragged anywhere on the picture (Center puts
  it back). 20% at the centre is the default. The results show the size and place used.
- cndcam_imageviewer: `DeviceSelector::refresh_while_selected` and `SparseModeControls::on_factory_reset`.
- Jetson: `-DCNDCAM_BUILD_SWISP_CONFORM=ON` (default OFF) builds the SW ISP conformance test in
  `prebuilt/nexell_swisp/test/`.
- SW ISP: the 0.10.0 user guide and API reference, in English and Korean
  (`prebuilt/nexell_swisp/doc/`).
- SW ISP: usage profiles of your own in `/var/lib/nexell_swisp/usage/<name>.yaml`; the package creates
  the folder and keeps it across updates.

### Changed

- License: libcndcam is now under the Apache License 2.0 (`LICENSE`, `NOTICE`); source files carry
  SPDX headers. `prebuilt/nexell_swisp/` and the driver BSP submodule keep their own licenses.
- **BREAKING:** Jetson: the SDK uses Nexell SW ISP 0.10.0 (`find_package(nexell_swisp 0.10)`), which
  replaces 0.9.x and whose ABI differs: `cndcam::IspConfig` grew, and with it `StereoOpenParams`, so
  applications built against the previous SDK must be rebuilt. New `IspConfig` fields, settable at
  open and through `IStereoIspControl` while streaming: `luma_nr.method` (`LumaNrMethod`) and
  `radius`, `chroma_nr.radius` and `coarse_radius`, `sharpen.gain_floor`, `tone.toe_sigmas` and
  `shading` (`ShadingConfig`). `luma_nr` and `chroma_nr` are now `LumaNrConfig` and `ChromaNrConfig`,
  which start with the same `enabled` and `strength`.
- **BREAKING:** Jetson: the SDK no longer builds without the Nexell SW ISP when Jetson capture (the
  CNS camera) is on. The configure step checks the installed `libnexell-swisp` against the package
  for the installed JetPack and, when it is missing or another version (newer ones too), installs
  `libnexell-swisp_0.10.0+jp6_arm64.deb` or `+jp7` with `sudo apt-get`, asking for the sudo password.
  With `-DCNDCAM_SWISP_AUTO_INSTALL=OFF` (default ON) it stops with the command to run instead. An
  installed 0.9.x is replaced this way. It compares the version only, so another build of 0.10.0 is
  reinstalled by hand (`sudo apt install --reinstall`). In 0.9.2 the SDK was built without the CNS
  camera after a warning. To build for CND cameras only, configure with
  `-DCNDCAM_WITH_JETSON_CAPTURE=OFF`.
- **BREAKING:** Linux PC, Windows, and Jetson without the CNS camera: the SDK no longer carries the
  Nexell SW ISP's settings where it has no SW ISP. `cndcam/isp_config.hpp`, `cndcam/isp_config_io.hpp`,
  `StereoOpenParams::isp` and `IStereoIspControl` exist only in a build with `libnexell-swisp`, and
  `nexell/swisp/isp_config.hpp` is no longer installed with the SDK. The new header
  `cndcam/build_config.hpp` says which build this is (`CNDCAM_WITH_SWISP`); code that also builds
  without the SW ISP puts its uses under `#if CNDCAM_WITH_SWISP`. In the Python module the same build
  has no `cndcam.swisp` settings, `StereoOpenParams.isp` or `as_stereo_isp_control()`. cndcam-viewer
  there ignores a preset's ISP settings other than gain and exposure, with one message.
- **BREAKING:** SW ISP: the installed profiles are one sealed file, `profiles/cns/module.bin`, instead of
  `profiles/cns/module.yaml` and the files beside it. A `module_profile` other than the installed one
  fails to open with the released SW ISP (`NotSupported`); a board's own changes go in
  `/var/lib/nexell_swisp/overrides.yaml`.
- **BREAKING:** SW ISP: the installed usage profiles are `view_low_light` (the module's default, 200 lux
  and below) and `view_high_light` (400 lux and above); `view` and `depth` are gone.
- **BREAKING:** SW ISP: tuning is fixed in the module and can no longer be changed. Usage profiles and
  the overrides file take `isp_config` and `awb_calibration` only; a `tuning` section there is ignored
  with a warning for each key. The ten keys that moved to `isp_config` (the NR radius and method,
  shading strength and limit, sharpen gain floor, toe) are still read from `tuning` in a 0.9.x file,
  as `isp_config` with a warning.
- **BREAKING:** the diagnostic tools are built and installed as `cndcam_esp876_xu_probe`,
  `cndcam_gmsl_calib_eeprom` and `cndcam_stereo_recal`.
- **BREAKING:** cndcam-viewer: the source-tree config moved from `apps/presets/cndcam_config.yaml`
  to `apps/config/cndcam_config.yaml`. The viewer looks for `cndcam_config.yaml` in this order:
  `--config <file>`, `$CNDCAM_CONFIG`, beside the executable, `<prefix>/etc/cndcam/` when installed,
  the source tree's `apps/config/` when run from the build tree.
- **BREAKING:** cndcam-viewer: the SGBM matcher is set in the Controls panel instead of a depth
  preset. While Depth Engine is SGBM, rows under it set SGBM Mode (3way, hh4, sgbm), Downscale (1,
  0.5), Uniqueness Ratio, Disp12 Max Diff, WLS on/off, WLS Lambda and WLS Sigma, taken on Apply; the
  defaults are 3way, 1, 10, 1, WLS on, 8000, 1.5. The other matcher values are fixed (disparities
  96, block 5, speckle 100/32, pre-filter cap 63, crop on, no confidence threshold). The depth
  presets (`apps/presets/filter/`) are gone, and so are `depth_engines.sgbm` and
  `depth_engines.nsdnet.preset` in `cndcam_config.yaml`; a config that still has them is refused.
  - SGBM's default output changes: with no preset (the shipped config) it ran on the library
    defaults (128 disparities, crop off, WLS off); it now runs on the defaults above.
  - Migration: delete `depth_engines.sgbm` and every `preset:` key under `depth_engines` from your
    `cndcam_config.yaml`, and set the matcher in the panel. A preset's other matcher values have no
    place in the viewer; an application sets them through `StereoParams`.
- **BREAKING:** cndcam-viewer: `isp_module_profile` is gone from `cndcam_config.yaml`. The CNS
  camera always uses the module profile installed with the SW ISP, with
  `/var/lib/nexell_swisp/overrides.yaml` over it. A config that still has the key is refused.
  Migration: delete the key and put a board's own changes in the overrides file.
- **BREAKING:** cndcam-viewer (CNS): Apply needs a different camera on each side. Picking one
  camera, or the same one twice, stops with an error instead of opening that node side-by-side, and
  `startup.cns.auto_apply` needs both `left_camera` and `right_camera`.
- cndcam-viewer: an ISP preset (`isp_presets`) holds an `isp` section only; any other section is an
  error. It takes `denoise.luma`, `radius`, `chroma_radius`, `chroma_coarse`, `shading.strength`,
  `gain_limit`, `high_gain_limit`, `high_gain_from_x`, `tone.toe_sigmas` and `sharpen.profile`,
  `strength`, `gain_floor`, and the saved settings write them. 0.9.2 ignored the `denoise`, `shading`
  and `toe` keys with a message; they are ISP settings again in 0.10.0.
- cndcam-viewer: the ISP Usage list starts on the usage profile the module names (`view_low_light`)
  instead of a "module default" row, and also shows the user's usage profiles in
  `/var/lib/nexell_swisp/usage`, marked "(user)".
- cndcam-viewer: the CND session no longer shows the Calibration tab. The CND recalibration API
  (`IChipRectification`, `IChipCorrectionStore`) is unchanged; building with
  `-DCNDCAM_VIEWER_CND_RECALIBRATION=ON` brings the tab back.
- cndcam-viewer centers mouse-wheel zoom in 3D on the point-cloud centroid and limits zoom to
  0.1x–10x.
- Build: `CNDCAM_BUILD_TESTS` defaults to OFF; configure with `-DCNDCAM_BUILD_TESTS=ON` to build the
  unit tests (`cndcam_api_tests`, `cndcam_internal_tests` and, in a CUDA build, `cndcam_gpu_tests`,
  ctest label `gpu`).
- Tutorials: `tutorial_stereo`'s `module_profile` is left empty (the installed module); the released
  SW ISP 0.10 opens no other, so a path there fails to open.
- Tutorials: the StereoDepth live camera and RAW replay configs keep only the fields each input mode
  uses; the live camera takes its capture mode from `sensor_mode`. The StereoDepth and USB Depth
  READMEs (English and Korean) describe the calls, outputs and defaults of each mode.

### Removed

- **BREAKING:** CND100, CND110: the eYs3D vendor SDK (eSPDI) path: the `CNDCAM_WITH_DCAM` and
  `CNDCAM_EYS3D_SDK_ROOT` build options, the `CNDCAM_CND_USB_TRANSPORT` environment variable,
  `esp876_xu_probe --compare-sdk` and the vendored `third-party/eys3d/` excerpt. The default build
  did not use it, so CND cameras open as before.
- **BREAKING:** CNS100, CNS101: the side-by-side input, one device carrying both eyes in one frame:
  `StereoOpenParams::side_by_side` and its Python binding. Each CNS sensor has its own node; open
  the pair with `left_serial` and `right_serial`.
- **BREAKING:** `cndcam/depth_config.hpp` and `cndcam/depth_config_io.hpp` (`DepthConfig`,
  `loadDepthConfig`, `saveDepthConfig`, `applyToStereoParams`, `fromStereoParams`).
- Diagnostic tools `nsdnet_testvector`, `fpn_metrics` and `esp876_capability_scan`.
  `CNDCAM_BUILD_TOOLS` still defaults to ON and builds `cndcam_esp876_xu_probe`,
  `cndcam_gmsl_calib_eeprom` and `cndcam_stereo_recal`.
- The sample calibration files in `resource/calib_data/`. The calibration file format is described in
  `doc/CALIBRATION_FORMAT.md`.

### Fixed

- CND100, CND110, CNS100, CNS101: a failed open says why in its `Status` message instead of only
  "open failed": the device node that does not answer and the system error (no permission, busy),
  the serial no device matched, and for CNS the eye whose node is missing, in use by another
  process or would not open, with the native capture's error. The status codes are unchanged.
- CNS100, CNS101: the driver keeps I2C to the camera working after bring-up, and exposure and gain
  set before streaming reach the sensor.
- cndcam-viewer: the CND Devices list shows a camera unplugged after it was picked or opened as
  "(not connected)". The list kept the old row before.
- cndcam-viewer: the CNS Left Camera and Right Camera lists show only the CNS capture nodes
  (`/dev/video100`, `/dev/video101`). A CND on the same Jetson was listed there too.
- cndcam-viewer: Pause on the Preview view holds the left and right images. They kept updating
  before; only the 2D and 3D views stopped.
- cndcam-viewer (Jetson): switching from a streaming CND back to CNS no longer leaves the CNS views
  frozen on the last CND picture.
- cndcam-viewer (CNS): the depth colour range follows the calibration's baseline also before the
  camera opens and when the calibration has no mode for the stream. It took a baseline of 0 there and
  showed a 60 mm module with the 20 mm range (0.07–0.94 m); with no calibration read yet it now goes
  by the product profile. The `[CNS] Depth display range` log line names the baseline and its source.
- Tutorials (StereoDepth): with no device in the config, the left camera is `/dev/video101` and the
  right one `/dev/video100`. The defaults were the other way round.
- Tutorials (Windows): `tutorial_depth` and `tutorial_stereo` build with MSVC, which rejected
  `-Wall -Wextra`. MSVC gets `/W4`.
- Windows: the build no longer warns about `getenv` (cndcam-viewer) or, with OpenCV 4.14, about the
  deprecated `Mat_` comma initializer (`cndcam_rectify` and the unit tests).
- Build: the warning that the eSP876 layout archive is stale appears only when the archive lacks a
  function `esp876_layout.hpp` declares, and names those functions. It compared file times before,
  so it also appeared after a checkout or a comment-only change to the header.

## [0.9.2] - 2026-11-20

**Requires:** Jetson: Nexell SW ISP (`libnexell-swisp`) 0.9.x, on JetPack 6.2 with CUDA 12.6 and
OpenCV 4.10 in `/usr/local`.

### Added

- cndcam-viewer: one viewer for CND and CNS cameras, with a session for each camera family. The
  CND or CNS button switches between them, and nothing opens until a device is picked and Apply is
  pressed.
- cndcam-viewer: a Validation tab that measures fill rate, Z accuracy, spatial noise and temporal
  noise on a flat target at a known distance.
- cndcam-viewer: an About window with the library version, the build, the platform and the serial of
  the open camera. Copy puts it on the clipboard.
- cndcam-viewer: the Nexell SW ISP version in the About window.
- CND100, CND110: sparse depth mode, switched on and tuned from the viewer's Sparse tab. Save keeps
  the values in `cndcam_sparse_mode.yaml`.
- CND100, CND110: recalibration of the camera's rectification from the viewer's Calibration tab. The
  correction can be stored on the module, after a backup of the original calibration, so that it
  applies on any host.
- CND110: the sensors' exposure time can be set on its own (`ISensorExposureControl::setSensorExposure()`),
  without changing the gain.
- CNS100, CNS101: 15 and 30 fps at 1280x960.
- SW ISP: the Nexell SW ISP is shipped as its own package
  (`prebuilt/nexell_swisp/libnexell-swisp_0.9.2_arm64.deb`), with the default CNS camera profiles.
- CNS (Jetson): ISP settings (`IspConfig`: auto exposure, auto white balance, colour, tone, noise
  reduction, sharpening) are built from profiles, in this order, a later one winning:
  1. the defaults installed with the Nexell SW ISP (`/usr/share/nexell_swisp/profiles`)
  2. the camera module profile: the installed CNS module, or one of your own
     (`StereoOpenParams::module_profile`; cndcam-viewer always uses the installed one)
  3. the usage profile, view or depth (`StereoOpenParams::usage_profile`; cndcam-viewer: ISP Usage)
  4. the per-device overrides file `/var/lib/nexell_swisp/overrides.yaml`, kept across SW ISP updates
  5. the application's own `IspConfig`, at open or while streaming
- SDK: `Context`, `Device`, `Sensor` and `Pipeline` API, with hot-plug events and automatic reconnect
  after an unplug (`Config::enableAutoReconnect()`).
- SDK: `Status` and `Result<T>` with the reason for each failure, `openDevice()` and `grabFrame()` on
  every camera, and `lastStatus()` after a failed call.
- SDK: logging through `CNDCAM_LOG`, with the level and the destination set by `setLogLevel()` and
  `setLogCallback()`.
- SDK: `cndcam::libraryVersion()` and related functions report the release, commit and build type of
  the loaded library. `IDeviceInfo::getSerialNumber()` returns the device serial.
- C API: `cndcam_last_status()`, `cndcam_last_message()` and `cndcam_status_name()` give the reason
  for a failed call, and a log callback and level can be set.
- Windows: a native USB transport for CND cameras, with sensor exposure, sparse mode and
  recalibration. An unplug is reported as `Disconnected`.
- Tutorials: tutorial_stereo reads the calibration from the left CNS module's EEPROM when
  `calibration` in its config.json is empty, for camera and image-pair input alike.
- Tutorials: tutorial_stereo takes the SW ISP module profile from `module_profile` in its config.json
  (empty: the one installed with the SW ISP).

### Changed

- **BREAKING:** cndcam-viewer replaces usb_viewer and gmsl_viewer. It reads its startup settings,
  depth engines and presets from `cndcam_config.yaml`, and `--help` is its only command-line option.
- **BREAKING:** CNS ISP settings now use `StereoOpenParams::isp` (`IspConfig`) and module/usage
  profiles instead of the former raw ISP parameter structures.
- **BREAKING:** SW ISP: install the Nexell SW ISP package before building. Without it the SDK is
  built without CNS camera support (the configure prints a warning).
- **BREAKING:** cndcam-viewer: ISP tuning moved out of the viewer's ISP preset files into the Nexell
  SW ISP profiles.
  - Where to set it now:
    - `/var/lib/nexell_swisp/overrides.yaml`, under `tuning`
    - a camera module profile of your own
  - Old preset keys (ignored, with a message) and where they went:
    - `denoise.luma`, `denoise.radius` → `tuning.luma_nr.method`, `tuning.luma_nr.radius`
    - `denoise.chroma_radius`, `denoise.chroma_coarse` → `tuning.chroma_nr.radius`,
      `tuning.chroma_nr.coarse_radius`
    - `shading` → `tuning.shading`
    - custom `ccm` matrix → the module's colour calibration file
    - `ae.dark_ref`, `ae.dark_slope`, `ae.highlight_max`, `ae.clip_limit` → replaced by the new auto
      exposure (`tuning.ae`)
    - `fpn` → fixed-pattern noise correction removed
- **BREAKING:** CNS100, CNS101: with Calibration set to EEPROM, a module that holds no calibration
  now fails to open. Before, the calibration of another unit was used without notice. Write the
  calibration to the module, or choose a calibration file.
- **BREAKING:** C API: a failed call returns `-(cndcam_status_t)` instead of a fixed negative value.
  Code that only tests for `< 0` is not affected.
- SW ISP: the CNS camera profiles are installed with the Nexell SW ISP
  (`/usr/share/nexell_swisp/profiles`) instead of being read from the repository.
- CNS100, CNS101: the default resolution is 1920x1080 instead of 1280x960.
- CNS100, CNS101: the sensor modes and frame rates are read from the driver. Rates the driver does
  not stream (6 fps at 4000x3000, 9 fps in modes 1 to 3, 90 fps at 640x480) are no longer offered.
- Windows: CND cameras open through the native USB transport by default.
- cndcam-viewer: NSDNet point clouds are built from the disparity, without millimetre steps.
- cndcam-viewer: NSDNet depth uses fewer copies and non-blocking GPU streams.
- **BREAKING:** Tutorials: tutorial_stereo's RAW replay runs on the Nexell SW ISP, which has to be
  installed to build it. The black level, white level, gamma and gains come from the module profile:
  `raw_black_level`, `raw_white_level`, `raw_gamma`, `raw_gain_*`, `auto_exposure` and
  `auto_white_balance` in config.json are ignored with a message, and `white_balance_calibration` is
  optional.
- Tutorials: tutorial_depth waits up to 10 s for the USB camera after power-on. Ctrl+C stops the
  wait.
- Tutorials: a failed open or grab prints the reason.
- Tutorials: `build.sh` builds the SDK of the enclosing checkout and stages it in its `install/`
  before building the tutorial. No system-wide install is needed.

### Removed

- **BREAKING:** usb_viewer and gmsl_viewer. Use cndcam-viewer.

### Fixed

- CND100, CND110: depth kept wrong matches as valid values in low-texture areas after the
  depth-quality settings were applied.
- CND110: changing the mode while the exposure was read could fail the depth-quality setup with an
  I/O error, or corrupt a setting written at the same time.
- CND110: the viewer's exposure control changed the analogue gain instead of the exposure time.
- CND100, CND110: an unplug while streaming was reported as a timeout, and the camera could not be
  opened again after the replug.
- Tutorials: the build could pick up an older SDK installed on the system and fail on its headers.

## [0.9.0] - 2026-11-06

### Added

- First release.

<!--
Compare links. The repository is not public, so leave them out of a copy that goes to customers.

[1.0.0]: https://github.com/CoasiaNexell/libcndcam/compare/release_0.9.2...release_1.0.0
[0.9.2]: https://github.com/CoasiaNexell/libcndcam/compare/release_0.9.0...release_0.9.2
[0.9.0]: https://github.com/CoasiaNexell/libcndcam/releases/tag/release_0.9.0
-->
