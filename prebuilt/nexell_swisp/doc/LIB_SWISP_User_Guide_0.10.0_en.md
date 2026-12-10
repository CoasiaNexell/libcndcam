# Nexell SW ISP User Guide 0.10.0

libnexell_swisp 0.10.0 · 2026-12-03

How to change the image-quality settings of the CNS camera (Jetson)

**Contents**

- [1. Overview](#1-overview)
- [2. Installation](#2-installation)
- [3. Profiles](#3-profiles)
- [4. ISP setting values (isp_config)](#4-isp-setting-values-isp_config)
- [5. Per-device changes: overrides.yaml](#5-per-device-changes-overridesyaml)
- [6. Per-purpose settings: usage profiles](#6-per-purpose-settings-usage-profiles)
- [7. Your own module profiles (internal builds only)](#7-your-own-module-profiles-internal-builds-only)
- [8. Configuring from an app (libcndcam)](#8-configuring-from-an-app-libcndcam)
- [9. Configuring in cndcam-viewer](#9-configuring-in-cndcam-viewer)
- [10. Migrating from old viewer ISP presets](#10-migrating-from-old-viewer-isp-presets)
- [11. Troubleshooting](#11-troubleshooting)
- [Appendix A. tuning (fixed product values)](#appendix-a-tuning-fixed-product-values)

## 1. Overview

Nexell SW ISP is a library that turns the sensor RAW images of the CNS camera into color images on the Jetson GPU. When you open a CNS camera with libcndcam, SW ISP runs with it. The CNS session of cndcam-viewer uses the same SW ISP.

This document covers **how to install SW ISP and change its image-quality settings**. For a description of each function, see [Nexell SW ISP API Reference 0.10.0](Nexell_SW_ISP_API_Reference_0.10.0_en.md).

| Feature | What it does | What you can change |
|---|---|---|
| Auto exposure (AE) | Adjusts exposure time and gain to the scene brightness | Target brightness, exposure compensation, flicker frequency, maximum exposure and gain, metering area, convergence speed |
| Auto white balance (AWB) | Estimates the color temperature of the light and makes gray look gray | On/off (works only when color calibration is present) |
| Color correction (CCM) | Converts sensor colors to sRGB | On/off |
| Tone | Brightness curve, contrast, shadow lift | sRGB / gamma curve, contrast, lift, dark-side toe |
| Noise reduction (NR) | Removes brightness (luma) noise and color (chroma) noise | On/off for each, strength, filter radius, luma NR method |
| Sharpening (Sharpen) | Enhances edges (for viewing) | off / natural / crisp, strength, how much to reduce at high gain |
| Lens shading correction | Corrects the darkening toward the lens edges | Strength, maximum correction gain (including the limit at high gain) |

> Autofocus (AF) is not supported. The CNS camera is a fixed-focus module.

## 2. Installation

### 2.1 Installation

Install it on the Jetson (JetPack 6.2) **before** you build libcndcam. The package is in the libcndcam repository.

```bash
sudo apt install ./prebuilt/nexell_swisp/libnexell-swisp_0.10.0_arm64.deb
```

| Path | Contents |
|---|---|
| `/usr/lib/libnexell_swisp.so.0.10.0` | Library (SONAME `libnexell_swisp.so.0.10`) |
| `/usr/include/nexell/swisp/` | Headers |
| `/usr/lib/cmake/nexell_swisp/` | CMake configuration (`find_package(nexell_swisp 0.10)`) |
| `/usr/share/nexell_swisp/profiles/` | Default profiles ([Chapter 3](#3-profiles)). A package update replaces them with new files. |
| `/var/lib/nexell_swisp/` | Location of the per-device settings (`overrides.yaml`). It is empty at first and stays as it is after an update or removal. |
| `/var/lib/nexell_swisp/usage/` | Location of your own usage profiles (`<name>.yaml`) ([Section 6.1](#61-your-own-usage-profiles)). It is empty at first and stays as it is after an update or removal. |

> If you build libcndcam without SW ISP, configure only prints a warning and the build has **no CNS camera support**. To use the CNS camera, install SW ISP first.

### 2.2 Checking the version

- Package: `dpkg -s libnexell-swisp | grep Version`
- cndcam-viewer: the About window shows the SW ISP version.
- App: `nexell::swisp::libraryVersion()` (`nexell/swisp/version.hpp`)

libcndcam works with the SW ISP minor version it was built against (0.10.x). **0.10.0 is not binary compatible with 0.9.x** (`IspConfig` changed). If libcndcam was built for 0.9.x, rebuild it with `find_package(nexell_swisp 0.10)` after you install 0.10.0. The package name is the same, so installing 0.10.0 replaces 0.9.x.

### 2.3 Updating and removing

- Update: install the new deb with `sudo apt install`. `/usr/share/nexell_swisp/profiles/` (including the installed usage files) is replaced with the new files. `/var/lib/nexell_swisp/overrides.yaml` and your files in `/var/lib/nexell_swisp/usage/` stay as they are.
- Remove: `sudo apt remove libnexell-swisp`. The files in `/var/lib/nexell_swisp/` (including `usage/`) also stay in this case.
- `sudo apt purge libnexell-swisp` does not delete the files either. It removes `/var/lib/nexell_swisp/usage/` and `/var/lib/nexell_swisp/` only when they are empty.

## 3. Profiles

SW ISP reads its image-quality settings from profiles. The installed profiles are as follows.

```
/usr/share/nexell_swisp/profiles/
├── overrides_example.yaml   overrides.yaml example
├── cns/
│   └── module.bin           Installed profile bundle: common defaults, CNS camera module (lens, usage
│                            profile to use), color calibration, sensor characteristics, tuning. Encrypted and integrity-checked
└── usage/
    ├── view_low_light.yaml  For images viewed by people, 200 lux or less (default)
    └── view_high_light.yaml  For images viewed by people, 400 lux or more
```

You cannot read or edit `cns/module.bin`. If even one byte changes, the camera does not open and the log shows `profile bundle: .../module.bin: integrity check failed (the file was changed or damaged); reinstall libnexell-swisp`. In that case, reinstall the package. The values you change are in `isp_config` of a usage profile ([Chapter 6](#6-per-purpose-settings-usage-profiles)) and of `overrides.yaml` ([Chapter 5](#5-per-device-changes-overridesyaml)), and in the app's `IspConfig`.

### 3.1 Order in which settings are applied

When the camera opens, settings are stacked in the order below. Each stage lists **only the keys it changes**. If the same key appears in more than one stage, the later stage wins. A key that is in no stage uses the library's built-in default.

```mermaid
flowchart LR
    A["① Common defaults<br/>(module.bin)"] --> B["② CNS module<br/>(module.bin)"]
    B --> C["③ Usage profile<br/>view_low_light / view_high_light"]
    C --> D["④ overrides.yaml<br/>this device only"]
    D --> E["⑤ App's IspConfig<br/>at open / during streaming"]
    classDef user fill:#fff8e6,stroke:#d4a72c
    class D,E user
```

①–③ are installed files (do not edit them). ④ and ⑤ are where you make changes. For the same key, the stage on the right wins.

| Stage | File | Who changes it |
|---|---|---|
| ① Common defaults | Inside `profiles/cns/module.bin` | Cannot be changed (managed by the package) |
| ② Module profile | CNS module inside `profiles/cns/module.bin` | Cannot be changed. Your own modules are for internal builds only ([Chapter 7](#7-your-own-module-profiles-internal-builds-only)) |
| ③ Usage profile | The one the module specifies (CNS: `usage/view_low_light.yaml`), or the one the app/viewer selects: a file in the installed `usage/` or your own `/var/lib/nexell_swisp/usage/<name>.yaml` ([Chapter 6](#6-per-purpose-settings-usage-profiles)) | Selected in the app/viewer. You create your own files |
| ④ Per-device settings | `/var/lib/nexell_swisp/overrides.yaml` (only if present, [Chapter 5](#5-per-device-changes-overridesyaml)) | Device administrator |
| ⑤ App settings | `IspConfig` passed by the app ([Chapter 8](#8-configuring-from-an-app-libcndcam)) | App developer |

> Do not edit the installed profiles (`/usr/share/nexell_swisp/profiles/`). A package update overwrites them. Write the values you want to change in `isp_config` of `overrides.yaml` or of your own usage profile (`/var/lib/nexell_swisp/usage/`).

### 3.2 Two kinds of settings: isp_config and tuning

| Section | What | Where you can change it | When it applies |
|---|---|---|---|
| `isp_config` | Settings the app can change (AE target brightness, NR strength and filter radius, sharpening, shading strength and limit, toe, etc.). The same items as the app's `IspConfig`. [Chapter 4](#4-isp-setting-values-isp_config) | All of ①–⑤ | At open. The app can also change them during streaming (from the next frame) |
| `tuning` | Internal constants set for the product. They are inside `module.bin` and **cannot be changed**. [Appendix A](#appendix-a-tuning-fixed-product-values) | None (only ① and ②) | — |

> If a user file (usage profile, `overrides.yaml`) has a `tuning` section, it is not read. When the camera opens, a warning is logged for each file and key (for example, `overrides.yaml: tuning.ae.key.max_stops: ignored -- tuning is fixed in this build`).
>
> In 0.10.0, 10 items moved from `tuning` to `isp_config`: NR filter radius and method, shading strength and limit, sharpen gain floor, and toe. If a file written for 0.9.x still has these keys under `tuning`, a warning is issued when the camera opens and they are read as `isp_config` values of that file. If the same file also has the same key in `isp_config`, `isp_config` wins. As with any other `isp_config` value, they take effect only if the app starts from `defaultOpenParams()` ([8.1](#81-when-opening)).

## 4. ISP setting values (isp_config)

The `isp_config:` section of a profile and the app's `IspConfig` have the same items. The defaults below are the values in `isp_defaults.yaml`.

| Key | Default | Range | Description |
|---|---|---|---|
| `ae.enabled` | on | on / off | Auto exposure |
| `ae.flicker_hz` | 60 | 0, 50, 60 | Mains frequency of the lighting. Exposure time is matched so that fluorescent flicker is not visible. 0 turns it off |
| `ae.exposure_max_us` | 16667 | µs | Maximum exposure time. Shorter reduces motion blur; longer reduces noise in dark scenes |
| `ae.exposure_min_us` | 0 | µs | Minimum exposure time. 0 means the device minimum |
| `ae.gain_max` | 16 | [1, 16] | Maximum gain |
| `ae.target` | 0.18 | (0, 0.9] | Target mean brightness (linear, 0.18 = middle gray) |
| `ae.ev_stops` | 0 | [-2, 2] | Exposure compensation (stops) |
| `ae.metering` | center | average, center | Brightness metering method. center weights the center of the image |
| `ae.roi` | `{x:0, y:0, w:1, h:1}` | Fraction of the image | Area in which brightness is measured |
| `ae.speed` | 1 | [0.25, 2] | Convergence speed |
| `awb.enabled` | on | on / off | Auto white balance. Works only if the module has color calibration |
| `ccm.mode` | sensor | off, sensor | Color correction. sensor uses the calibrated matrix |
| `tone.curve` | srgb | srgb, gamma | Brightness curve |
| `tone.gamma` | 2.2 | | Only for the gamma curve |
| `tone.contrast` | 0 | [0, 1] | Midtone contrast |
| `tone.lift` | 0 | [0, 0.12] | Brightens dark areas |
| `tone.toe_sigmas` | 0.17 | [0, 1] | Dark-side toe: how much noise speckles near black are pushed to black (in units of read noise sigma). 0 turns it off |
| `shading.strength` | 1 | [0, 4] | Lens shading correction strength. 0 means no correction; 1 means the measured lens curve |
| `shading.gain_limit` | 4.6 | [1, 4.6] | Maximum correction gain. 1 turns correction off |
| `shading.high_gain_limit` | 4.6 | [1, gain_limit] | Correction limit when the sensor gain is at maximum. Amplifies corner noise less in dark scenes. If equal to gain_limit, the limit is not lowered |
| `shading.high_gain_from_x` | 4 | [1, 16] | Sensor gain (multiplier) at which the correction limit starts to drop |
| `chroma_nr.enabled` / `.strength` | on / 1.5 | [0, 3] | Color noise reduction |
| `chroma_nr.radius` | 3 | [1, 4] | Chroma NR filter radius |
| `chroma_nr.coarse_radius` | 2 | [0, 4] | Chroma NR radius of the coarse stage. 0 turns it off |
| `luma_nr.enabled` / `.strength` | on / 1 | [0, 3] | Brightness noise reduction |
| `luma_nr.method` | bilateral | bilateral, nlm | Luma NR method. nlm is slower |
| `luma_nr.radius` | 2 | [1, 4] | Luma NR filter radius. The 2 installed usage profiles use 4. There is an upper limit per sensor mode (below) |
| `sharpen.profile` | off | off, natural, crisp | Sharpening. Turn it off for images used for depth computation (halos cause false matches) |
| `sharpen.strength` | 1 | [0, 2] | Multiplier on the profile strength |
| `sharpen.gain_floor` | 0.5 | [0.01, 1] | Fraction of sharpening strength that remains at sensor gain x16 (reduction starts at x2). 1 means no reduction |
| `want_raw` | off | on / off | Also receive RAW together with the color image |

Out-of-range values are clamped into range before they apply. When the app changes a value, the result (`IspApplyResult::adjusted`) reports what was adjusted and how.

**Filter radius limit per sensor mode**: high-resolution modes can process only a smaller filter radius within one frame time. The installed profile sets the limit per mode (CNS: in mode 0, 4000x3000, `luma_nr.radius` is at most 1). A larger value is lowered to the limit at open and during streaming, and reported in `adjusted` (for example, `luma_nr.radius: 4 is above what sensor mode 0 affords (1); set to 1`). So the session's current settings (`ispConfig()`) are the values actually applied. The profile defaults (`defaultOpenParams()`) are mode-independent values (4).

## 5. Per-device changes: overrides.yaml

Use it to change a few camera settings on one device. It is layered on top of the installed profiles and stays after an SW ISP update.

### 5.1 Creating it

```bash
sudo cp /usr/share/nexell_swisp/profiles/overrides_example.yaml /var/lib/nexell_swisp/overrides.yaml
sudo nano /var/lib/nexell_swisp/overrides.yaml
```

Keep only the keys you want to change and delete the rest. You can use two sections, and you can omit both.

| Section | Contents |
|---|---|
| `isp_config` | Keys from [Chapter 4](#4-isp-setting-values-isp_config). Values set by the app (⑤) are layered on top of these again. |
| `awb_calibration` | Color calibration file for this device's module (path relative to this file) |

The `tuning` section is not read (a warning for each key). However, the 10 keys that moved to `isp_config` in 0.10.0 are read as `isp_config` with a warning even if they are under `tuning` (compatibility with 0.9.x files).

Example: 50 Hz lighting, slightly brighter, sharpening for viewing, larger luma NR radius

```yaml
%YAML:1.0
---
version: 1
isp_config:
   ae:
      flicker_hz: 50
      target: 0.20
   sharpen: { profile: natural }
   luma_nr: { radius: 3 }
```

### 5.2 Checking that it applies

- Changes apply only after you **reopen** the camera. They do not change during streaming.
- If the log shows `overrides: <path> v1 #<hash>` when the camera opens, this file was read.
- You cannot put sensor or lens values, or tuning, in this file.

## 6. Per-purpose settings: usage profiles

Even with the same camera, good settings depend on the purpose and the light level. A usage profile layers settings suited to a purpose on top of the module profile.

Two usage profiles are installed, both for images viewed by people (preview, recording, remote operation). They were selected from IQV sweep results measured with the L6 module.

| File | Lighting | Priority | Settings |
|---|---|---|---|
| `usage/view_low_light.yaml` | 200 lux or less. **Default for the CNS module** | Noise → resolution → color | luma NR strength 1.35, radius 4, sharpening natural 1.8 |
| `usage/view_high_light.yaml` | 400 lux or more | Resolution → noise → color | luma NR radius 4, sharpening natural 1.8 |

- In bright scenes, select `view_high_light.yaml` in the app/viewer. If you do not select one, the module's `view_low_light.yaml` is used.
- The measurement basis (scene, variant id, score) is in the header comment of each file.
- `usage/view.yaml` and `usage/depth.yaml` from 0.9.2 (both empty files) were removed in 0.9.3. If you need values for depth computation (stereo matching) input, select your own usage file. Recommended direction: sharpening off, weak luma NR (to keep texture), contrast 0.
- Do not edit the installed files. If you need different values, select your own usage file in the app/viewer ([Section 6.1](#61-your-own-usage-profiles)).

- App: the file path in `StereoOpenParams::usage_profile` (`ProfileParams::usage_profile` if you open directly with the SW ISP API) ([Chapter 8](#8-configuring-from-an-app-libcndcam)). If empty, the module's choice is used.
- cndcam-viewer: **ISP Usage** in the CNS panel ([Chapter 9](#9-configuring-in-cndcam-viewer))
- After a change, you must reopen the camera. If you select a file that does not exist, a warning is issued and the camera opens without a usage profile.

### 6.1 Your own usage profiles

| Location | Managed by | On update/removal |
|---|---|---|
| `/usr/share/nexell_swisp/profiles/usage/` | Package (do not edit) | Replaced with new files |
| `/var/lib/nexell_swisp/usage/<name>.yaml` | You | Stays as it is (`purge` does not delete the files either) |

1. Copy an installed usage file to the user folder and edit it. The folder is created when the package is installed.

   ```bash
   sudo cp /usr/share/nexell_swisp/profiles/usage/view_high_light.yaml \
           /var/lib/nexell_swisp/usage/my_view.yaml
   sudo nano /var/lib/nexell_swisp/usage/my_view.yaml
   ```

2. The app passes that path in `StereoOpenParams::usage_profile` (libcndcam) or `ProfileParams::usage_profile` (SW ISP API). The library does not search this folder by itself, so you must pass the path.
3. cndcam-viewer shows the files from both folders (the installed `usage/` and `/var/lib/nexell_swisp/usage/`) together in the **ISP Usage** list. Whether the user folder appears in the list depends on the libcndcam version you use.

- The keys in the file are the same as in the installed files (`version`, `isp_config:`). Keep only the keys you want to change. `tuning:` is not read (a warning for each key). The installed usage files have no `tuning:` either (the luma NR radius 4 is also in `isp_config`).
- If the log shows `usage profile: <path> v1 #<hash>` when the camera opens, that file was read.

## 7. Your own module profiles (internal builds only)

The release SW ISP uses only the installed CNS module (`cns/module.bin`). If you specify another module profile (`StereoOpenParams::module_profile` or `ProfileParams::module_profile` in the app, `isp_module_profile` in cndcam-viewer), the camera does not open and you get `NotSupported` ("a module profile of your own is supported by internal builds only"). If you leave it empty, the installed module is used.

If you need a different camera module, such as a module with a different lens, contact Nexell. Your own module profiles can be used only in internal builds built with YAML profiles.

## 8. Configuring from an app (libcndcam)

### 8.1 When opening

Start from the default parameters the source provides (`defaultOpenParams()` / `defaultOpenParamsFor()`) and change only the values you need. The `isp` of these default parameters already contains `isp_config` from profiles ①–④.

```cpp
#include <cndcam/factory.hpp>

auto source = cndcam::createStereoRawSource(cndcam::DeviceModel::CNS100);

// Installed CNS module + usage profile for bright scenes (400 lux or more)
cndcam::StereoOpenParams p = source->defaultOpenParamsFor(
    "",                                                  // module: the installed one
    "/usr/share/nexell_swisp/profiles/usage/view_high_light.yaml");

// Values to change for this app only
p.isp.ae.flicker_hz = 50;

cndcam::Status s = source->openDevice(p);
```

> If you create a new `StereoOpenParams{}` and pass it, its `isp` holds the library's built-in defaults, which overwrite the `isp_config` values of the profiles and overrides.yaml (`tuning` still applies). To keep the profile settings, always start from `defaultOpenParams()` or `defaultOpenParamsFor()`.

### 8.2 During streaming

You can change `isp_config` items without reopening the camera.

```cpp
#include <cndcam/stereo_capabilities.hpp>

if (auto* isp = source->as<cndcam::IStereoIspControl>()) {
    cndcam::IspConfig c = isp->ispConfig();   // current settings
    c.ae.ev_stops = 0.5f;
    cndcam::IspApplyResult r = isp->setIspConfig(c);
    for (const auto& a : r.adjusted)          // values adjusted because they were out of range
        std::printf("%s: %s\n", a.field.c_str(), a.reason.c_str());
}
```

- `r.config_id` is attached to each frame as `StereoCaptureMeta::isp_config_id`. Use this value to check from which frame the new settings apply. The settings at open have id 0.
- `tuning`, the module and the usage profile do not change during streaming. You must reopen the camera.

### 8.3 Saving and loading settings to a file

Use `writeIspConfig()` / `readIspConfig()` in `cndcam/isp_config_io.hpp` to save `IspConfig` to YAML and load it back.

## 9. Configuring in cndcam-viewer

| Setting | Location | How to apply |
|---|---|---|
| Module profile | `isp_module_profile` in `cndcam_config.yaml`. **Leave it empty** (installed CNS module). If you set a value, the camera does not open with the release SW ISP ([Chapter 7](#7-your-own-module-profiles-internal-builds-only)) | Switch to the CND session, then select the CNS session again |
| Usage profile | **ISP Usage** in the CNS panel. The list shows the files in `../usage/` next to the module profile and the files in the user folder `/var/lib/nexell_swisp/usage/` ([Section 6.1](#61-your-own-usage-profiles); whether the user folder is shown depends on the libcndcam version). `module default` is the module's choice | Apply (reopens the camera and restarts with those usage values) |
| Per-device settings | `/var/lib/nexell_swisp/overrides.yaml` ([Chapter 5](#5-per-device-changes-overridesyaml)) | Select the CNS session again |
| SW ISP version | About window | |

## 10. Migrating from old viewer ISP presets

Tuning values that earlier versions stored in the viewer ISP preset file have moved to SW ISP profiles. Old preset keys are ignored, and the viewer reports this in a message. Write values you can change in `isp_config` of `overrides.yaml` or of your own usage profile.

| Old preset key | Current location |
|---|---|
| `denoise.luma`, `denoise.radius` | `isp_config.luma_nr.method`, `isp_config.luma_nr.radius` (`tuning` in 0.9.x) |
| `denoise.chroma_radius`, `denoise.chroma_coarse` | `isp_config.chroma_nr.radius`, `isp_config.chroma_nr.coarse_radius` (`tuning` in 0.9.x) |
| `shading` | `isp_config.shading` (on/off is a fixed product value) |
| `ccm` (manually written matrix) | Color calibration file of the module |
| `ae.dark_ref`, `ae.dark_slope`, `ae.highlight_max`, `ae.clip_limit` | Replaced by the new auto exposure (fixed product values, cannot be changed) |
| `fpn` | Fixed pattern noise correction was removed |

## 11. Troubleshooting

| Symptom | What to check |
|---|---|
| overrides.yaml was edited but nothing changed | Check that you reopened the camera. Check that the log at open has `overrides: <path>`. Check that the app does not overwrite the same key with `IspConfig` ([8.1](#81-when-opening)) |
| The profile's isp_config does not apply | Check that the app does not start from `StereoOpenParams{}`. It must start from `defaultOpenParams()` |
| With your own module, colors look wrong and AWB does not work | Check that the color calibration file is in the same folder as module.yaml and is listed in `awb_calibration` |
| The actual value differs from the value you set | It was adjusted because it was out of range. `IspApplyResult::adjusted` has the reason |
| The camera does not open and the log shows `profile bundle: ...: integrity check failed` | The installed `cns/module.bin` was changed or damaged. Reinstall the package (`sudo apt install --reinstall ./libnexell-swisp_<version>_arm64.deb`) |
| The camera does not open with `NotSupported: ProfileParams::module_profile ...` | A module profile was specified (`isp_module_profile`, etc.). Leave it empty ([Chapter 7](#7-your-own-module-profiles-internal-builds-only)) |
| `tuning.xxx: ignored` warning at open | `tuning` in user files is not read. Those values cannot be changed ([Appendix A](#appendix-a-tuning-fixed-product-values)). Write values you can change in `isp_config` |
| Warning that the profile has no `version` | Add `version: 1` at the top of the file |
| The libcndcam build has no CNS camera | Check the configure warning. Install SW ISP and rebuild ([Chapter 2](#2-installation)) |
| Depth mismatches in noisy areas | Check that sharpening is not on for the depth input (`sharpen.profile: off`) |

When the camera opens, the log lists every profile file SW ISP read. If the settings are not what you expect, check this log first.

## Appendix A. tuning (fixed product values)

`tuning` holds the internal constants of the ISP and of auto exposure and white balance (AE step size and bright-scene compensation, AWB response, sharpen profile details, NR radius limit per sensor mode, etc.). They are values measured and set for the product. They are inside the installed profile bundle `cns/module.bin`, so you **cannot read or change them**.

- The `tuning` section of user files (usage profiles, `overrides.yaml`) is not read. When the camera opens, the ignored files and keys are logged as warnings.
- The 10 items that moved to `isp_config` in 0.10.0 (NR filter radius and method, shading strength and limit, sharpen gain floor, toe) are now settings in [Chapter 4](#4-isp-setting-values-isp_config). Even if they are under `tuning` in a 0.9.x file, they are read as `isp_config` with a warning.
- If you need to change a fixed product value, contact Nexell.
