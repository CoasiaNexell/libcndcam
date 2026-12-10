# build.sh Guide

`tools/build.sh` builds the camera driver (kernel modules and device tree overlay)
for a platform and, if asked, installs it on the board in the same run.
`jetson` is the only platform so far. This guide covers building and installing
on the Jetson board itself.

| Platform | BSP (git submodule) | Build script |
|---|---|---|
| `jetson` | `resource/driver/platform/Jetson/cndcam_jetson_bsp` | `build_camera.sh` |

## 1. Prerequisites

The BSP is a git submodule. Fetch it once:

```bash
cd ~/libcndcam
git submodule update --init
git submodule status        # no leading '-' means it has been fetched
```

`git pull` does not update the submodule. Pull with it:

```bash
git pull --recurse-submodules
# or
git pull && git submodule update --init
```

The build needs these packages, which JetPack installs by default:

- `nvidia-l4t-kernel-headers`
- `nvidia-l4t-kernel-oot-headers`
- `device-tree-compiler`

## 2. Build

```bash
cd ~/libcndcam/resource/driver
tools/build.sh jetson
```

To select the JetPack version explicitly, use one of these commands:

```bash
tools/build.sh jetson --jetpack 6    # JetPack 6 / Jetson Linux R36
tools/build.sh jetson --jetpack 7    # JetPack 7 / Jetson Linux R39
```

JetPack 6 uses the bundled R36 camera sources. JetPack 7 selects the bundled
R39.2.1 or R39.2.2 camera sources to match the installed NVIDIA OOT modules.
For a native kernel module build, the selected JetPack version must match the
installed L4T kernel packages.

When `--jetpack` is omitted, `tools/build.sh jetson` detects the version from
the installed L4T packages. R36 selects JetPack 6, and R39 selects JetPack 7.
For example, on an R39.2.2 board, it behaves like
`tools/build.sh jetson --jetpack 7`.

The S5K3LUSX camera board comes in two revisions, ES and CS. The build is for ES
unless `--board` selects the other one:

```bash
tools/build.sh jetson --board CS     # CS camera board
```

`--board` can be combined with `--jetpack`, and is passed to `build_camera.sh`
as `tools/build.sh jetson -- --board CS` would pass it.

The output goes to the BSP's `out/` directory:

```
platform/Jetson/cndcam_jetson_bsp/out/
  nvidia-oot/drivers/media/platform/tegra/camera/tegra-camera.ko
  nvidia-oot/drivers/media/i2c/nv_s5k3lu.ko
  dtbo/tegra234-p3767-camera-p3768-s5k3lusx-gmsl.dtbo
```

To build only part of it, pass `build_camera.sh` options after `--`:

```bash
tools/build.sh jetson -- --ko-only      # kernel modules only
tools/build.sh jetson -- --dtbo-only    # overlay only
```

## 3. Build and Install

With `--install`, after the build `package.sh` packages the output into a `.deb`
(`cndcam-camera`) and `dpkg -i` installs it. sudo asks for the password once.
The new driver takes effect after a reboot.

```bash
cd ~/libcndcam/resource/driver
tools/build.sh jetson --install --reboot
```

`--jetpack` and `--board` apply to the install as they do to the build. For
example, for a CS camera board on JetPack 7:

```bash
tools/build.sh jetson --jetpack 7 --board CS --install
```

Notes

- `--reboot` reboots only when the install succeeded. Without it, the driver is
  installed and you reboot yourself.
- The package's Maintainer field comes from, in order: the `MAINTAINER="Name <email>"`
  environment variable, the answer saved in `~/.config/cndcam/maintainer`, or git's
  `user.name <user.email>`. If none is set, build.sh asks for the name and email
  before the build and saves them there; delete that file to be asked again.
  To set it for one run, put it on the same command line:

  ```bash
  MAINTAINER="name <email>" tools/build.sh jetson --install --reboot
  ```
- The kernel modules are installed under `/lib/modules/$(uname -r)/updates/drivers/media/`
  and the overlay in `/boot/`.
- It also installs the udev rule `/etc/udev/rules.d/99-s5k3lu-eeprom.rules`, which
  lets the `video` group write the calibration EEPROMs without sudo. An identical
  rule is left as is; a different one is replaced and kept as `.bak`.
- It adds the camera overlay (`OVERLAYS`, plus `FDT` if missing) to the default
  entry of `/boot/extlinux/extlinux.conf`, keeping the old file as `.bak`. Ignore
  the package's "does not apply the camera overlay" message before this step.

## 4. Verify

After the reboot, check:

```bash
dpkg -l cndcam-camera                 # installed package version
cat /sys/module/nv_s5k3lu/version     # version of the loaded driver
modinfo -n nv_s5k3lu tegra-camera     # both paths under .../updates/... is correct
ls /dev/video*                        # /dev/video100 and /dev/video101 should exist
```

The package version follows these rules:

- The submodule commit carries a `v<version>` tag and the BSP has no local changes:
  `1.8.0-l4t36.4.4` (release build)
- Anything else: `1.8.0~git<hash>-l4t36.4.4` (development build)

The version comes from `MODULE_VERSION` in `nv_s5k3lu.c` and must start with a
digit (e.g. `1.7.1~test`, not `test_1.7.1`), or packaging fails.

The driver that gets installed is set by **the submodule commit libcndcam records**;
`git submodule status` shows it. Checking out another version inside the submodule
directory does not reach other clones until that change is committed in libcndcam.

## 5. Uninstall

```bash
sudo apt remove cndcam-camera     # restores NVIDIA's stock tegra-camera.ko
sudo reboot
```

`apt remove` leaves `extlinux.conf` as it is. Before rebooting, remove the
overlay from the default entry's `OVERLAYS` line (the `FDT` line can stay), or restore
`/boot/extlinux/extlinux.conf.bak` if nothing else has changed since.

## 6. Options

| Option | Description |
|---|---|
| `<platform>` | Platform to build (`jetson` for now) |
| `--install` | After the build, package it into a `.deb`, install it, and set up the udev rule and the boot overlay |
| `--reboot` | With `--install`: reboot when the install succeeded |
| `--jetpack 6\|7` | Select JetPack 6 (R36) or 7 (R39); by default, detected from the installed L4T packages |
| `--board ES\|CS` | Select the S5K3LUSX camera board revision (default `ES`) |
| `--list` | List the supported platforms |
| `-h`, `--help` | Show the help |
| `-- ...` | Pass the remaining options to the platform's build script (`build_camera.sh`) |
