# Nexell SW ISP, prebuilt

The Nexell SW ISP (`libnexell_swisp`) is a library of its own, shipped as a
binary only (proprietary; see `LICENSE`). Its source is not in this tree.

| File | What |
|---|---|
| `libnexell-swisp_0.10.0+jp6_arm64.deb` | The library for Jetson (JetPack 6, CUDA 12.6, Orin), version 0.10.0, built from library source commit ba2ac34 |
| `libnexell-swisp_0.10.0+jp7_arm64.deb` | The library for Jetson (JetPack 7, CUDA 13.2, Orin), version 0.10.0, built from library source commit 387353d (ba2ac34 with a test change only) |
| `test/` | The conformance kit of 0.10.0 (see test/ below) |

## Install

On the Jetson the SDK's configure step (`cmake -S src/standalone -B build -C
cmake/jetson.cmake`) installs it -- see "How the build uses it". To install it
yourself:

```bash
sudo apt install ./prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp6_arm64.deb   # JetPack 6
sudo apt install ./prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp7_arm64.deb   # JetPack 7
```

Both packages are versioned `0.10.0`. Installing 0.10.0 replaces 0.9.x (same package name). The configure
step compares the version only, so it does not replace another 0.10.0 build: reinstall that one yourself
(`sudo apt install --reinstall ./prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp<6|7>_arm64.deb`).

It installs under `/usr`:

- `lib/libnexell_swisp.so.0.10.0`, `include/nexell/swisp/`, `lib/cmake/nexell_swisp/`
  (`find_package(nexell_swisp 0.10)`)
- `share/nexell_swisp/profiles/` (the profiles) and `share/nexell_swisp/LICENSE`

and creates `/var/lib/nexell_swisp` (see Profiles). `sudo apt remove
libnexell-swisp` removes it and leaves that directory's files.

The library answers for itself: `nexell::swisp::libraryVersion()` and
`libraryCommit()` (`nexell/swisp/version.hpp`); cndcam-viewer shows both in its
About window. Under 1.0 a minor release may change the API, so the .so is
`libnexell_swisp.so.0.10` and `find_package(nexell_swisp 0.10)` accepts 0.10.x
only. 0.10 changed the ABI (`IspConfig` grew: 104 -> 144 bytes on aarch64), so
the SDK and the applications built on it are rebuilt against it. The .so exports the public API only (`nexell::swisp`); its internals are
hidden, it carries GPU code for sm_87 (Orin) only and no PTX, and it is
stripped.

## Profiles

The library reads from three places and searches none:

| | File | Who |
|---|---|---|
| 1 | The module profile the application names (`StereoOpenParams::module_profile`). The released library takes none: anything here fails to open (NotSupported); only an internal build of the library reads a module.yaml of one's own. cndcam-viewer names none | -- |
| 2 | Otherwise `<lib dir>/../share/nexell_swisp/profiles/cns/module.bin` (`/usr/share/...` with the package; `IspSession::installedModuleProfile()`): the installed profiles -- common settings, the CNS module, its colour calibration and the sensors -- packed into one encrypted, integrity-checked file. A changed byte fails to open with "integrity check failed ...; reinstall libnexell-swisp" | The default |
| 3 | Over 2, `/var/lib/nexell_swisp/overrides.yaml` when it is there (`ProfileParams::overrides`) | A board's own changes |

The settings are layered, a later file winning key by key: the installed
profiles -> usage -> overrides. The usage profiles are YAML:
`profiles/usage/view_low_light.yaml` (the module's default, 200 lux and below)
and `view_high_light.yaml` (400 lux and above) are installed; usage profiles of
one's own go in `/var/lib/nexell_swisp/usage/<name>.yaml`, which the package
creates and keeps. cndcam-viewer lists both folders in its ISP Usage row. From
a usage profile and the overrides file only `isp_config` and `awb_calibration`
are read; a `tuning` section there is ignored, each key a warning.
`/usr/share/nexell_swisp/profiles/overrides_example.yaml` shows the form. The
open log names every file read.

Do not edit the installed profiles: installing a new package replaces them.
Changes that should survive that go in the overrides file.

## How the build uses it

On a Jetson that builds the CNS camera (`CNDCAM_WITH_JETSON_CAPTURE=ON`, as
`cmake/jetson.cmake` sets), the configure step of `src/standalone`
(`cndcam_ensure_nexell_swisp()` in `src/standalone/CMakeLists.txt`):

1. takes the JetPack from `/etc/nv_tegra_release` (R36: 6, R38/R39: 7; any
   other release is an error; `cmake/jetpack.cmake`, or
   `-DCNDCAM_JETPACK_MAJOR=<6|7>`) and picks the `+jp6` or `+jp7` package;
2. compares the installed `libnexell-swisp` (`dpkg-query`) with that package's
   version (`dpkg-deb -f ... Version`);
3. when it is missing or another version -- newer ones too -- shows the
   installed version and runs `sudo apt-get install -y --no-remove
   --allow-downgrades <that package>`, asking for the sudo password on the
   terminal. With `-DCNDCAM_SWISP_AUTO_INSTALL=OFF` it stops instead, with
   that command;
4. finds the installed package (`find_package(nexell_swisp 0.10)`), links it and
   builds the GMSL stereo source (`cns_gmsl`) on it.

A failure in any step stops the configure step: a Jetson build no longer goes
on without the CNS camera. `-DCNDCAM_WITH_JETSON_CAPTURE=OFF` builds without
it, and without the package. `cmake --install` of the SDK does not copy the
package: the package is the one copy.

On other platforms (Linux PC, Windows) nothing is checked or installed, and
nothing of the SW ISP is used: the GMSL source is not built, and the ISP's
settings (`cndcam::IspConfig`, which is `nexell::swisp::IspConfig`) are left out
of the SDK -- `cndcam/build_config.hpp` has `CNDCAM_WITH_SWISP 0`. Its headers
come only with the package (`/usr/include/nexell/swisp/`).

The library is the ISP and the 3A loops only; it does not open a camera. The
CNS GMSL pair -- V4L2 capture, pairing, the sensors -- is libcndcam_depthcam's
(`src/cndcam_depthcam/src/backends/cns_gmsl_adapter.cpp`, `backends/tegra/`):
it hands each matched pair to an `IspSession` with the sensor state it was shot
at, and the session's exposure and white balance loops write the sensors back
through the adapter's `nexell::swisp::SensorControl`. Without a SensorControl
(a recording, a test vector) the loops do not run.

## Dependencies

The package depends on the JetPack CUDA runtime and EGL. It also needs OpenCV with
the CUDA modules, which is not a package: install it in `/usr/local` as the SDK
needs it (QUICK_GUIDE 4.2). Mixing it with the system OpenCV 4.5 fails at run time.

| Package | CUDA runtime | OpenCV |
|---|---|---|
| `+jp6` | `cuda-cudart-12-6`, `nvidia-l4t-cuda` | 4.10 (`.so.410`) |
| `+jp7` | `cuda-cudart-13-2`, `nvidia-l4t-cuda` | 4.14 (`.so.414`) |

## test/: the conformance kit

`test/` is the SW ISP release's conformance kit for 0.10.0: `swisp_conform` feeds
raw Bayer frames (synthetic and recorded) through the installed library with one engine's settings
(public API only: `IspSession::openRaw`, `setConfig`, `process`) and compares each
output byte for byte with its golden. 9 engines (demosaic, lsc, wb, ccm, tone, luma_nr,
chroma_nr, sharpen, gray8), 48 cases. The goldens are the GPU output of library 0.9.3
(commit e9d7241) made on JetPack 6, and 0.10.0 gives the same bytes; one set serves both
JetPacks. It checks that the installed package gives the pictures the SW ISP release does;
it is not a picture-quality judgement. No camera is needed.

| Path | What |
|---|---|
| `test/app/` | `swisp_conform` (source, `CMakeLists.txt`), `CASE_FORMAT.md` |
| `test/cases/` | the 48 cases and their goldens (about 40 MB) |
| `test/run_all.sh`, `test/README.md` | building and running it on its own |

Do not edit the cases: a changed golden makes the comparison meaningless. The goldens
hold for 0.10.0, so a new package that changes the pictures comes with new `test/`
from the SW ISP side; keep the `.deb` files and `test/` at the same version.

It is not a ctest test. The SDK builds the app on request:

```bash
cmake -S src/standalone -B build -C cmake/jetson.cmake -DCNDCAM_BUILD_SWISP_CONFORM=ON
cmake --build build -j$(nproc) --target swisp_conform
./build/swisp_conformance/swisp_conform --out /tmp/swisp_conf prebuilt/nexell_swisp/test/cases
```

`CNDCAM_BUILD_SWISP_CONFORM` (default OFF) needs the package found (`nexell::swisp`);
the app is not installed and not in the SDK package. It prints a line per case and
`summary: 48 case(s), PASS 48`, and exits with 1 when any case fails. `/tmp/swisp_conf/report.html`
shows each case's input, golden, output and difference (PNG, about 50 MB; `--no-png`
leaves them out). `--engine <name>` and `--case <name>` run part of it, `--list` lists it.

Without the SDK (the installed libnexell-swisp 0.10 only), `test/run_all.sh` builds
and runs it; see `test/README.md`. Keep its build and results out of the tree:

```bash
cd prebuilt/nexell_swisp/test && BUILD=/tmp/swisp_conf_build OUT=/tmp/swisp_conf ./run_all.sh
```

Measured 48/48 PASS on JetPack 6 (`+jp6`) and JetPack 7 (`+jp7`).

## Updating

A new library build is a new `.deb` from the library's source
(`src/nexell_swisp/packaging/package.sh` there); the next configure of the SDK installs it. A new version number also goes in
`set(ver ...)` of `cndcam_ensure_nexell_swisp()` in `src/standalone/CMakeLists.txt`,
which names the package files.
