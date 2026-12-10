# Nexell SW ISP conformance kit (libnexell-swisp 0.10.0)

This kit checks that the SW ISP installed on your Jetson gives the same pictures we do. Each case feeds a recorded
raw Bayer frame through the ISP with one engine's settings. The output is then compared with the golden output we made
with the same release.

The test app, `swisp_conform`, uses only the installed public API: `IspSession::openRaw`, `setConfig` and
`process` from `<nexell/swisp/session.hpp>`, with the engine selected through `IspConfig`. It is built on your board
against your installed package. It uses no internal or testing interface.

## Requirements

- A Jetson with libnexell-swisp **0.10.0** installed (`dpkg -l libnexell-swisp`).
  0.10 is not ABI compatible with 0.9.x. With only 0.9.x installed, the build stops at `find_package` ("considered but
  not accepted ... version: 0.9.x"); install 0.10.0 first.
  - Headers: `/usr/include/nexell/swisp`.
  - CMake package: `/usr/lib/cmake/nexell_swisp`.
- `cmake` (3.16 or newer) and `g++` (C++17). Nothing else: the app needs no OpenCV headers and no network.
- Supported: JetPack 6.2.1 (L4T R36.4.4) and JetPack 7.2.2 (L4T R39.2.2).
- No camera is needed. The kit does not open the camera and does not change any system setting.

## Run

```sh
./run_all.sh
```

This takes four steps:

1. Checks the kit files against `MANIFEST.sha256`.
2. Builds `build/swisp_conform` once against the installed library.
3. Runs every case under `cases/`.
4. Prints a table and writes `results/report.txt`, `results/report.json` and `results/report.html`.

**To look at the results, open `results/report.html` in any browser.** It works offline (no network, nothing to install). Each case is one row: the verdict, then the input, the golden, this board's output and the difference side by side. Click a picture to see it at full size. A check box hides the cases that passed.

It exits with 0 when no case is FAIL or ERROR.

Measured on a Jetson Orin Nano (JetPack 6.2.1, 6 cores, 48 cases, pictures on, release 0.9.2; 0.9.3 and 0.10.0 take about the same):

| Step | Time |
|---|---|
| Building `swisp_conform` from scratch | about 12 s |
| `./run_all.sh`, first time (build included) | about 18 s |
| `./run_all.sh` again (already built) | about 6 s |

`results/` takes about 50 MB with the pictures, or less with `--no-png`.

Useful options (passed on to `swisp_conform`):

```sh
./run_all.sh --engine tone            # one engine
./run_all.sh --case tone_gamma18      # one case
./run_all.sh --verbose                # also print the library's log
./run_all.sh --no-png                 # no pictures and no report.html (faster, less disk)
CASES=/other/cases OUT=/tmp/res ./run_all.sh
build/swisp_conform --list cases      # what is in the kit
build/swisp_conform --version         # header and loaded library versions
build/swisp_conform --render-only --out /tmp/pics cases   # only the input and golden pictures, no ISP run
```

## What PASS means

| Verdict | Meaning |
|---|---|
| `PASS` | The output is **bit-identical** to the golden. Every frame of the run is identical too. |
| `PASS_TOL` | The output differs, but every difference is within the case's `tolerance`. |
| `FAIL` | The output is outside the tolerance, or two frames of the same run differ. |
| `ERROR` | The case could not run: bad case file, missing or wrong-size input, or a failed `openRaw`, `setConfig` or `process`. The library's message is in the report. |
| `SKIP` | There is no golden for this platform, or the case is of a kind this app version does not run. |

Tolerances count per byte (each B, G or R sample):

- `max_abs` is the largest difference.
- `mean_abs` is the mean difference over all bytes.
- `diff_fraction` is the share of bytes that differ.

Most cases require bit-exact output (all three are 0).

Each case runs its input through `process()` several times in one session (`frames`, usually 2 or 3). All of those
outputs must be identical, so the report also shows that the ISP is deterministic on your board.

## Results

```
results/report.html                 the pictures, one row per case (open this first)
results/report.txt                  the table
results/report.json                 the same, plus the environment
results/<engine>/<case>/out_l.bin   the output bytes (out_r.bin as well for a stereo case; the shipped cases are all mono)
                        input.png          the raw Bayer mosaic as grey, top 8 bits of each sample
                        input_preview.png  the raw in colour, each 2x2 Bayer cell as one pixel (half size),
                                           no white balance, levels stretched, gamma 1/2.2
                        golden.png         the golden the kit ships
                        output.png         this board's output
                        diff.png           |output - golden|, largest channel, x16 (1 LSB = 16, 16+ = white);
                                           all black when they are identical
                        isp_config_effective.yaml   the IspConfig the session ran with (see below)
                        swisp.log   the library's log for this case
                        result.json this case's entry of the report
```

Stereo cases (none in this kit) add `_r` to the picture names for the right eye. The PNGs are only for looking:
the verdict compares the raw output bytes with the golden, never the PNGs.

`isp_config_effective.yaml` is what `IspSession::config()` returned after `setConfig()`. Since 0.10.0 it also lists
ten fields that were fixed tuning values in 0.9.x. The cases do not set them, so they show the release defaults:

| Section | New fields in 0.10.0 |
|---|---|
| `tone` | `toe_sigmas` |
| `shading` (new section) | `strength`, `gain_limit`, `high_gain_limit`, `high_gain_from_x` |
| `chroma_nr` | `radius`, `coarse_radius` |
| `luma_nr` | `method`, `radius` |
| `sharpen` | `gain_floor` |

`adjusted` in `report.json` (and `result.json`) lists what `setConfig()` changed to fit the sensor mode or a valid
range. It is information, not a failure. With 0.10.0, `luma_mode0_x16` shows one new line:
`luma_nr.radius: 4 is above what sensor mode 0 affords (1); set to 1`. The library applied the same limit in 0.9.x
without reporting it, so the output is the same. `gray8_all_on` and `tone_out_of_range` list adjustments on purpose:
they check that settings without effect or out of range are handled.

The environment section of `report.json` records the following:

- The loaded library: version, commit, build type.
- The L4T release.
- The sha256 of every installed profile file under `/usr/share/nexell_swisp/profiles`.

Compare these hashes with the table under "Goldens" when a case fails. Send us `results/` (or at least `report.json`)
when a case fails.

## Things that would change the result

- **Installed profiles.** The cases run on the installed profiles in `/usr/share/nexell_swisp/profiles`, as shipped:
  - The module profile is the sealed bundle `cns/module.bin` (since 0.10.0). It holds the ISP defaults, the module,
    the sensor and the AWB calibration. If it was changed or damaged, the library refuses to open it ("profile bundle:
    ... integrity check failed ...; reinstall libnexell-swisp") and every case is ERROR.
  - The default usage profile is `usage/view_L6_200lux.yaml` (since 0.9.3). If it was edited, outputs change.
  - Compare the hashes in `report.json` with the ones below.

  `swisp.log` names each profile file it read. Files from the bundle appear as `<bundle>#<name>`, for example
  `.../profiles/cns/module.bin#isp_defaults.yaml v1 #<hash>`, then `#cns/module.yaml`, `#sensors/s5k3lu.yaml` and
  `#cns/awb_ccm.yaml`. The usage profile appears as a plain path.
- **The machine overrides file** (`/var/lib/nexell_swisp/overrides.yaml`) is **not** read by the kit: every case opens
  with `ProfileParams::overrides = ""`, so local tuning does not affect the test.
- **Another library build.** `swisp_conform --version` prints the release and commit of the library actually loaded.
  The kit is for release 0.10.0, package built from commit 476e17a. The goldens were made with 0.9.3 (commit
  e9d7241) and give the same bytes with 0.10.0 (476e17a and the earlier d0b1563 and 937e627 builds) and with the 0.9.3 package
  built from 90d5045.

## Goldens

The goldens are the GPU output of release **0.9.3, library commit e9d7241** (`swisp_conform --version` printed
`library 0.9.3 (e9d7241, ...)`), made on JetPack 6.2.1 (Jetson Orin Nano, L4T R36.4.4). The JetPack 7.2.2 cross-check
is still to be done.

**Release 0.10.0, package built from commit 476e17a**, is the release this kit targets. The library maintainers
checked it with this kit when they built the package, on JetPack 6.2.1: all 48 cases are bit-identical to these
goldens (`library 0.10.0 (476e17a, ...)`). 476e17a changes only the library binary against d0b1563. `module.bin` and
the other installed profiles are byte-identical, so the hashes below still apply.

The earlier 0.10.0 builds gave the same result. d0b1563 was checked with this kit by the library and the kit
maintainers, and 937e627 by the kit maintainers. 0.10.0 moves ten tuning values into `IspConfig` with
the same values as before. The d0b1563 build ships the profiles as one sealed bundle with the same contents. So
the pictures do not change.

The 0.9.3 package built from commit 90d5045 (`library 0.9.3 (90d5045, ...)`) changes only comments, documentation and
the package scripts, not any setting. It was checked on JetPack 6.2.1: all 48 cases are bit-identical to these goldens.

0.9.3 changed the default usage profile (`view_L6_200lux`: stronger luma denoise, natural sharpen). Compared with
the 0.9.2 goldens, 5 cases changed (`luma_on_x1`, `luma_on_x16`, `luma_strength3_x16`, `luma_synth_x8`,
`sharpen_crisp_real`). The other 43 are byte-identical. So with a 0.9.2 library those 5 cases FAIL, as expected.

A case picks its golden by the board's L4T major:

- `r36` for JetPack 6, `r39` for JetPack 7, when the case has one.
- Otherwise `default`.

`cases/<engine>/<case>/golden.sha256` lists the hashes.

| JetPack | L4T | Golden set |
|---|---|---|
| 6.2.1 | R36.4.4 | `default` |
| 7.2.2 | R39.2.2 | `default` unless a case lists `r39` (to be filled after the JP7 cross-check) |

Installed profile hashes of the release package (0.10.0, built from 476e17a; the same as the d0b1563 build), as reported on JetPack 6.2.1:

| File | sha256 |
|---|---|
| profiles/cns/module.bin | 9d1ebaa87195ae4e93c5cede0b41e1b57eeccf347271c618840e8d57f142297b |
| profiles/overrides_example.yaml | 4d1e3eb2983d2d625a35d7d4b072d7e9b028da449dc2e0ce0d535d8699719a15 |
| profiles/usage/view_L6_200lux.yaml | 9ec64bf54305a56ff06f3a41fe14e02ebabd442424f74a9df1b146dcd37f1ee7 |
| profiles/usage/view_L6_400lux.yaml | 18808a99458d9abb4f00898b9a4815a1fd5fb3be3406b9acdf14a3ddbbd5281f |

These four are all the profile files the package installs. Since 0.10.0 the separate YAML files (`isp_defaults.yaml`,
`cns/module.yaml`, `cns/awb_ccm.yaml`, `sensors/s5k3lu.yaml`) are no longer installed: they are inside `module.bin`.
`results/report.json` → `env.profiles` lists the same for your board.

## What each case tests

The kit has 48 cases in 9 engines, all mono:

| Engine | Cases | What it covers |
|---|---|---|
| `demosaic` | 6 | Bilinear demosaic, every Bayer pattern |
| `lsc` | 5 | Lens shading by sensor mode / corner field |
| `wb` | 4 | Sensor balance metadata → colour matrix and black level |
| `ccm` | 5 | Colour matrix off / at several balances |
| `tone` | 6 | Tone curve: sRGB, gamma, contrast, lift, out-of-range values |
| `luma_nr` | 6 | Luma denoise on/off, strength, gain |
| `chroma_nr` | 6 | Chroma denoise on/off, strength, gain |
| `sharpen` | 6 | Sharpen profiles and strength |
| `gray8` | 4 | GRAY8 output |

Black level is not an engine of its own: it is always on, so it is tested inside every image case (`blc` in `stages_on`).

`cases/INDEX.md` lists every case by engine. For each case it gives:

- size, Bayer pattern, eyes and output format
- sensor state (gain, balance)
- `stages_on`: which stages are on in that output
- one line on what the case checks

Start there to find which case covers a feature, or what a FAIL in a given case means. Use the id from `results/report.txt` to look it up, then run it alone with `./run_all.sh --case <id>`.

## Case files

`app/CASE_FORMAT.md` describes `case.json` (format `swisp-conform-case/1`). Each case directory holds:

- `case.json`: size, Bayer pattern, eyes, output format, sensor state, IspConfig file, golden, tolerance.
- `isp_config.yaml`: the IspConfig fields the case changes, in the public `readIspConfig()` format.
- The raw inputs and the goldens.

The ISP cannot turn off demosaic, black level, white balance or lens shading through the public API. Cases of other
engines therefore test "the pipeline with that engine on". `stages_on` in each `case.json` lists what was on.

## For kit maintainers

```sh
build/swisp_conform --make-golden [--golden-key default|r36|r39] cases   # write goldens (+ golden.sha256)
app/tools/make_manifest.sh                                               # then refresh MANIFEST.sha256
```

`app/samples/` holds two small self-test cases for the app (`CASES=$PWD/app/samples ./run_all.sh`).

The kit is shipped as `swisp_conformance_<release>.tar.gz` (now `swisp_conformance_0.10.0.tar.gz`), with one top folder
`swisp_conformance_<release>/`. Only the shipped archive carries the version. The working copy has no version in its
name, and `results/` and `build/` are not shipped.
