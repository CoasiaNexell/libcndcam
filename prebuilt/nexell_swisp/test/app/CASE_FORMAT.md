# swisp_conform case format (swisp-conform-case/1)

Owner: swisp_gpu1. Changes go through `shared/exchange/swisp_gpu1.md`.
Applies to libnexell-swisp 0.10.0 (package built from 476e17a). The goldens were made with 0.9.3 (library commit e9d7241) and are bit-identical with 0.10.0 476e17a, d0b1563 and 937e627 and with 0.9.3 90d5045. The app uses only the installed public headers.

## Kit layout

```
swisp_conformance_0.10.0/          # shipped as swisp_conformance_0.10.0.tar.gz; the working copy has no version in its name
  README.md                     # how to run it, what PASS means, golden hashes per JetPack
  run_all.sh                    # build (if needed) + run every case -> results/report.{json,txt}
  MANIFEST.sha256               # sha256sum of every file in cases/ (checked by run_all.sh)
  app/                          # swisp_conform source: CMakeLists.txt, src/*.cpp
  cases/<engine>/<case_id>/     # one directory per case
    case.json                   # required
    isp_config.yaml             # optional: IspConfig keys this case changes (public YAML format)
    input_l.raw16 [input_r.raw16]
    golden_l.bin [golden_r.bin] # golden output, one per eye
    golden.sha256               # sha256sum format, every golden file of the case
  results/                      # written by run_all.sh (not shipped)
    report.json  report.txt  report.html
    <engine>/<case_id>/{out_l.bin, input.png, input_preview.png, golden.png, output.png, diff.png,
                        swisp.log, isp_config_effective.yaml, result.json}   # *_r.png for a right eye
```

- `<engine>`: lower case `[a-z0-9_]`, and the case's `engine` field must match the parent directory name.
  Engines in the kit (2026-12-02, harness1 / user decision): `demosaic`, `lsc`, `wb`, `ccm`, `tone`, `luma_nr`,
  `chroma_nr`, `sharpen`, `gray8`: 48 cases. `blc`, `stereo`, `geometry` and `pipeline` were dropped, and the
  AE/AWB cases were moved out of the customer kit. The format still accepts `eyes: stereo` and any engine name.
- `<case_id>`: `[a-z0-9_]`, unique within the kit, equal to the `id` field.

## case.json

Every path is relative to the case directory.

```json
{
  "format": "swisp-conform-case/1",
  "id": "tone_gamma18",
  "engine": "tone",
  "kind": "image",
  "title": "Gamma 1.8 tone curve",
  "description": "Free text for the customer.",
  "stages_on": ["demosaic", "blc", "wb", "lsc", "ccm", "tone"],
  "source": "harness vectors HT-ISP-TN-05/v005 (512x512 crop)",

  "width": 512,
  "height": 512,
  "bits": 10,
  "pattern": "RGGB",
  "eyes": "mono",
  "output": "BGR8",
  "sensor_mode": -1,
  "shading_corner_field": 0.0,

  "inputs": ["input_l.raw16"],
  "input_layout": "raw16_msb",
  "sensor": [ { "exposure_us": 16667, "gain": 100, "red_balance": 256, "blue_balance": 256 } ],

  "profile": { "module_profile": "", "usage_profile": "", "awb_calibration": "", "overrides": "" },
  "isp_config": "isp_config.yaml",

  "frames": 2,
  "golden": { "default": ["golden_l.bin"] },
  "tolerance": { "max_abs": 0, "mean_abs": 0.0, "diff_fraction": 0.0 }
}
```

| Field | Required | Meaning |
|---|---|---|
| `format` | yes | `"swisp-conform-case/1"`. The app refuses any other value. |
| `id`, `engine` | yes | Must equal the directory names (see above). |
| `kind` | no, `"image"` | `image`: raw in, picture out, compared to the golden. The app reports SKIP for any other kind (`ae`, `awb` are used by the internal AE/AWB kit, not shipped). |
| `title`, `description`, `source` | no | Free text. They are copied into the report. |
| `stages_on` | yes | The stages that are on in this output (informational). Use these names: `demosaic blc wb lsc ccm tone chroma_nr luma_nr sharpen`. The public API cannot turn off demosaic, blc, wb or lsc, so they are listed whenever they run. |
| `width`, `height` | yes | One eye. `RawParams::width/height`. |
| `bits` | no, 10 | `RawParams::bits` (8..16). |
| `pattern` | yes | `RGGB GRBG GBRG BGGR` (`RawParams::pattern`). |
| `eyes` | no, `"mono"` | `mono` or `stereo`. Stereo needs 2 inputs, 2 goldens and 1 or 2 `sensor` entries. |
| `output` | no, `"BGR8"` | `BGR8` or `GRAY8`. |
| `sensor_mode` | no, -1 | `RawParams::sensor_mode`. With -1 and `shading_corner_field` 0, shading correction is off. |
| `shading_corner_field` | no, 0 | `RawParams::shading_corner_field`. |
| `inputs` | yes | One file per eye, left first. Each file holds height rows of 16-bit little-endian samples, with no row padding unless `input_pitch_bytes` says otherwise. |
| `input_pitch_bytes` | no, width*2 | Bytes per row in the input file (even, ≥ width*2), for padded rows as the VI writes them (e.g. width 2000 → 4096 bytes). The file is height*pitch bytes and goes to `process()` with this pitch. |
| `input_layout` | no, `"raw16_msb"` | `raw16_msb`: MSB-aligned, as the Tegra VI writes it and as RawParams expects (10-bit saturates at 65472). `raw16_lsb`: values 0..2^bits-1. The app shifts them left by 16-bits before process(). |
| `sensor` | no | One entry per eye. A single entry applies to both eyes. Fields map to `SensorState`; defaults are `exposure_us` 0, `gain` -1, `red_balance` 256, `blue_balance` 256. The gain drives NR strength, black drift and toe, and the balance selects the CCM, so set them. |
| `profile` | no | `ProfileParams`. An empty string means the library default, with one exception: **`overrides` defaults to `""` (no overrides file)**, not `/var/lib/nexell_swisp/overrides.yaml`. A machine's own overrides would otherwise change the result. Relative paths are resolved against the case directory. Leave `module_profile` empty: release builds of 0.10.0 read only the installed bundle (`cns/module.bin`), and `openRaw` returns NotSupported for any other module profile. |
| `isp_config` | no | A YAML (or JSON) file in the `readIspConfig()` format (root `isp_config:`). It can be a subset. The app reads it over `IspSession::defaultConfig(profile)` and then calls `setConfig()`. Without it, the case runs on `defaultConfig(profile)`. |
| `frames` | no, 2 | How many times the same input goes through `process()` in one session. All outputs must be bit-identical (determinism check). The last one is compared to the golden. |
| `golden` | yes for `image` | Key → list of files, one per eye, left first. Raw output bytes with tight rows: BGR8 is width*3 bytes per row and GRAY8 is width bytes per row. The app uses the key for the board's L4T major (`r36` = JP6, `r39` = JP7) if present, otherwise `default`. With neither, or with a missing file, the case is SKIP (no golden). |
| `tolerance` | no, all 0 | Measured per byte (each channel sample) over all eyes. A case with differences passes only when **all three** hold: `max_abs` ≤ value, `mean_abs` ≤ value, and `diff_fraction` (differing bytes / all bytes) ≤ value. All 0 means bit-exact. |

### Verdicts

| Verdict | When |
|---|---|
| `PASS` | Bit-identical to the golden, and all frames identical. |
| `PASS_TOL` | Differs, but within `tolerance`, and all frames identical. |
| `FAIL` | Outside tolerance, or the frames of one run differ (`frames_consistent: false`). |
| `ERROR` | `case.json` is invalid, an input file is missing or the wrong size, or `openRaw`, `setConfig` or `process` failed. The Status text is in the report. |
| `SKIP` | Unknown `kind`, or no golden for this platform. |
| `GOLDEN` | `--make-golden` only: the golden was written. |
| `RENDER` | `--render-only` only: pictures written, nothing run or compared. |

`run_all.sh` / `swisp_conform` exit with 0 only when no case is FAIL or ERROR (SKIP does not count).

Changes after the first announcement (2026-12-02): `input_pitch_bytes` (harness1 request), the `GOLDEN` verdict, and the PNG pictures / report.html (`--no-png`, `--render-only`, verdict `RENDER`). The .ppm/.pgm files are gone.

2026-12-03: goldens remade with 0.9.3 (e9d7241), whose default usage profile is `view_L6_200lux`. The case format and the cases (inputs, case.json, isp_config.yaml) are unchanged. 5 kit goldens and both `app/samples` goldens changed. The 0.9.2 goldens are kept outside the kit, in `conformance_goldens_0.9.2/`. The 0.9.3 package rebuilt from 90d5045 (comments, docs and package scripts only) gives 48/48 bit-identical output. The goldens were not remade.

2026-12-03: target 0.10.0 (937e627, SONAME .so.0.10). `app/CMakeLists.txt` now asks for `find_package(nexell_swisp 0.10)`, so 0.9.x is not accepted. 48/48 bit-identical with the 0.9.3 goldens, which were not remade. `isp_config_effective.yaml` gains the ten new IspConfig fields: `tone.toe_sigmas`, `shading.{strength,gain_limit,high_gain_limit,high_gain_from_x}`, `chroma_nr.{radius,coarse_radius}`, `luma_nr.{method,radius}` and `sharpen.gain_floor`. A case's `isp_config.yaml` may set them like any other field. The kit's cases do not. `luma_mode0_x16` now reports one `adjusted` line (luma_nr.radius 4 → 1 for sensor mode 0), with the same output.

2026-12-03: 0.10.0 rebuilt from d0b1563. The profiles are installed as one sealed bundle `profiles/cns/module.bin` with usage/ and overrides_example.yaml beside it, and the separate YAML files are gone. Logs name bundle files `<bundle>#<name>`. 48/48 bit-identical with this kit; the goldens were not remade. The kit is shipped as `swisp_conformance_0.10.0.tar.gz`, and the working folder has no version in its name.

2026-12-03: 0.10.0 final package built from 476e17a. Only the .so changed; module.bin and the profiles are byte-identical to d0b1563. 48/48 bit-identical with this kit: the library maintainers ran it (board run when the package was built), the kit was not run again. Goldens not remade.

## Making goldens

`swisp_conform --make-golden [--golden-key default|r36|r39] <cases dir>` writes the last frame's output as the files that
`golden.<key>` names (left first) and writes `golden.sha256`. The golden files of a case must have the same names on every JetPack. Golden = release 0.9.3 GPU output (library commit e9d7241, as `--version` and `report.json` `env.library_commit` show it), made on jetson-03 (JP6) and confirmed bit-identical with 0.10.0 (476e17a, d0b1563 and 937e627), to be cross-checked on JP7. If JP7 gives the same bytes, keep `default` only. If not, add `r39` with JP7 files (for example `golden_l.r39.bin`).

## Report

`results/report.json`:

- `kit`: kit version, app version, case format.
- `env`: libraryVersion, libraryCommit, libraryCommitDate, libraryBuildType, L4T line from `/etc/nv_tegra_release`, host name, the installed module profile (`installedModuleProfile()`, `cns/module.bin` since 0.10.0) and every file in its `profiles/` folder with its sha256.
- `cases[]`: id, engine, kind, verdict, reason, `golden_key`, `bit_exact`, `max_abs`, `mean_abs`, `diff_bytes`, `diff_fraction`, `frames`, `frames_consistent`, per-eye `out_sha256` and `golden_sha256`, `process_ms` (informational), `adjusted` (IspApplyResult adjustments).
- `summary`: count per verdict.

`results/report.txt` is the same as a table.

`results/report.html` (unless `--no-png`) is one row per case: the verdict, the metrics and four pictures side by side
(`input_preview`, linking to `input`, then `golden`, `output` and `diff`). Pictures are linked by relative path. There is
no external resource, so the folder can be zipped and opened anywhere.

The PNGs:

- `input.png`: the mosaic as 8-bit grey (sample >> 8, after `raw16_lsb` is shifted to MSB).
- `input_preview.png`: each 2x2 cell as R, (Gr+Gb)/2, B. Levels are stretched from the 0.1 to the 99.5 percentile, then gamma 1/2.2.
- `golden.png` and `output.png`: RGB for BGR8 output, grey for GRAY8.
- `diff.png`: per pixel, max over channels of |output − golden| × 16, clamped to 255. It is black when the two are identical.

The PNGs are for people only; verdicts never use them. The encoder is in `app/src/png.hpp` (no zlib needed).

`--render-only` writes `input*.png` and `golden.png` (and the report) without opening a session. Its verdict is
`RENDER`. It works on any machine, including a build without the GPU ISP. `--no-png` turns all pictures and
report.html off.
