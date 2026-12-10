# cndcam_stereo_recal

English | [한국어](README_KO.md)

Measures how far a stereo calibration has drifted, from raw left/right pairs saved earlier, and optionally
writes a calibration file with the correction. It runs the same estimator as the cndcam-viewer Calibration tab
(`cndcam::Recalibrator`, see [CALIBRATION_FORMAT.md section 10](../../../doc/CALIBRATION_FORMAT.md#10-recalibration-correction-format_version-2)),
but on files, without a camera.

## Build and Installation

Built with the SDK when `CNDCAM_BUILD_TOOLS` is ON (the default) and `cndcam_rectify` is in the build. The
executable is `cndcam_stereo_recal` in the build tree, and `cmake --install` puts it in `<prefix>/bin`.

## Usage

```
cndcam_stereo_recal --calib <yaml> --pairs <dir> [--max N] [--sensor-mode M]
                    [--out-size WxH] [--store block|fold --out <yaml>]
```

| Option | Description |
| --- | --- |
| `--calib <yaml>` | **Required.** The stereo calibration file to check |
| `--pairs <dir>` | **Required.** Folder with raw (unrectified) pairs named `left_<name>.png` and `right_<name>.png` |
| `--max N` | Number of pairs to use, spread evenly over the folder. Default `20` |
| `--sensor-mode M` | Calibration mode to use. Default: the mode whose read size matches the images |
| `--out-size WxH` | Rectified output size, when more than one mode reads the image size. Default: the image size |
| `--store block` | Write the correction as a `correction` block (format_version 2). The solve is kept unchanged |
| `--store fold` | Multiply the correction into `solve.R2` (format_version 1). This overwrites the calibration |
| `--out <yaml>` | Output file for `--store`. Required with it |

The images must be the size the calibration mode reads. The tool reads them as grayscale.

## What It Does

1. Measures the row error of the pairs under the calibration as it is, and fits a correction (pitch, roll,
   vertical scale of the right eye).
2. Measures the same pairs again with the correction applied, to check that it helped.
3. With `--store`, writes the calibration with the correction to `--out` only when the second pass has a lower
   median row error than the first. The input file is not changed.

It prints the calibration and mode used, the number of pairs, the row error and fitted correction of each pass
(`as is`, `corrected`), the correction relative to the solve (pitch, roll, vertical scale), and the row error
`|dy|` median, p95 and RMS before and after, in pixels.

## Exit Codes

| Code | Meaning |
| --- | --- |
| `0` | Measured (and stored, with `--store`). Also when the correction does not help and `--store` was not given |
| `1` | The calibration or the pairs could not be read, no mode matches, no estimate, the correction does not help with `--store`, or the file could not be written |
| `2` | Wrong arguments |

To write a correction to a GMSL module's calibration EEPROM, use the cndcam-viewer Calibration tab, or write the
file with `cndcam_gmsl_calib_eeprom`.
