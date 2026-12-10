# NSDNet Stereo Depth Model — Version 1.0

NSDNet is a stereo matching model designed to estimate disparity from rectified stereo image pairs. This README summarizes the available model variants, benchmark results, training checkpoints, and deployment performance on NVIDIA Jetson hardware.

## Overview

NSDNet supports two stereo camera baselines: **60 mm**, intended for medium- to longer-range sensing, and **20 mm**, intended for close-range and indoor applications. The specified maximum disparity is **368.5 pixels**. The deployment targets include the **NVIDIA Jetson Orin Nano** and edge NPUs.

## Model Variants

Four model sizes are available to accommodate different accuracy and latency requirements.

| Variant | Input resolution | GMAC | Parameters | Intended use |
| --- | --- | ---: | ---: | --- |
| Large | 960×720 / 960×540 | 36.81 / 27.76 | 4.75 M | Higher-resolution, accuracy-oriented inference |
| Normal | 960×720 / 960×540 | 30.31 / 22.84 | 4.15 M | Balance between accuracy and computational cost |
| Small | 640×480 | 18.27 | 5.20 M | Real-time edge inference |
| Nano | 640×480 | 15.23 | 4.57 M | Low-latency, NPU-oriented deployment |

## Engine Files

The TensorRT engines in this folder are built for JetPack 6.2.1. An engine depends on the TensorRT version and the
GPU, so use the folder for the board's JetPack.

Files are named `nsdnet_baseline<B>_<W>x<H>_<variant>_base2_fp16_<version>.engine`:

| Field | Meaning | Values |
| --- | --- | --- |
| `<B>` | Camera baseline the model is trained for (mm) | `20`, `60` |
| `<W>x<H>` | Model input resolution | `960x720`, `960x540`, `640x480` |
| `<variant>` | Model size ([Model Variants](#model-variants)) | `large`, `normal`, `small`, `nano` |
| `base2_fp16` | Build configuration (FP16 precision) | `base2_fp16` |
| `<version>` | Model version | `v1.0` |

## Benchmark Results

The following results are from the **Version 1.0** evaluation. **EPE** is the mean absolute error between predicted and ground-truth disparity, measured in pixels. **BAD2** is the fraction of evaluated pixels whose disparity error exceeds 2 pixels. Lower values are better for both metrics. **Jetson latency** is the measured inference time in milliseconds; lower latency means faster inference.

The *Epochs* column shows the training epoch target reported for each run, while *Best epoch* identifies the checkpoint with the best recorded evaluation result.

### 60 mm Baseline

| Resolution | Variant | GMAC | Parameters | Epochs | Best epoch | EPE | BAD2 | Jetson latency (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 960×720 | Large | 36.81 | 4.75 M | 1000 | 932 | 1.644 | 0.187457 | 37.0401 |
| 960×720 | Normal | 30.31 | 4.15 M | 1000 | 932 | 1.645 | 0.204297 | 32.4183 |
| 960×540 | Large | 27.76 | 4.75 M | 800 | 773 | **0.707** | **0.062800** | 28.5209 |
| 960×540 | Normal | 22.84 | 4.15 M | 750 | 703 | 0.735 | 0.068700 | 24.5374 |
| 640×480 | Small | 18.27 | 5.20 M | 800 | 765 | 1.615 | 0.210030 | 18.6369 |
| 640×480 | Nano | 15.23 | 4.57 M | 800 | 776 | 1.720 | 0.215267 | 17.3117 |

For the 60 mm baseline, **Large at 960×540** delivers the lowest EPE (0.707) and BAD2 (0.062800). **Normal at 960×540** offers a faster alternative, reaching 24.54 ms while maintaining an EPE of 0.735. The 640×480 models reduce latency further, although their measured disparity errors are higher in this evaluation.

### 20 mm Baseline

| Resolution | Variant | GMAC | Parameters | Epochs | Best epoch | EPE | BAD2 | Jetson latency (ms) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 960×720 | Large | 36.81 | 4.75 M | 730 | 676 | 1.253 | 0.137897 | 37.0401 |
| 960×720 | Normal | 30.31 | 4.15 M | 800 | 771 | 1.291 | 0.146377 | 32.4183 |
| 960×540 | Large | 27.76 | 4.75 M | 400 | 320 | 0.899 | 0.095400 | 28.5209 |
| 960×540 | Normal | 22.84 | 4.15 M | 460 | 441 | 0.947 | 0.102700 | 24.5374 |
| 640×480 | Small | 18.27 | 5.20 M | 600 | 595 | 0.878 | **0.096776** | 18.6369 |
| 640×480 | Nano | 15.23 | 4.57 M | 600 | 597 | **0.876** | 0.100217 | 17.3117 |

For the 20 mm baseline, the **640×480 Nano** variant achieves the lowest EPE (0.876) and the shortest inference time (17.31 ms). The **Small** variant has a slightly lower BAD2 (0.096776 versus 0.100217), at the cost of approximately 1.33 ms of additional latency. These results make both variants attractive for latency-sensitive, close-range applications.

## Performance Notes

**Input resolution and training data.** In the 60 mm evaluation, the 960×540 models outperform the tested 4:3 configurations in disparity accuracy. The source evaluation attributes the weaker 640×480 and 960×720 results primarily to issues with the **nxRender 4:3 synthetic dataset** and a shortage of matching real-camera images in **nxCamDataset**. These are reported explanations rather than independently established causes.

**Jetson inference performance.** The measurements were taken with the Jetson GPU running at **714 MHz**. Across both baseline configurations, the recorded inference times are:

| Resolution | Variants | Latency | Approximate throughput |
| --- | --- | --- | --- |
| 640×480 | Small / Nano | 17.3–18.6 ms | 54–58 FPS |
| 960×540 | Normal / Large | 24.5–28.5 ms | 35–41 FPS |
| 960×720 | Normal / Large | 32.4–37.0 ms | 27–31 FPS |

The FPS figures are calculated from inference latency alone (`1000 / latency_ms`) and do not account for capture, preprocessing, postprocessing, or other pipeline overhead.

**Choosing a model.** For the 60 mm baseline, **960×540 Large** is the accuracy-oriented choice, while **960×540 Normal** provides a useful reduction in latency with only a modest loss of accuracy. For the 20 mm baseline, **640×480 Nano** offers the best measured combination of EPE and speed, whereas **640×480 Small** gives a slightly better BAD2 score. These recommendations apply to the supplied benchmark results and may change with the evaluation dataset or deployment setup.
