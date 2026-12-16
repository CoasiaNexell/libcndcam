# NSDNet Stereo Depth Model — Version 1.2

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

The TensorRT engines in this folder are built for JetPack 7.2.2. An engine depends on the TensorRT version and the
GPU, so use the folder for the board's JetPack.

Files are named `nsdnet_baseline<B>_<W>x<H>_<variant>_base2_fp16_<version>.engine`:

| Field | Meaning | Values |
| --- | --- | --- |
| `<B>` | Camera baseline the model is trained for (mm) | `20`, `60` |
| `<W>x<H>` | Model input resolution | `960x720`, `960x540`, `640x480` |
| `<variant>` | Model size ([Model Variants](#model-variants)) | `large`, `normal`, `small`, `nano` |
| `base2_fp16` | Build configuration (FP16 precision) | `base2_fp16` |
| `<version>` | Model version | `v1.2` |

## Benchmark Results

The following results are from the **Version 1.2** evaluation. **EPE** is the mean absolute error between predicted and ground-truth disparity, measured in pixels. **BAD2** is the fraction of evaluated pixels whose disparity error exceeds 2 pixels. Lower values are better for both metrics. **Jetson latency** is the measured inference time in milliseconds; lower latency means faster inference.

The *Epochs* column shows the training epoch target reported for each run, while *Best epoch* identifies the checkpoint with the best recorded evaluation result.

### 60 mm Baseline

| Resolution | Variant | GMAC | Parameters | Epochs | Best epoch | EPE | BAD2 | Jetson latency (ms) | Jetson latency with confidence map |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 960×720 | Large | 36.81 | 4.75 M | 800 | 798 | 1.147 | 0.126463 | 35.0187 | 39.7556 |
| 960×720 | Normal | 30.31 | 4.15 M | 800 | 798 | 1.106 | 0.124904 | 30.1214 | 35.1168 |
| 960×540 | Large | 27.76 | 4.75 M | 700 | 603 | 0.911 | **0.094219** | 25.3841 | 29.1304 |
| 960×540 | Normal | 22.84 | 4.15 M | 600 | 582 | 0.927 | 0.098277 | 21.8445 | 25.5301 |
| 640×480 | Small | 18.27 | 5.20 M | 700 | 648 | 1.195 | 0.135881 | 21.2474 | 23.4947 |
| 640×480 | Nano | 15.23 | 4.57 M | 600 | 576 | 1.116 | 00.128500 | 14.6082 | 16.7805 |

### 20 mm Baseline

| Resolution | Variant | GMAC | Parameters | Epochs | Best epoch | EPE | BAD2 | Jetson latency (ms) | Jetson latency with confidence map |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 960×720 | Large | 36.81 | 4.75 M | 600 | 486 | 0.996 | 0.092622 | 35.0187 | 39.7556 |
| 960×720 | Normal | 30.31 | 4.15 M | 600 | 576 | 1.116 | 0.128500 | 30.1214 | 35.1168 |
| 960×540 | Large | 27.76 | 4.75 M | 500 | 482 | 0.946 | **0.102533** | 25.3841 | 29.1304 |
| 960×540 | Normal | 22.84 | 4.15 M | 500 | 494 | 0.958 | 0.105111 | 21.8445 | 25.5301 |
| 640×480 | Small | 18.27 | 5.20 M | 600 | 574 | 1.008 | 0.119572 | 21.2474 | 23.4947 |
| 640×480 | Nano | 15.23 | 4.57 M | 600 | 448 | 0.955 | 0.112291 | 14.6082 | 16.7805 |

## Performance Notes

**Jetson inference performance.** The measurements were taken with the Jetson GPU running at **714 MHz**. The ranges below cover both baselines and both variants at each resolution.

| Resolution | Variants | Latency without confidence map | Approx. FPS without confidence map | Latency with confidence map | Approx. FPS with confidence map |
| --- | --- | ---: | ---: | ---: | ---: |
| 640×480 | Small / Nano | 14.6–21.2 ms | 47–68 | 16.8–23.5 ms | 43–60 |
| 960×540 | Normal / Large | 21.8–25.4 ms | 39–46 | 25.5–29.1 ms | 34–39 |
| 960×720 | Normal / Large | 30.1–35.0 ms | 29–33 | 35.1–39.8 ms | 25–28 |

The FPS figures are calculated from inference latency alone (`1000 / latency_ms`) and do not account for capture, preprocessing, postprocessing, or other pipeline overhead.
