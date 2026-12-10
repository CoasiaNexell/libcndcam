#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
"""Camera/Bayer replay: GPU ISP -> GPU rectify -> GPU NSDNet, with the cndcam Python module.

Python version of main.cpp, using the cndcam Python module (python/, built with the SDK).

    python3 tutorial_stereo.py config_from_cam.json
    python3 tutorial_stereo.py config_from_image.json

Camera (no left_image/right_image in the config): the CNS pair's GPU frames go straight through the
rectifier and the depth engine without leaving the device.
Image replay (force_to_insert): "before_isp" runs recorded Bayer16 files through the Nexell SW ISP
(cndcam.swisp, Jetson only); "before_rectify" and "after_rectify" take BGR images.
"""
import json
import os
import signal
import sys
import time
from pathlib import Path

import cv2
import numpy as np

try:
    import cndcam
except ImportError:  # Not installed: use the module from this repository's build folder.
    repo = Path(__file__).resolve().parents[2]
    for folder in repo.glob("build*/python"):
        sys.path.insert(0, str(folder))
    import cndcam

sys.path.insert(0, str(Path(__file__).resolve().parent))  # cndcam_isp.py, beside this file
from cndcam import swisp  # noqa: E402
import cndcam_isp  # noqa: E402

stopped = False


def stop(*_):
    global stopped
    stopped = True


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def load_bayer16(path, width, height):
    """Headerless, tightly packed little-endian uint16 Bayer samples, one per pixel. RAW10/RAW12
    packed files and padded camera dumps require a different loader."""
    require(os.path.isfile(path), f"Raw image not found: {path}")
    require(os.path.getsize(path) == width * height * 2, f"Bayer16 file size must equal width * height * 2: {path}")
    # '<u2' reads little-endian whatever the host byte order; astype makes it native for the SDK.
    return np.fromfile(path, dtype="<u2").astype(np.uint16).reshape(height, width)


def bayer_pattern(name):
    """Four-letter names describe the top-left 2x2 sensor cell, not the byte order of the
    demosaiced BGR8 output. Choosing the wrong pattern can swap red/blue."""
    patterns = {"RGGB": swisp.BayerPattern.Rggb, "GRBG": swisp.BayerPattern.Grbg,
                "GBRG": swisp.BayerPattern.Gbrg, "BGGR": swisp.BayerPattern.Bggr}
    require(name in patterns, "raw_bayer_pattern must be RGGB, GRBG, GBRG or BGGR")
    return patterns[name]


def main(argv):
    require(len(argv) == 2, "Usage: tutorial_stereo.py /path/to/config.json")
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    # Keep OpenCV CPU work single-threaded for repeatable timings. SDK capture threads and
    # CUDA/TensorRT execution are independent.
    cv2.setNumThreads(1)
    config = Path(argv[1]).resolve()
    require(config.is_file(), f"Cannot read config: {config}")
    with open(config, encoding="utf-8") as file:
        settings = json.load(file)

    def setting(key, fallback):
        return settings.get(key, fallback)

    def path(key):
        """A path from the config, relative to the config file like every path in it."""
        value = setting(key, "")
        return str((config.parent / value).resolve()) if value else ""

    # The SW ISP's module profile, relative to config.json like every path here. Empty: the one
    # installed with the library. A colour calibration named here replaces the one the module names.
    module_profile = path("module_profile")
    awb_calibration = path("white_balance_calibration")
    isp_profile = swisp.ProfileParams() if hasattr(swisp, "ProfileParams") else None
    if isp_profile is not None:
        isp_profile.module_profile = module_profile
        isp_profile.awb_calibration = awb_calibration
    width = setting("width", 1920)
    height = setting("height", 1080)
    mode = setting("sensor_mode", 3)
    info_duration = setting("info_duration", 0)
    require(info_duration >= 0, "info_duration must be non-negative")
    output_mode = setting("output_mode", "disparity")
    require(output_mode in ("", "disparity", "depth", "depth_color"),
            "output_mode must be empty, disparity, depth or depth_color")
    show_depth_color = output_mode == "depth_color"
    show_depth = output_mode in ("depth", "depth_color")
    output_window = "Depth (color)" if show_depth_color else "Depth (mm)" if show_depth else "Disparity"
    require(width > 0 and height > 0, "width and height must be positive")
    require(os.path.isfile(path("engine")), "engine file not found")

    # 1. Load the calibration for the actual camera resolution.
    query = cndcam.CalibrationModeQuery()
    query.out_w, query.out_h, query.sensor_mode = width, height, mode
    calibration_path = path("calibration")
    if not calibration_path:
        store = cndcam.GmslEepromStore()
        store.open_store(cndcam.CameraSide.Left)
        _, calibration = store.load_document()
        print(f"[tutorial] Calibration from EEPROM: {store.location()}")
    else:
        calibration = cndcam.load_stereo_calibration_yaml(calibration_path)
    rectify_params = cndcam.select_stereo_rectify_params(calibration, query)
    rectifier = cndcam.Rectifier(rectify_params, cndcam.RectifyDevice.Auto)
    require(rectifier.ready(), "Rectifier initialization failed")
    # A fixed display range for short and long baseline modules.
    short_range = rectify_params.baseline_m < 0.04
    depth_color_min_mm = 70.0 if short_range else 190.0
    depth_color_max_mm = 940.0 if short_range else 2830.0
    if show_depth_color:
        print(f"[tutorial] Depth color display range: {depth_color_min_mm:g} .. {depth_color_max_mm:g} mm")
    cuda_rectification = rectifier.has_cuda_output()
    print(f"[tutorial] Rectification backend: {'CUDA' if cuda_rectification else 'CPU'}")

    # File insertion points (the camera is used when the config names no images):
    # before_isp     : Bayer16 -> GPU ISP -> GPU rectify -> calc_cuda
    # before_rectify : BGR file -> host-input rectify -> calc
    # after_rectify  : BGR file -> calc (no additional rectification)
    left_path, right_path = path("left_image"), path("right_image")
    offline = bool(left_path or right_path)
    insert_at = setting("force_to_insert", "before_rectify")
    require(insert_at in ("before_isp", "before_rectify", "after_rectify"),
            "force_to_insert must be before_isp, before_rectify or after_rectify")
    insert_before_isp = offline and insert_at == "before_isp"
    insert_after_rectify = offline and insert_at == "after_rectify"
    gpu_input = not offline or insert_before_isp
    cndcam_isp_en = setting("cndcam_isp_en", 0) if insert_before_isp else 0
    require(cndcam_isp_en in (0, 1), "cndcam_isp_en must be 0 or 1")
    require(not insert_before_isp or hasattr(swisp, "IspSession"),
            "force_to_insert \"before_isp\" needs the Nexell SW ISP, which this build of the module does not have "
            "(it is available on a Jetson)")
    # Display is controlled by output_mode for every input path.
    show_windows = bool(output_mode)
    if gpu_input:
        require(cuda_rectification, "Camera/before_isp requires a CUDA rectifier (CNDCAM_WITH_CUDA=ON)")

    # 2. Camera frames stay on the device; BGR files use the host calc().
    depth = cndcam.create_calc_depth("nsdnet")
    params = cndcam.StereoParams()
    params.width, params.height = width, height
    # Optional result sampling only: calibration and model input sizes stay unchanged. A zero
    # pair preserves the original input-sized results.
    params.output_width = setting("output_width", 0)
    params.output_height = setting("output_height", 0)
    params.model_path = path("engine")
    # Request float disparity readback only when the viewer uses it. Headless/depth-display runs
    # keep that model output on the device.
    params.model_disparity_output = show_windows and not show_depth
    # ISP/files supply BGR8. The packer writes model channels in RGB order directly.
    params.model_input_rgb = True
    params.model_letterbox = True
    params.model_mean_std_en = setting("mean_std_en", 1) != 0
    params.model_mean = [0.485, 0.456, 0.406]
    params.model_std = [0.229, 0.224, 0.225]
    # Metric depth uses the rectified camera model and baseline. The SDK scales fx to the model
    # input width before evaluating Z = fx * B / d.
    params.left_intrinsics = rectifier.left_rectified_intrinsics()
    params.right_intrinsics = rectifier.right_rectified_intrinsics()
    params.baseline_m = rectifier.baseline()
    depth.open_engine(params)
    output_intrinsics = depth.intrinsics()
    print(f"[tutorial] Depth output: {output_intrinsics.width}x{output_intrinsics.height}")
    if gpu_input:
        require(depth.supports_cuda_input(), "Camera/before_isp requires NSDNet CUDA input support")

    # 3. Optional still pair makes the same loop usable without cameras.
    left = right = raw_left = raw_right = None
    left_load_ms = right_load_ms = 0.0
    raw_isp = None
    camera = None
    # Load each file once and replay its pixels from memory. Record startup I/O/decode cost
    # separately; it is never added to per-pair compute time.
    def load_file(filename):
        started = time.perf_counter()
        loaded = load_bayer16(filename, width, height) if insert_before_isp else cv2.imread(filename)
        return loaded, (time.perf_counter() - started) * 1000

    if offline:
        # ===============================================================================
        # Step 1. Prepare Image
        require(left_path and right_path, "Provide both image paths")
        if insert_before_isp:
            raw_left, left_load_ms = load_file(left_path)
            raw_right, right_load_ms = load_file(right_path)
            pattern_name = setting("raw_bayer_pattern", "GBRG")
            pattern = bayer_pattern(pattern_name)
            # Both choices return GPU BGR8 views. CndCamIsp adds camera-like statistics, filters
            # and control arithmetic, not sensor I/O.
            if cndcam_isp_en == 1:
                raw_isp = cndcam_isp.CndCamIsp(settings, width, height, mode, pattern, isp_profile)
            else:
                raw_isp = cndcam_isp.DirectIsp(settings, width, height, pattern, isp_profile)
            print(f"[tutorial] Bayer16 LE input: {pattern_name}")
        else:
            left, left_load_ms = load_file(left_path)
            right, right_load_ms = load_file(right_path)
            require(left is not None and right is not None, "Cannot load stereo image pair")
            require(left.shape[:2] == (height, width) and right.shape == left.shape,
                    "Image pair dimensions must match calibration width/height")
    else:
        # ===============================================================================
        # Step 1. Prepare Camera
        # The SDK owns capture/ISP threads and DMA-BUF imports. Request only its device views,
        # avoiding an ISP BGR download per eye.
        camera = cndcam.create_stereo_camera("cns_gmsl")
        camera.set_host_frames(False)
        capture = camera.default_open_params_for(module_profile)
        capture.white_balance_calibration = awb_calibration
        capture.width, capture.height = width, height
        capture.fps = setting("fps", 30)
        # Calibration mode IDs need not match the camera driver's IDs.
        capture.sensor_mode = setting("capture_sensor_mode", mode)
        require(capture.sensor_mode >= -1, "capture_sensor_mode must be -1 or non-negative")
        capture.left_serial = setting("left_device", "101")
        capture.right_serial = setting("right_device", "100")
        capture.preferred_format = cndcam.PixelFormat.BGR8
        camera.open_device(capture)

    # 4. One pair at a time, with no tutorial worker threads or buffer pools.
    if show_windows:
        waiting = np.full((540, 960, 3), 32, np.uint8)
        cv2.putText(waiting, "Waiting for stereo frames...", (40, 270),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 255), 2)
        for name in ("Left", "Right", output_window):
            cv2.namedWindow(name, cv2.WINDOW_NORMAL)
            cv2.resizeWindow(name, 640, 360)
            cv2.imshow(name, waiting)
        # Pump GUI events before the first potentially blocking camera grab.
        cv2.waitKey(30)
        print(f"[tutorial] OpenCV window initialized; DISPLAY={os.environ.get('DISPLAY', '(unset)')}",
              file=sys.stderr, flush=True)
        print(f"Left / Right model input images / NSDNet {output_mode}. Esc/q/Ctrl+C exits.")

    frame_number = 0
    while not stopped:
        # Zero preserves the single measurement after three warm-up pairs. Positive intervals
        # report frames N, 2N, 3N, ... (one-based).
        trace = frame_number == 3 if info_duration == 0 else (frame_number + 1) % info_duration == 0
        compute_start = stage_time = time.perf_counter()
        block_times = []

        # Store checkpoints without logging between blocks. Printing while measuring would
        # charge terminal/SSH latency to the next block.
        def stage(name):
            nonlocal stage_time
            if not trace:
                return
            now = time.perf_counter()
            block_times.append((name, (now - stage_time) * 1000))
            stage_time = now

        camera_grab_ms = -1.0

        def print_timing(compute_ms):
            if not trace:
                return
            if info_duration == 0:
                print("[timing] frame 4: one measurement after 3 warm-up pairs", file=sys.stderr)
            else:
                print(f"[timing] frame {frame_number + 1}: measurement every {info_duration} frames", file=sys.stderr)
            for name, ms in block_times:
                print(f"[timing] {name:<52} {ms:.3f} ms", file=sys.stderr)
            if camera_grab_ms >= 0:
                print(f"[capture timing] grab wait / delivery {camera_grab_ms:.3f} ms", file=sys.stderr)
                print("[capture timing] delivered frame in SDK threads; overlaps grab/compute, do not sum",
                      file=sys.stderr)
            print(f"[timing] compute total (excludes file IO / display / GUI) {compute_ms:.3f} ms", file=sys.stderr)
            if offline:
                print(f"[timing] file load total (startup once; NOT in compute)  "
                      f"{left_load_ms + right_load_ms:.3f} ms (L {left_load_ms:.3f} / R {right_load_ms:.3f})",
                      file=sys.stderr)
            sys.stderr.flush()
            if isinstance(raw_isp, cndcam_isp.CndCamIsp):
                raw_isp.report_frame(compute_ms)

        # Camera views borrow rotating output slots: consume them immediately in rectify_cuda().
        # The rectifier's outputs then survive inference and display here.
        model_left = model_right = None
        if gpu_input:
            # ===========================================================================
            # Step 2. ISP
            if offline:
                isp_left, isp_right = raw_isp.process(raw_left, raw_right)
                stage("GPU ISP + raw upload / statistics / AE/AWB")
            else:
                # The SW ISP runs inside the SDK; the frame arrives on the GPU.
                grab_start = time.perf_counter()
                try:
                    pair = camera.grab_frame()
                except cndcam.Error as error:
                    if not stopped:  # Ctrl+C interrupts a waiting grab; that is not an error.
                        raise RuntimeError(f"Stereo capture failed: {error}") from None
                    break
                if trace:
                    camera_grab_ms = (time.perf_counter() - grab_start) * 1000
                isp_left, isp_right = pair.cuda_left, pair.cuda_right
                require(not isp_left.empty() and not isp_right.empty(),
                        "Camera did not provide GPU ISP frames; requires CUDA Bayer capture")
                require(isp_left.format == cndcam.PixelFormat.BGR8 and isp_right.format == cndcam.PixelFormat.BGR8,
                        "Camera GPU ISP frames must be BGR8")
                require((isp_left.width, isp_left.height) == (width, height) and
                        (isp_right.width, isp_right.height) == (width, height),
                        "Captured dimensions differ from calibration configuration")
                stage("GMSL capture + GPU ISP (device buffers)")

            # ===========================================================================
            # Step 3. Rectification
            # Pass device buffers directly: no ISP BGR download or rectifier input upload.
            rectifier.rectify_cuda(isp_left, isp_right)
            model_left_gpu = rectifier.left_rect_cuda()
            model_right_gpu = rectifier.right_rect_cuda()
            stage("GPU rectification (device buffers)")

            # ===========================================================================
            # Step 4. Model Inference
            result = depth.calc_cuda_frame(model_left_gpu, model_right_gpu)
            # Finish non-default-stream work before measuring completion or allowing the next
            # iteration to recycle ISP/rectifier slots.
            cndcam.cuda_synchronize()
            stage("NSDNet calc_cuda: GPU packing + TensorRT + depth")
        else:
            stage("host buffer setup (no file IO)")
            model_left, model_right = left, right
            # A supplied after_rectify pair is treated as already rectified; applying the
            # calibration again would warp it a second time.
            if not insert_after_rectify:
                rectifier.rectify(left, right)
                model_left, model_right = rectifier.left_rect(), rectifier.right_rect()
            stage("rectification (skipped)" if insert_after_rectify else
                  "GPU rectification + upload/download" if cuda_rectification else "CPU rectification")
            result = depth.calc_frame(model_left, model_right)
            stage("NSDNet calc: CPU packing + TensorRT + depth")

        # End compute timing before any display copies or colorization.
        compute_ms = (time.perf_counter() - compute_start) * 1000
        if not show_windows:
            print_timing(compute_ms)
            frame_number += 1
            continue

        # ===============================================================================
        # Step 5. Get Depth Result
        # Only the viewer needs host BGR/depth images. Keep these copies outside compute timing.
        if gpu_input:
            display_frame = cndcam.Frame()
            display_frame.cuda_color = model_left_gpu
            left_display = cndcam.StereoPipeline.copy_color_to_host(display_frame)
            display_frame.cuda_color = model_right_gpu
            right_display = cndcam.StereoPipeline.copy_color_to_host(display_frame)
        else:
            left_display, right_display = model_left, model_right
        depth_mm = None
        if show_depth:
            # Z16 is in millimeters, with zero indicating an invalid depth sample.
            depth_mm = cndcam.StereoPipeline.copy_depth_to_host(result)
        stage("display image / depth readback")

        # ===============================================================================
        # Step 6. UI Display
        if show_depth:
            if show_depth_color:
                scale = 255.0 / (depth_color_max_mm - depth_color_min_mm)
                depth_gray = np.clip(depth_mm * scale - depth_color_min_mm * scale, 0, 255).astype(np.uint8)
                output_display = cv2.applyColorMap(depth_gray, cv2.COLORMAP_JET)
                output_display[depth_mm == 0] = 0
                stage("visualization: Z16 to JET (cndcam-viewer range)")
            else:
                # Zero stays black; values >= 5000 mm saturate to white.
                output_display = np.clip(depth_mm * (255.0 / 5000.0), 0, 255).astype(np.uint8)
                stage("visualization: Z16 to GRAY8 (0-5000 mm)")
        else:
            require(result.disparity is not None, "SDK did not return host float disparity")
            # Preserve disparity rendering: finite-value min/max per pair + JET.
            disparity = result.disparity
            valid = np.isfinite(disparity)
            gray = np.zeros(disparity.shape, np.uint8)
            if valid.any():
                low, high = float(disparity[valid].min()), float(disparity[valid].max())
                gray[valid] = np.clip((disparity[valid] - low) * (255.0 / max(high - low, 1e-12)), 0, 255)
            output_display = cv2.applyColorMap(gray, cv2.COLORMAP_JET)
            stage("visualization: normalization + JET")
        cv2.imshow("Left", left_display)
        cv2.imshow("Right", right_display)
        cv2.imshow(output_window, output_display)
        key = cv2.waitKey(1) & 0xFF
        stage("imshow / waitKey")
        print_timing(compute_ms)
        frame_number += 1
        # Window visibility queries vary by HighGUI backend/remote display. Use explicit exit
        # keys rather than interpreting visibility as exit.
        if key in (27, ord("q")):
            break

    # No GPU consumers remain here: each iteration waits before proceeding. Stop acquisition
    # before closing inference and viewer resources.
    print("[tutorial] stopping capture", file=sys.stderr, flush=True)
    if camera is not None:
        camera.close()
    print("[tutorial] capture stopped; closing inference/display", file=sys.stderr, flush=True)
    depth.close()
    if show_windows:
        cv2.destroyAllWindows()
    print("[tutorial] stopped", file=sys.stderr, flush=True)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except Exception as error:  # Report like the C++ tutorial and exit with 1.
        print(f"stereodepth: {error}", file=sys.stderr)
        sys.exit(1)
