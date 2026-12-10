#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
"""Open a USB depth camera and display its colour and depth frames with OpenCV.

Python version of main.cpp, using the cndcam Python module (python/, built with
-DCNDCAM_BUILD_PYTHON=ON).

    python3 tutorial_depth.py [backend] [serial]
"""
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
    # Linux: build/python. Windows: build_win/cndcam_depthcam/Release, beside the DLLs it needs.
    for folder in [*repo.glob("build*/python"), *repo.glob("build*/cndcam_depthcam/Release")]:
        sys.path.insert(0, str(folder))
    import cndcam

stopped = False


def stop(*_):
    global stopped
    stopped = True


def require(ok, message):
    if not ok:
        raise RuntimeError(message)


def main(argv):
    require(len(argv) <= 3, "Usage: tutorial_depth.py [backend] [serial]")
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)

    # Accept a backend and optional serial on the command line.
    backend = argv[1] if len(argv) >= 2 else "cnd_usb"
    serial = argv[2] if len(argv) == 3 else ""
    with cndcam.create_depth_camera(backend) as camera:
        params = cndcam.OpenParams()
        params.serial = serial
        # USB enumeration and V4L2 node registration can lag behind power-on.
        deadline = time.monotonic() + 10
        waiting = False
        while True:
            try:
                camera.open_device(params)
                break
            except cndcam.Error as error:
                if error.status != cndcam.StatusCode.DeviceNotFound or time.monotonic() >= deadline:
                    raise RuntimeError(f"Cannot open USB depth camera: {error}") from None
                if not waiting:
                    print("Waiting for USB depth camera (up to 10 seconds)...", file=sys.stderr)
                    waiting = True
                time.sleep(1)
                if stopped:
                    return 0

        # Keep the backend's open-time mode; only report it.
        mode = camera.capture_mode()
        if mode:
            print(f"Capture mode: {mode.description}")

        cv2.namedWindow("Color", cv2.WINDOW_NORMAL)
        cv2.namedWindow("Depth", cv2.WINDOW_NORMAL)
        print("Displaying camera colour and depth. Press q or Esc to exit.")
        frame_number = 0
        while not stopped:
            try:
                frame = camera.grab_frame()
            except cndcam.Error as error:
                if not stopped:  # Ctrl+C interrupts a waiting grab; that is not an error.
                    print(error, file=sys.stderr)
                break
            require(frame.color is not None, "Camera returned an empty colour image")
            if frame_number == 0:
                print(f"Frame size: {frame.color.shape[1]}x{frame.color.shape[0]}")
            frame_number += 1
            cv2.imshow("Color", frame.color)

            require(frame.depth is not None, "Camera returned an empty depth image")
            # Match the viewer's default depth range (0.2 m to 2.9 m) and colormap.
            scale = camera.intrinsics().depth_scale or 0.001
            min_raw, max_raw = 0.2 / scale, 2.9 / scale
            span = max(max_raw - min_raw, 1.0)
            depth8 = np.clip(np.rint((frame.depth - min_raw) * (255.0 / span)), 0, 255).astype(np.uint8)
            colored = cv2.applyColorMap(depth8, cv2.COLORMAP_JET)
            colored[frame.depth == 0] = 0
            cv2.imshow("Depth", colored)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
    cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main(sys.argv))
    except Exception as error:  # Report like the C++ tutorial and exit with 1.
        print(f"tutorial_depth: {error}", file=sys.stderr)
        sys.exit(1)
