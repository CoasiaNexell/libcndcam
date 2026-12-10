# USB Depth Camera Tutorial

English | [한국어](README_KO.md)

Open a USB depth camera through the cndcam SDK and display its colour and depth frames with OpenCV. The camera computes depth; this tutorial does not run stereo matching or NSDNet inference.

The tutorial comes in two forms that behave the same: the C++ program (`main.cpp`) and a Python script (`tutorial_depth.py`, see [Python version](#python-version)).

## Requirements

- Linux (PC or Jetson) or Windows (x64, Visual Studio 2022), with the USB camera connected and its video devices accessible.
- A cndcam SDK build that includes the selected USB depth-camera backend.
- OpenCV with HighGUI support and an active display session.

The tutorial uses the SDK's installed headers and libraries. Set `CNDCAM_ROOT` if the SDK checkout is not at the default location (`libcndcam`).

## Technology and API sequence

This example uses `cndcam_depthcam` to receive RGB-D images and OpenCV HighGUI to display them. The camera computes depth internally. The example displays the resulting frames without calling `cndcam_calcdepth` or `cndcam_rectify`.

1. Create the backend with `createDepthCamera(backend)`. The executable defaults to `cnd_usb` when run without arguments.
2. Create `OpenParams`, optionally set `serial`, and call `camera->openDevice(params)`. It returns a `cndcam::Status`; on failure `status.code()` and `status.message()` say why (for example `DeviceNotFound` or `PermissionDenied`). The example does not set `width`, `height`, or `fps`, so the backend's default capture mode remains active.
3. Query the active mode name through the optional `ICaptureModeControl` capability. The example does not change the mode.
4. Call `camera->grabFrame(frame)` in a loop (the `bool grab()` form still works; `lastStatus()` then holds the reason) and display `frame.color` and `frame.depth`. Call `camera->close()` on exit.

Configure the example with the `tutorial_depth [backend] [serial]` command arguments. Specify a serial when multiple cameras are connected. Check the camera connection, SDK backend, and OpenCV display environment before building and running it with the commands below.

## Grabbed frame data format

`grabFrame(cndcam::Frame&)` fills the color and depth images and their metadata. This example requires the following formats and reports an error if they differ.

| Field | Format | Meaning |
| --- | --- | --- |
| `frame.color` | `BGR8`, 3 bytes per pixel, `CV_8UC3` | Color image in B, G, R order |
| `frame.depth` | `Z16`, 2 bytes per pixel, `CV_16UC1` | Unsigned raw depth. A value of `0` means invalid depth |
| `frame.intrinsics.depth_scale` | `double`, meters per raw unit | Frame metadata for converting raw depth to meters |
| `frame.timestamp_ns`, `frame.seq` | `uint64_t` | Capture timestamp and frame sequence metadata |

Each `ImageBuffer` contains `data`, `width`, `height`, `stride` (**bytes per row**), and `format`. `data` is a non-owning view; copy it while the frame is alive if you need to retain it. Pass `stride` as the `cv::Mat` step rather than assuming rows are packed to `width × bytes per pixel`. Other `Frame` fields may be empty depending on the backend and mode.

## Build and run

From this directory:

```bash
./build.sh
./run.sh
```

`build.sh` first rebuilds the selected SDK and stages it in `<CNDCAM_ROOT>/install`, then builds the tutorial against that SDK. Existing SDK build options (CUDA, NSDNet, camera backends) are preserved. Cached system SDK package paths are cleared to avoid mixing old headers with this checkout. No `sudo` is needed. Configure SDK backend options in `<CNDCAM_ROOT>/build` before running the script.


`./run.sh` runs `./build/tutorial_depth cnd110`. Run the executable without arguments to use its `cnd_usb` default.

```bash
./build/tutorial_depth
```

Pass a backend name accepted by `createDepthCamera`, and optionally a camera serial:

```bash
./build/tutorial_depth cnd_usb CAMERA_SERIAL
```

Press **q** or **Esc** to quit. **Ctrl+C** also stops the capture loop.

### Windows

`build.sh` and `run.sh` are for Linux. On Windows, build and install the SDK first ([Quick Guide 5.3 to 5.6](../../doc/QUICK_GUIDE.md#5-windows)),
then run the following in Developer PowerShell for VS 2022 from this directory. The tutorial finds the SDK in
`<CNDCAM_ROOT>\install`, the default installation path; for another path, add `-DCMAKE_PREFIX_PATH=<installation path>`.

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
build\Release\tutorial_depth.exe cnd110
```

## What it displays

- **Color** shows the captured BGR8 color frame.
- **Depth** shows the Z16 frame with a JET colormap over a fixed 0.2–2.9 m range. The example uses `camera->intrinsics().depth_scale` in meters per raw unit, falling back to `0.001` when that value is nonpositive. Invalid depth (`0`) appears black. (cndcam-viewer's CND session sets its range from the product's baseline instead; see `apps/CNDCAM_VIEWER.md`.)

The tutorial preserves the capture mode selected when the camera opens. It prints the active mode and the first color frame's dimensions to help compare its capture geometry with cndcam-viewer's CND session.

## Python version

`tutorial_depth.py` is `main.cpp` ported to the `cndcam` Python module (pybind11). The module's calls are in the [Python API Reference](../../doc/PYTHON_API_REFERENCE.md).

- Arguments: the same
- Display windows: the same two
- Steps: the same order

### Requirements

- `numpy` and OpenCV for Python (`cv2`) to run the script (`pip install numpy opencv-python`, or the system `python3-opencv`/`python3-numpy` packages).
- The module's own requirements (Python development files, pybind11) are in [python/README.md](../../python/README.md#요구-사항) (Korean).

### Build the module

The module is built together with the SDK, so `./build.sh` above already produced it. Its location and how to put it on the module search path are in [python/README.md](../../python/README.md#빌드) (Korean).

### Run

```bash
python3 tutorial_depth.py                      # backend cnd_usb, as the C++ program without arguments
python3 tutorial_depth.py cnd110               # backend name
python3 tutorial_depth.py cnd_usb CAMERA_SERIAL
```

The script uses the module in `<CNDCAM_ROOT>/build*/python`. If your build folder is elsewhere, put it on the search path as described in [python/README.md](../../python/README.md#불러오기).

Press **q** or **Esc** to quit. **Ctrl+C** also stops the capture loop.


## Troubleshooting

- If the backend is unavailable, rebuild/install the SDK with that backend enabled and point `CNDCAM_ROOT` at the matching SDK checkout.
- If the camera cannot open, check USB connection, video-device permissions, and that another process is not using the camera.
- If OpenCV cannot open a display, run in a desktop session or configure GUI forwarding.
- Module problems (`ModuleNotFoundError`): see [python/README.md](../../python/README.md#문제-해결) (Korean).
