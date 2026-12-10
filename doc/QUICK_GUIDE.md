# CNDCAM SDK Quick Guide

English | [한국어](QUICK_GUIDE_KO.md)

This guide explains how to download and build the CNDCAM SDK and view depth output from your camera.
Complete Sections 1 and 2, then follow the section for your platform (Sections 3–5).

| Camera | Environment |
|---|---|
| CND100, CND110 | [Linux PC, Raspberry Pi](#3-linux-pc-raspberry-pi), [Jetson](#4-jetson), [Windows](#5-windows) |
| CNS100, CNS101 | [Jetson](#4-jetson) |

For other documents, see the [README](../readme.md).

---

## 1. Download

Git, an internet connection, a GitHub SSH key, and access to the repository are required. If you do not have
an SSH key, create one and add it to your GitHub account as described in the
[GitHub documentation](https://docs.github.com/en/authentication/connecting-to-github-with-ssh). To use a CNS
camera, you also need access to the driver repository (cndcam_jetson_bsp), which is fetched as a submodule
in [Install the Driver](#43-install-the-driver-for-cns).

```bash
git clone git@github.com:CoasiaNexell/libcndcam.git
cd libcndcam
```

Run all later commands from the libcndcam directory. The viewer saves captured frames under `capture/` in the
working directory.

---

## 2. Camera Connection

CND cameras connect over USB to a Linux PC, a Raspberry Pi, a Windows PC, or a Jetson board. CNS cameras connect over
GMSL and require a Jetson board with a GMSL expansion board mounted on it.

### 2.1 CND Cameras

Connect the camera's USB Type-C port to a USB 3.x port on the host. On USB 2.0, the available modes are
limited.

<p align="center">
  <img src="images/quick_guide/connect_usb_camera.jpg" alt="USB connection of a CND camera" width="315"><br>Camera
</p>

### 2.2 CNS Cameras

Use two FAKRA cables to connect the camera to the GMSL expansion board (deserializer board) mounted on the
Jetson board. The figure below shows a Waveshare MAX9296A-Board. The device follows the camera port.

<div align="center">

<table>
  <tr>
    <td align="center" valign="bottom"><img src="images/quick_guide/connect_gmsl_camera.jpg" alt="video101 and video100 ports of the camera" width="340"></td>
    <td align="center" valign="bottom"><img src="images/quick_guide/connect_gmsl_board.jpg" alt="GMSL expansion board" width="440"></td>
  </tr>
  <tr>
    <td align="center">Camera</td>
    <td align="center">Deserializer Board</td>
  </tr>
</table>

</div>

| | Left | Right |
|---|---|---|
| Device | `/dev/video101` | `/dev/video100` |

---

## 3. Linux PC, Raspberry Pi

The steps are the same on an x86_64 PC and a Raspberry Pi.

### 3.1 Tested Environment

| | Linux PC | Raspberry Pi |
|---|---|---|
| Hardware | x86_64 | Raspberry Pi 5 (aarch64) |
| OS | Ubuntu 22.04 | Ubuntu 24.04 |
| GCC | 11.4 | 13.3 |
| CMake | 3.22.1 | 3.28.3 |
| OpenCV | 4.5.4 (with ximgproc) | 4.6.0 (with ximgproc) |

OpenGL and X11 development packages are also required.

### 3.2 Install Dependencies

```bash
sudo apt install build-essential cmake git libopencv-dev libgl-dev \
  libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

### 3.3 Build

```bash
cmake -S src/standalone -B build
cmake --build build -j
```

### 3.4 Run

```bash
./build/apps/cndcam-viewer
```

Press **CND** at the top right of the window, select the camera in the Devices section of the Controls panel, then
press **Apply**. To change the mode, pick Image Mode, Resolution, and Frame Rate, and press Apply again. The following
figure shows the viewer displaying output from a CND110 camera.

<p align="center">
  <img src="images/user_guide/common_2d.png" alt="CND110 running" width="1150">
</p>

Check the following in the viewer's 2D Depth panel:

- **Color:** Near objects are shown in blue and the far background in red and
  yellow.
- **Distance:** Hovering the mouse over the panel shows the distance at that pixel (Distance: 0.916 m).
  Compare it with the actual distance.
- **Invalid areas:** Invalid pixels, shown in black, can occur on textureless walls, reflective surfaces, and
  objects closer than the minimum measurement distance. If they appear irregularly across the whole image, check
  the exposure and the calibration.

---

## 4. Jetson

### 4.1 Tested Environment

| | JetPack 6 | JetPack 7 |
|---|---|---|
| Hardware | NVIDIA Jetson Orin | NVIDIA Jetson Orin |
| JetPack | 6.2.1 (L4T R36.4.7) | 7.2.2 (L4T R39.2.2) |
| GCC | 11.4 | 13.3 |
| CMake | 3.22.1 | 3.28.3 |
| CUDA Toolkit | 12.6 | 13.2 |
| TensorRT | 10.3 | 11.4 |
| OpenCV | 4.10.0 | 4.14.0 |

OpenCV is built with ximgproc, cudaimgproc, and cudawarping.

### 4.2 Install Dependencies

Install the following packages.

```bash
sudo apt install build-essential cmake git libgl-dev \
  libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev
```

This guide assumes the following are installed on the board. For installation, see the NVIDIA and OpenCV
documentation:

- CUDA Toolkit
- TensorRT
- OpenCV: installed in `/usr/local` (with ximgproc, cudaimgproc, and cudawarping)

Check the installation with the following commands.

```bash
/usr/local/cuda/bin/nvcc --version
dpkg -l | grep libnvinfer-dev
/usr/local/bin/opencv_version -v | grep -E 'ximgproc|cudaimgproc|cudawarping'
```

### 4.3 Install the Driver (for CNS)

To use a CNS camera, install the nv_s5k3lu driver. Skip this step if you are using only CND cameras.

```bash
git submodule update --init
cd resource/driver
tools/build.sh jetson --install --reboot
```

The installation also sets up the camera overlay. After the reboot,
return to the libcndcam directory and continue with the next section. For detailed options and checks, see the
[driver build guide](../resource/driver/tools/BUILD_GUIDE.md).

### 4.4 Install the Nexell SW ISP (for CNS)

The CNS camera's ISP, auto exposure and auto white balance are the Nexell SW ISP, a separate library shipped as a
package in `prebuilt/nexell_swisp/`, one for each JetPack (version 0.10.0: `libnexell-swisp_0.10.0+jp6_arm64.deb` for
JetPack 6, `libnexell-swisp_0.10.0+jp7_arm64.deb` for JetPack 7). The configure step in 4.5 installs it: it checks the JetPack, picks
that JetPack's package, and compares the installed `libnexell-swisp` with it. When
the package is missing or another version is installed (a newer one too), it shows the installed version and runs

```bash
sudo apt-get install -y --no-remove --allow-downgrades <checkout>/prebuilt/nexell_swisp/libnexell-swisp_0.10.0+jp6_arm64.deb   # +jp7 on JetPack 7
```

asking for the sudo password on the terminal. The package depends on the JetPack's CUDA runtime, which apt checks;
the OpenCV version in 4.1 (installed in `/usr/local` as in 4.2) must already be there, and the installation warns when it is not.

To install it yourself instead, configure with `-DCNDCAM_SWISP_AUTO_INSTALL=OFF`: the configure step then stops with
the command to run when the installed package is missing or another version. Either way the Jetson build does not go on
without the right package. To build for CND cameras only, without the SW ISP, add `-DCNDCAM_WITH_JETSON_CAPTURE=OFF`.

It installs under `/usr`: the library, its headers and CMake package, and `share/nexell_swisp/` (the camera module
profiles and the licence). It also creates `/var/lib/nexell_swisp`, where a board's own ISP settings can be
placed (`overrides.yaml`; see `/usr/share/nexell_swisp/profiles/overrides_example.yaml`).

### 4.5 Build

```bash
cmake -S src/standalone -B build -C cmake/jetson.cmake
cmake --build build -j"$(nproc)"
```

`cmake/jetson.cmake` enables CUDA, Jetson capture (the CNS camera), and NSDNet, and disables the test build. The first
command checks and, if needed, installs the Nexell SW ISP (4.4). The configure log lines
"Nexell SW ISP: installed libnexell-swisp 0.10.0 matches libnexell-swisp_0.10.0+jp6_arm64.deb" and
"Nexell SW ISP: 0.10.0, /usr/lib/cmake/nexell_swisp" show that the right SW ISP was found. If OpenCV is not in
`/usr/local`, add `-DOpenCV_DIR=<OpenCV path>/lib/cmake/opencv4` before `-C` in the first command.

### 4.6 Run

For a CNS camera, check the devices first.

```bash
ls /dev/video101 /dev/video100
```

Run the viewer.

```bash
./build/apps/cndcam-viewer
```

Choose the session with **CND** or **CNS** at the top right of the window. The CND session works as in [3.4 Run](#34-run).
The CNS session opens the camera with the `startup` settings in `apps/config/cndcam_config.yaml`. To change a
setting, pick it in the Controls panel and press **Apply**.

Check the depth in the 2D Depth panel, following the output verification steps in
[3.4 Run](#34-run). The following figure shows the viewer displaying output from a CNS100 camera on a Jetson.

<p align="center">
  <img src="images/user_guide/cns_2d.png" alt="CNS100 running" width="1150">
</p>

### 4.7 Install

To run the viewer and the SDK without the source tree, install them:

```bash
sudo cmake --install build                  # into /usr/local
cmake --install build --prefix ~/cndcam     # or anywhere else, without sudo
```

| Installed | What |
|---|---|
| `<prefix>/bin/cndcam-viewer` | The viewer |
| `<prefix>/etc/cndcam/cndcam_config.yaml` | The viewer's settings; its engine paths name the installed engines |
| `<prefix>/lib/cndcam/models/*.engine` | The NSDNet engines for the JetPack the build was made on |
| `<prefix>/lib/libcndcam_*.so`, `include/cndcam/`, `lib/cmake/cndcam_*/` | The SDK |
| `<prefix>/bin/cndcam_*` | Diagnostic tools |

The engines and the config's paths are relative to each other, so the installed tree can be moved as a whole. The
installed viewer reads `<prefix>/etc/cndcam/cndcam_config.yaml`; `--config <file>` or the `CNDCAM_CONFIG`
environment variable chooses another. The engines suit only the JetPack the build was made on: after a JetPack
upgrade, build and install again (the viewer warns when they differ). On a Linux PC the same command installs
everything but the engines.

---

## 5. Windows

### 5.1 Requirements

- Windows, x64
- Visual Studio 2022 (Desktop development with C++)
- CMake 3.21 or later
- vcpkg
- OpenCV 4.x (with ximgproc)

### 5.2 Install Dependencies

After installing Visual Studio 2022 and CMake, run the following. The last command builds OpenCV from source
and takes a long time.

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\vcpkg
C:\vcpkg\bootstrap-vcpkg.bat
C:\vcpkg\vcpkg.exe install opencv4[contrib]:x64-windows glfw3:x64-windows
```

### 5.3 Build

Run the following commands in Developer PowerShell for VS 2022.

```powershell
cmake -S src\standalone -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

If vcpkg is not in `C:\vcpkg`, change the `-DCMAKE_TOOLCHAIN_FILE` path in the first command.

### 5.4 Run

```powershell
build\apps\Release\cndcam-viewer.exe
```

Follow the camera selection and output verification steps in [3.4 Run](#34-run).

### 5.5 Install the SDK

To build or run an application with the SDK, install the SDK. The default installation path is
`libcndcam\install` and does not require administrator rights. To install elsewhere, add `--prefix <path>`.

```powershell
cmake --install build --config Release
```

The installation folder contains the following:

- `include\`: headers
- `lib\`: `.lib` files, and the CMake configuration files in `lib\cmake\`
- `bin\`: tools, the SDK DLLs, and required DLLs such as OpenCV

### 5.6 Set the Environment Variable

Add `<installation path>\bin` to `Path` once. The default path is `libcndcam\install\bin`.

1. Search for "environment variables" in the Start menu and open Edit environment variables for your account.
2. Select the user variable `Path`, then choose Edit → New and add `<installation path>\bin`.
3. Close any open terminals and open a new one.

This has the following effects:

- **Running an application:** the SDK DLLs are found.
- **Building an application:** CMake takes the folder above `...\bin` in `Path` as the SDK location.

Do not use the `setx` command. It can truncate `Path` at 1024 characters.

### 5.7 Build an Application with the SDK

Add the following to the application's `CMakeLists.txt`. Add a `find_package` for each module you need, such
as `cndcam_calcdepth`, `cndcam_rectify`, and `cndcam_imageviewer`.

```cmake
find_package(cndcam_depthcam REQUIRED)
target_link_libraries(my_app PRIVATE cndcam::depthcam)
```

After updating `Path`, build with the following commands.

```powershell
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake
cmake --build build --config Release
```

If the SDK is installed in a non-default location, specify `-DCMAKE_PREFIX_PATH=<installation path>`.
Alternatively, add `<installation path>\bin` to `Path`.

If OpenCV was installed without vcpkg, or if multiple OpenCV installations are present, specify the same
`-DOpenCV_DIR=<OpenCV installation path>/lib/cmake/opencv4` used to build the SDK. The application must use
the same OpenCV that the SDK was built with.

---

## Reference: Build Options

The main build options that default to ON:

| Option | Description |
|---|---|
| `CNDCAM_BUILD_VIEWER` | 2D and 3D viewer (`cndcam_imageviewer`) |
| `CNDCAM_BUILD_APPS` | Viewer (`cndcam-viewer`) |
| `CNDCAM_BUILD_RECTIFY` | Lens distortion correction and stereo rectification (`cndcam_rectify`) |
| `CNDCAM_BUILD_CALCDEPTH` | Stereo depth calculation (`cndcam_calcdepth`) |
| `CNDCAM_BUILD_PYTHON` | Python module (`cndcam`), in `build/python/` (Windows: beside `cndcam_depthcam.dll`). Skipped without the Python development files |
| `CNDCAM_SWISP_AUTO_INSTALL` | Jetson: install the Nexell SW ISP package at configure time when it is missing or another version (4.4) |
