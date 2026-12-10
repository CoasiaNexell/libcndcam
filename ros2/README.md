# cndcam_ros

English | [한국어](README_KO.md)

A ROS 2 package that publishes cndcam SDK cameras as standard ROS 2 topics. A USB (CND) hardware depth camera runs as one node; a GMSL (CNS) stereo camera runs as two Composable Nodes in one container. Both families publish under the same topic names, so an application does not need to know which camera family is running.

## Supported Devices

| Family | Model | Connection | Where depth is computed | Nodes |
| --- | --- | --- | --- | --- |
| CND | `cnd100`, `cnd110` | USB | Camera chip | `usb_camera_node` |
| CNS | `cns100`, `cns101` | GMSL (Jetson) | Host (rectification + SGBM or NSDNet) | `gmsl_capture_isp_node` + `stereo_depth_node` |

## Requirements

- ROS 2: Humble on JetPack 6.x (Ubuntu 22.04), Jazzy on JetPack 7.x (Ubuntu 24.04). Replace `<distro>` in the examples below with `humble` or `jazzy`.
- The cndcam SDK and the OpenCV build it links (4.10). The SDK installs to `/usr/local` by default. If it is installed elsewhere, see [Custom SDK Installation Path](#custom-sdk-installation-path).
- For the NSDNet backend on GMSL: the NSDNet engine files (`nsdnet_*.engine`) in `resource/models` of a libcndcam checkout. `resource/models` is the link that the SDK's Linux build makes to `resource/models_jetpack6.2.1` or `resource/models_jetpack7.2.2` for the board's JetPack. They must be the same version as the installed SDK. The SDK installation does not include them.
  - An engine file is tied to the TensorRT version it was built with. Use engines built for the board's TensorRT version (10 on JetPack 6.x, 11 on JetPack 7.x). An engine built with another version does not load.
  - Engines for JetPack 7.x (TensorRT 11) have not been verified yet.

## Build

```bash
source /opt/ros/<distro>/setup.bash   # humble or jazzy
cd <workspace>            # put this package under <workspace>/src
colcon build --packages-select cndcam_ros
source install/setup.bash
```

### Custom SDK Installation Path

For example, the SDK installed in `$HOME/libcndcam/install`. `<prefix>` below is that path (the directory with `bin`, `include` and `lib`).

**Build.** `CMakeLists.txt` finds the SDK with `find_package(cndcam_depthcam CONFIG)` and the like, and these packages are in `<prefix>/lib/cmake/cndcam_*`. Pass `<prefix>` in `CMAKE_PREFIX_PATH`; there is no need to give `cndcam_*_DIR` for each package. If there is also an SDK in `/usr/local`, `CMAKE_PREFIX_PATH` takes precedence.

```bash
source /opt/ros/<distro>/setup.bash   # humble or jazzy
cd <workspace>
colcon build --packages-select cndcam_ros --cmake-args -DCMAKE_PREFIX_PATH=$HOME/libcndcam/install
source install/setup.bash
```

Check which SDK was found with `cndcam_depthcam_DIR` in `build/cndcam_ros/CMakeCache.txt`. For a workspace already built against `/usr/local`, add `--cmake-clean-cache`. OpenCV 4.10 is still found in `/usr/local`.

**Run.** The installed nodes (`install/cndcam_ros/lib/...`) carry no RUNPATH to the SDK. The SDK libraries find each other through `$ORIGIN/../lib`, but the first SDK library a node opens is looked up in the dynamic linker's default search path. Set `LD_LIBRARY_PATH` before running.

```bash
export LD_LIBRARY_PATH=$HOME/libcndcam/install/lib:$LD_LIBRARY_PATH
ros2 launch cndcam_ros camera.launch.py camera_type:=usb
```

Without it, another SDK in `/usr/local` is loaded silently if there is one, and otherwise startup fails because `libcndcam_depthcam.so` is not found. Check the SDK actually loaded with `ldd install/cndcam_ros/lib/libusb_camera_node_component.so | grep cndcam`.

**Permanent setting.** To avoid setting it every time, use one of the following.

- Put the `export LD_LIBRARY_PATH=...` line above in `~/.bashrc`.
- Build the SDK path into the nodes. Built this way, they use that SDK without `LD_LIBRARY_PATH`. If the SDK moves, build again.

  ```bash
  colcon build --packages-select cndcam_ros --cmake-args \
    -DCMAKE_PREFIX_PATH=$HOME/libcndcam/install -DCMAKE_INSTALL_RPATH=$HOME/libcndcam/install/lib
  ```

- Register it system-wide. This needs `sudo`. If a library of the same name is in `/usr/local/lib`, it is unclear which one is used, so use this only when the SDK is in one place.

  ```bash
  echo "$HOME/libcndcam/install/lib" | sudo tee /etc/ld.so.conf.d/cndcam.conf
  sudo ldconfig
  ```

## Quick Start

```bash
# USB camera
ros2 launch cndcam_ros camera.launch.py camera_type:=usb

# GMSL camera (NSDNet depth)
ros2 launch cndcam_ros camera.launch.py camera_type:=gmsl model_dir:=<libcndcam>/resource/models

# GMSL camera with both eyes given explicitly
ros2 launch cndcam_ros camera.launch.py camera_type:=gmsl model_dir:=<libcndcam>/resource/models \
  left_serial:=101 right_serial:=100
```

The USB node is also registered as a component (`cndcam_ros::UsbCameraNode`) and can be loaded into your own container.

Each node also has a standalone executable. `--help` prints the topics and parameters without opening the camera.

```bash
ros2 run cndcam_ros usb_camera_node --help
ros2 run cndcam_ros gmsl_capture_isp_node --help
ros2 run cndcam_ros stereo_depth_node --help
```

## Launch Arguments

`camera.launch.py` reads `config/common.yaml` first, then `config/usb.yaml` or `config/gmsl.yaml`, then `params_file` (when given), and applies the values below last.

The config files are read from the installed share directory (`install/cndcam_ros/share/cndcam_ros/config`). After editing `config/` in the source, install again with `colcon build` for the change to take effect. To avoid rebuilding, pass a copy of the YAML with `params_file:=<path>`, or use the `width:=`/`height:=`/`fps:=` arguments.

| Argument | Default | Description |
| --- | --- | --- |
| `camera_type` | `usb` | `usb` or `gmsl` |
| `camera_name` | `camera` | Namespace of every topic (`/<camera_name>/...`) and the frame_id prefix (`<camera_name>_left_optical_frame`, ...) |
| `model_dir` | `""` | GMSL: NSDNet engine folder. Required with the default backend `nsdnet` |
| `engine_table` | installed `config/nsdnet_engines.yaml` | GMSL: NSDNet engine table file. The table is described in that file |
| `left_serial`, `right_serial` | `""` | GMSL: the `/dev/video` numbers of the two eyes. See Parameters |
| `gpu_rectify` | `true` | GMSL: rectify on the GPU and hand the rectified pair to the depth engine in device memory |
| `use_ipc` | `true` | GMSL: intra-process communication between the two nodes in the same container |
| `width`, `height`, `fps` | `""` | Capture size/fps. Empty keeps the YAML value (`0` in the YAML = device/model default) |
| `params_file` | `""` | Parameter YAML applied after common.yaml and usb.yaml/gmsl.yaml. No rebuild needed |

## Topics

Every topic is relative to `/<camera_name>` and uses `SensorDataQoS` (best effort).

| Topic | Type | USB | GMSL |
| --- | --- | --- | --- |
| `left/image_rect` | `sensor_msgs/Image` | `bgr8`, rectified by the camera | `bgr8`, rectified by `stereo_depth_node` |
| `left/camera_info` | `sensor_msgs/CameraInfo` | Rectified model: `K = P`, `D` empty, `R = I` | Module calibration (see below) |
| `depth/image_rect_raw` | `sensor_msgs/Image` | `16UC1` mm, aligned to `left/image_rect` | `16UC1` mm, aligned to `left/image_rect` |
| `depth/camera_info` | `sensor_msgs/CameraInfo` | Same as `left/camera_info` | Rectified model of the depth image |
| `depth/image_color` | `sensor_msgs/Image` | `bgr8` image of the depth in color | Same |
| `left/image_raw`, `right/image_raw` | `sensor_msgs/Image` | — | `bgr8`, after the ISP, before rectification |
| `right/camera_info` | `sensor_msgs/CameraInfo` | — | Right eye calibration |

- **frame_id.** `left/*` and `depth/*` use `<camera_name>_left_optical_frame`, `right/*` (GMSL) `<camera_name>_right_optical_frame`. No TF is published. Define the robot mounting up to this frame in your URDF.
- **Depth.** Published as computed (no post-processing filter; use the SDK's `cndcam_depthfilter` on the subscriber side if needed), with only measurement failures as `0` (no value, REP-118). The unit is millimeters. A camera that reports another depth scale leaves a warning.
- **`depth/image_color`.** A JET colormap. The color range is fixed by the calibration baseline (below 40 mm 0.07–0.94 m, otherwise 0.19–2.83 m). Near is blue, far is red, no value is black. For viewing only; `publish_depth_color:=false` removes it.
- **GMSL `camera_info`.** Follows the `stereo_image_proc` convention. One message per eye describes both that eye's `image_raw` and `image_rect`.
  - `width`, `height`, `K` and `D` are those of the image before rectification.
  - `R` is the rectification rotation and `P` the projection after rectification.
  - The right eye's `P[3]` is `-fx' * baseline`.
  - The four messages of one frame share the same `header.stamp`.
- **Topics with no subscriber** cost almost nothing. Subscribe only to what you need.

## Parameters

The defaults are the code defaults. When started with `camera.launch.py`, `config/*.yaml` overrides some of them (marked below).

**Common to the nodes that have the parameter**

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `camera_name` | string | `"camera"` | frame_id prefix. Set by the launch argument of the same name |
| `publish_depth_color` | bool | `true` | `false`: `depth/image_color` is not advertised. The color range is fixed by the baseline (see Topics) |

**`usb_camera_node`**

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `camera_model` | string | `"cnd110"` | `"cnd100"` or `"cnd110"` |
| `serial` | string | `""` | Selects a camera by serial when several are connected |
| `width`, `height`, `fps` | int | `0` | `0` = device default |

**`gmsl_capture_isp_node`**

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `camera_model` | string | `"cns100"` | `"cns100"` or `"cns101"` |
| `left_serial`, `right_serial` | string | `""` | `/dev/video` number (`"101"`; `"/dev/video101"` is accepted too). With both empty, the module defaults are used (left `101`, right `100`). Otherwise give both, as different devices; anything else is refused at startup. The node logs the eyes and sensor mode it opened, for example `eyes: left /dev/video100 (left_serial), right /dev/video101 (right_serial); sensor mode 3, 1920x1080` |
| `module_profile` | string | `""` | SW ISP module profile. `""` = the installed default |
| `width`, `height`, `fps` | int | `0` | `0` = model default (1920x1080). The SDK picks the sensor mode from these values. A size in no mode fails startup, and the available modes are logged |

**`stereo_depth_node`**

| Name | Type | Default | Description |
| --- | --- | --- | --- |
| `depth_backend` | string | `"sgbm"` (`gmsl.yaml`: `"nsdnet"`) | `"sgbm"` or `"nsdnet"` |
| `model_dir` | string | `""` | NSDNet engine folder. The engine is chosen by baseline and rectified output size |
| `engine_table` | string | installed `config/nsdnet_engines.yaml` | Engine table for automatic selection (baseline groups, tolerance, engine file per size). Not read when `model_path` is given |
| `model_path` | string | `""` | NSDNet engine file. Takes precedence over `model_dir` |
| `min_disparity`, `num_disparities` | int | `0`, `128` | SGBM search range |
| `gpu_rectify` | bool | `true` | Applies with the NSDNet backend on an SDK with CUDA support. Otherwise rectification runs on the CPU. The startup log says which (`rectify: GPU ...` / `rectify: CPU`) |

## Middleware and Remote Reception

This package works with any RMW (`RMW_IMPLEMENTATION`). Use the same RMW in the shell that starts the camera and in the shells of all subscribers. The RMW affects only subscribers in other processes; the two GMSL nodes exchange data within one process.

**Same host**

- **Fast DDS (default):** nothing to set. Shared memory is used between processes.
- **Cyclone DDS + iceoryx shared memory:** start RouDi first with a pool large enough for one image (a 1920x1080 `bgr8` image is about 6.2 MB). Then enable shared memory in every process.

  ```bash
  cat > roudi.toml <<'EOF'
  [general]
  version = 1
  [[segment]]
  [[segment.mempool]]
  size = 16384
  count = 1000
  [[segment.mempool]]
  size = 1048576
  count = 50
  [[segment.mempool]]
  size = 8388608
  count = 16
  EOF
  iox-roudi -c roudi.toml &

  cat > cyclone_shm.xml <<'EOF'
  <CycloneDDS xmlns="https://cdds.io/config">
    <Domain id="any">
      <SharedMemory><Enable>true</Enable></SharedMemory>
    </Domain>
  </CycloneDDS>
  EOF
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
  export CYCLONEDDS_URI=file://$PWD/cyclone_shm.xml
  ```

- **Zenoh:** start the router before any node: `ros2 run rmw_zenoh_cpp rmw_zenohd`. Use `RMW_IMPLEMENTATION=rmw_zenoh_cpp` everywhere.

**Another machine, no multicast**

- **Zenoh (recommended for images):** start the router on the camera host. On the remote machine, set:

  ```bash
  export RMW_IMPLEMENTATION=rmw_zenoh_cpp
  export ZENOH_CONFIG_OVERRIDE='mode="client";connect/endpoints=["tcp/<camera-host>:7447"]'
  ```

  The remote side must run in `client` mode. In the default peer mode it receives nothing.
- **Fast DDS:** on the remote machine only, write a file that names the camera host as an initial peer and point `FASTRTPS_DEFAULT_PROFILES_FILE` at it. This sends large best-effort images over UDP, so many frames can be dropped.

  ```xml
  <profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <participant profile_name="peer_camera" is_default_profile="true">
      <rtps><builtin><initialPeersList>
        <locator><udpv4><address><camera-host-ip></address></udpv4></locator>
      </initialPeersList></builtin></rtps>
    </participant>
  </profiles>
  ```

## Viewing in rviz2

- Add an `Image` display on `/camera/left/image_rect`, or add a `DepthCloud` display.
  - Topic: `/camera/depth/image_rect_raw`
  - Color Image Topic: `/camera/left/image_rect`
  - Fixed Frame: `camera_left_optical_frame` (there is no TF, so use the image's frame_id)
- Raw `16UC1` depth looks black in an `Image` display. Use `/camera/depth/image_color` instead, with that topic's Reliability Policy set to `Best Effort`.

## Related Documents

- [DESIGN.md](DESIGN.md)
