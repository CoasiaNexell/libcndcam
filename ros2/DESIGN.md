# cndcam_ros

English | [한국어](DESIGN_KO.md)

`cndcam_ros` is a ROS 2 package that publishes cndcam SDK cameras as standard ROS 2 topics. How to use it (installation, launch arguments, parameters, topics, middleware) is in [README.md](README.md). This document covers the structure of the package and why it is divided that way.

## 1. Scope

- Opens SDK cameras and publishes their frames as ROS 2 messages (images, depth, `camera_info`).
- For GMSL cameras, chains capture, rectification and depth computation through the SDK modules into one pipeline.
- Uses the module's own calibration as the only source of `camera_info`.

This package is an independent ROS 2 package that uses only the SDK's public API. It links the SDK installed in `/usr/local` and is not part of the SDK build. The roles of the SDK modules are in the documents below.

| Role | SDK module | Document |
| --- | --- | --- |
| Opening the camera, capture, ISP | `cndcam_depthcam` | [DESIGN](../src/cndcam_depthcam/DESIGN.md) |
| Rectification | `cndcam_rectify` | [DESIGN](../src/cndcam_rectify/DESIGN.md) |
| Depth computation (SGBM, NSDNet) | `cndcam_calcdepth` | [DESIGN](../src/cndcam_calcdepth/DESIGN.md) |
| Reading the module calibration | `cndcam_calibstore` | [README](../src/cndcam_calibstore/README.md) |

## 2. Node Layout

The two camera families compute depth in different places, so their node layouts differ.

```mermaid
flowchart TB
    subgraph USB["USB (CND): one node"]
        CND[("CND100 / CND110<br/>the camera computes depth")] --> UCN["usb_camera_node"]
        UCN --> UOUT["color, depth, camera_info"]
    end
    subgraph GMSL["GMSL (CNS): two nodes in one process (container)"]
        CNS[("CNS100 / CNS101<br/>the host runs ISP, rectification, depth")] --> N1["gmsl_capture_isp_node<br/>capture + ISP"]
        N1 --> N1OUT["left/right raw images, camera_info"]
        N1OUT --> N2["stereo_depth_node<br/>rectification + depth"]
        N2 --> N2OUT["rectified image, depth, depth camera_info"]
    end
```

- **USB**: the camera delivers the result with rectification and depth already done. One node receives and publishes it.
- **GMSL**: split into two nodes. The SDK puts raw capture and depth computation in different modules, and that boundary is used as the node boundary.
  - The capture node owns the camera and reads the calibration. It publishes the raw left/right images and `camera_info`.
  - The depth node does not touch the hardware. It receives both the images and the calibration from the capture node's topics. So another source can replace the capture node, or the raw images can be used without the depth node.
- **Common interface**: both families publish the common topics under the same names in the same namespace, so the application does not need to know the family.
  - The topic names follow the conventions of the standard ROS processing packages (`image_proc`, `stereo_image_proc`, `depth_image_proc`).
  - The namespace and the frame_id prefix come from the same `camera_name`.

## 3. Data Flow

**USB**

1. Receives color, depth and the camera model from the camera at once.
2. Turns depth's "not measurable" value into REP-118's "no value" (0).
3. Publishes color, depth, the colored depth for viewing, and `camera_info`.

**GMSL**

1. The capture node receives the left and right frames and publishes the two raw images and the two `camera_info` with the same timestamp.
2. The depth node pairs the left and right of the same timestamp.
3. Rectifies the pair and publishes the rectified image.
4. Computes depth from the rectified pair.
5. Publishes the computed depth as is (only measurement failures as 0) as depth, the colored depth for viewing, and the depth `camera_info`.

The SDK picks the sensor mode (resolution) from the requested width/height/fps. The capture node reads the mode actually opened, looks up that mode's calibration, and logs the opened mode at startup. So calibrations do not get mixed up even when two modes give the same size.

**Common**

- **Topics with no subscriber.** No message is built. USB skips receiving frames altogether when there is no subscriber at all. GMSL capture runs from open on inside the SDK, so then only the message work is skipped.
- **One camera model.** The rectified image, depth, and the rectified projection of `left/camera_info` come from the same calibration, so the three outputs describe the same camera model.
- **Colored depth for viewing.** Made from the published depth with the same color rule as cndcam-viewer, so it always matches the depth topic in values and header. The color range is not configurable; it is set by the calibration baseline (20 mm family near, 60 mm family far). It goes by the measured baseline, not the model name.
- **Calibration check.** Both GMSL nodes apply the same check to the calibration.
  - **Refused**: only a calibration that is missing or cannot be used. The module EEPROM cannot be read or has no calibration for the opened mode, the calibration does not come from the module EEPROM, an image size of 0, a non-finite value, a focal length that is not positive, an unsupported distortion model or the wrong number of coefficients, left and right of different size or distortion model, or no baseline (the right `P[3]` not negative).
  - **Warned once, then run**: values that only look wrong. `R` not a rotation (determinant more than 1e-3 from 1), the principal point outside the image, `K[8]` or `P[10]` not 1, different left and right focal lengths, a left `P[3]` that is not 0, a baseline outside 0.001–1 m, or a baseline that differs from the right `P[3]` by more than 1 %. The log line ends in `-- continuing`.
  - The capture node does not start on a refused calibration. The depth node keeps depth and rectification off with a throttled `ERROR` and publishes no depth until a usable `camera_info` arrives.

## 4. Processes, Threads and Memory Paths

### 4.1 Processes and IPC

The two GMSL nodes are loaded into one component container (one process) and connected with ROS 2 intra-process communication. The image buffers the capture node publishes reach the depth node without a copy. This avoids serializing two images of several MB each frame.

When another process (rviz2 and so on) subscribes to the same images, the middleware (RMW) serializes them separately for it. Delivery within the container does not go through the RMW. So turning on the RMW's shared-memory transport has no effect between the two nodes, only on external subscribers.

### 4.2 GPU Path

Inside the depth node, the rectified pair stays in GPU memory and is handed to the depth engine. This path is used when the SDK supports CUDA rectification and the depth backend takes GPU input (NSDNet). Otherwise rectification runs on the CPU.

Only the results to publish are downloaded to the host: depth every frame, the rectified image only when it has a subscriber.

The capture node → depth node leg is in host memory, because the standard messages of ROS 2 Humble cannot pass a GPU buffer between nodes. So the depth node uploads the left and right images to the GPU every frame.

### 4.3 Threads

The GMSL container is a single-threaded container. The callbacks of the two nodes run in turn on one thread, and the two nodes exchange data only through messages, so no locks are needed. The SDK's capture and ISP run on threads inside the SDK.

It stays single-threaded because the throughput limit is the depth node's time per frame, so running in parallel does not make it faster. It can make it slower, with the ISP and the depth engine sharing the GPU at the same time.

## 5. Time Base

- **Conversion.** SDK frame times are on the monotonic clock, and the ROS `header.stamp` is on the node clock. Each frame, "how long ago the frame was" is computed on the same monotonic clock and subtracted from the current node time. No offset between the two clocks is measured once and reused, so the error does not build up over long runs.
- **GMSL reference time.** The sensor hardware time differs from the host monotonic clock, so the average of the times each eye's buffer reached the host is used.
- **Messages of one frame.** The left and right images and `camera_info` of one frame share the same timestamp. The depth node's outputs keep the timestamp of the input pair.

## 6. Depth Engine Selection Policy

- **Backend.** GMSL depth is computed with SGBM or NSDNet. How the backends behave is in the `cndcam_calcdepth` documents.
- **NSDNet engine file.** The user gives the file directly, or gives an engine folder and lets it be chosen automatically.
- **Automatic selection rule.** The same as cndcam-viewer.
  - The baseline group closest to the calibration baseline. None when it is too far.
  - The engine that exactly matches the rectified output size.
  - When no engine matches or the file is missing, depth is turned off with an `ERROR`. No engine of a nearby size is used instead.
- **Engine table.** The baseline groups, the group tolerance and the engine file per size are in the package's config file (`config/nsdnet_engines.yaml`), which can be replaced by another file. The SDK installation has no viewer config, so the package keeps a file of the same structure of its own. When an engine is added or renamed, change it together with the viewer's. With an engine file given directly, the table is not read.
- **Table errors.** When the table file is missing or malformed, depth is turned off with the reason as an `ERROR`, as when no engine is found.

## 7. Extension Considerations

- **New camera source.** The depth node takes only standard messages (left/right raw images + `camera_info` in the `stereo_image_proc` form). The depth node works as is with any source that publishes the same form.
- **Throughput.** To raise GMSL throughput, reduce the depth node's time per frame.

## 8. Files

```
ros2/
├── include/, src/   # the three nodes, standalone entry points, code shared by the nodes
├── launch/          # launch file that picks USB/GMSL by camera_type
└── config/          # common + per-family default parameters
```

Each node comes in two forms: a plugin to load into a component container and a standalone executable. The launch file starts the USB node as a standalone executable and the two GMSL nodes in a container. The standalone executables' `--help` does not open the camera.

## 9. Summary

`cndcam_ros` connects a USB camera to ROS 2 as one node, and a GMSL camera as a capture node and a depth node in one process. Every output comes from the module's own calibration. Without a usable one the node does not start; values that only look wrong are warned about once.
