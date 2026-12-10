# cndcam_core

Shared types and validation utilities used across the entire CNDCAM SDK.

## Responsibilities

- `Frame`, `StereoFrame`, `ImageBuffer`, `CudaImageBuffer`, `Intrinsics`
- per-camera stereo timestamps and sequence metadata (`StereoCaptureMeta`)
- `OpenParams`, `StereoOpenParams`, `DeviceModel`
- `depth_metrics`-based validation helpers
- `CNDCAM_API` used at the public ABI boundary
- `Status` / `Result<T>` / `StatusCode` (`status.hpp`): the error type shared by every module
- logging (`logging.hpp`): `CNDCAM_LOG_*`, `setLogCallback()`, `setLogLevel()`; thread-safe

## Characteristics

- header-only
- no OpenCV, ROS, or CUDA header dependency
- `isp_config.hpp` aliases Nexell SW ISP public configuration types; those headers are required, but using the configuration types alone does not require the SW ISP runtime
- CUDA buffers are exposed only as backend-neutral non-owning views; core has no CUDA header dependency
- the lowest-level foundation module referenced by upper-layer components

## When To Use It

- when SDK modules need to share a common data contract
- when cameras, viewers, and tools must exchange the same `Frame` type
- when reusing depth plausibility / validation metrics

## Related Documents

- [DESIGN.md](DESIGN.md)
- [PROFILES.md](PROFILES.md)
