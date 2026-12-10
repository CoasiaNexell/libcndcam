# cndcam_depthfilter

Depth post-processing filters that applications call themselves. The library's
producers (the CND chip, the host stereo engines) publish raw depth and, for host
stereo, raw disparity; nothing in the SDK filters them for you.

## Responsibilities

All filters work on disparity in pixels (`cv::Mat` `CV_32FC1`, 0 = invalid), where
stereo matching error is roughly the same at every distance, so one threshold in
pixels fits every depth.

- `toDisparity` / `toDepth`: Z16 depth <-> disparity with the frame's f * B
  (`DispScale::fromCalibration(intrinsics.fx, Frame::disparity_baseline_m)`)
- `edgePreserving`: anisotropic diffusion
- `holeFill`: short holes (up to 16 px by default) along rows then columns; a
  ramp between ends within 1 px, the farther side otherwise
- `TemporalFilter`: EMA with a reset on real change and short hole holding
  (one object per stream; alpha 0.4, reset 2 px, 1 frame by default)
- `decimate`, `threshold`, `subsample` + `applySubsampled`

`cndcam/disparity_filter_cuda.hpp` has the same functions on `cv::cuda::GpuMat`
(`cndcam::depthfilter::cuda`), checked against the host versions by
`test_disparity_filter_cuda`. A build without CUDA keeps the functions and
returns `NotSupported`.

## Typical use

```cpp
namespace df = cndcam::depthfilter;
const df::DispScale scale =
    df::DispScale::fromCalibration(frame.intrinsics.fx, frame.disparity_baseline_m);
cv::Mat z(frame.depth.height, frame.depth.width, CV_16UC1,
          const_cast<uint8_t*>(frame.depth.data), frame.depth.stride);
cv::Mat d;
df::toDisparity(z, frame.intrinsics.depth_scale, scale, d);
temporal.process(d);                 // df::TemporalFilter, kept per stream
cv::Mat filtered;
df::toDepth(d, scale, frame.intrinsics.depth_scale, filtered);
```

Every function returns a `cndcam::Status`; `InvalidParam` names the parameter that
is out of range.

## Related Documents

- [DESIGN.md](DESIGN.md)
