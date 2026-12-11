// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once

#include "cndcam/image_buffer.hpp"

#include <cstddef>

namespace cndcam {
namespace viewer {
namespace detail {

// Build and rasterize device frames using the same 3D stages as the host viewer.
// NSDNet uses 3D outlier and voxel filters on its Z16 depth points.
// Other Z16 sources support surface normals and lighting.
//
// Everything runs on the legacy default stream, like the rest of the viewer's
// device work. GL thread only.
struct CloudBuildSettings {
    float fx = 0.0f, fy = 0.0f, cx = 0.0f, cy = 0.0f;
    double depth_scale = 0.001;
    float min_m = 0.1f, max_m = 6.0f;
    bool stereo = false;     // Use the NSDNet point-cloud filters.
    int outlier_neighbors = 0;
    float outlier_radius_m = 0.06f;
    float voxel_leaf_m = 0.0f;
    int step = 2;   // Sampling interval in pixels, as kCloudDownsampleStep.
};

// Projection, orbit, and color settings used by the raster.
struct CloudView {
    bool surface_mesh = true;
    float surface_depth_edge_m = 0.05f;
    float foc_x = 600.0f, foc_y = 600.0f;
    float ccx = 320.0f, ccy = 240.0f;   // Pan included.
    bool optical = true;                // Unrotated: points are drawn as the camera saw them.
    float cos_pitch = 1.0f, sin_pitch = 0.0f;
    float cos_yaw = 1.0f, sin_yaw = 0.0f;
    float center_x = 0.0f, center_y = 0.0f, center_z = 1.5f;
    float dz_min = 0.3f, dz_range = 1.0f;
    bool diffuse = true;
    bool stereo = false;  // Use the NSDNet point-cloud raster.
    int color_mode = 0;                 // 0 the camera colour, 1 the depth gradient.
};

struct CudaCloud;
CudaCloud* createCudaCloud();
void destroyCudaCloud(CudaCloud* cloud);

// The cloud of a Z16 depth image and an optional BGR8 image of any
// size, sampled at the depth's resolution as the host path's INTER_LINEAR
// resize does. `count` is the number of points kept and `sum` their x, y, z
// totals, for the rotation pivot. No intrinsics leaves the cloud empty, as on
// the host path. Replaces the previous cloud.
bool buildCudaCloud(CudaCloud* cloud, const CudaImageBuffer& depth,
                    const CudaImageBuffer& color, const CloudBuildSettings& settings,
                    int* count, double sum[3]);

// The last built cloud, rasterised onto a width x height BGR8 canvas. `canvas`
// views memory the cloud owns and stays valid until the next call.
bool rasterCudaCloud(CudaCloud* cloud, const CloudView& view, int width, int height,
                     CudaImageBuffer* canvas);

// What the last raster drew under a canvas rectangle, row-major: the camera
// distance of the point (0 where there is none) and its x and y. The rectangle
// must lie inside the canvas. A few pixels, for the hover readout and the
// measurement pick -- the only values the host ever reads.
bool readCudaCloudPixels(const CudaCloud* cloud, int x, int y, int width, int height,
                         float* distance, float* px, float* py);

// Device memory the cloud holds: its points and the raster planes.
std::size_t cudaCloudBytes(const CudaCloud* cloud, int* count);

} // namespace detail
} // namespace viewer
} // namespace cndcam
