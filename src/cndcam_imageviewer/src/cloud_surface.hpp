// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <cmath>

#if defined(__CUDACC__)
#define CNDCAM_SURFACE_HD __host__ __device__
#else
#define CNDCAM_SURFACE_HD
#endif
namespace cndcam { namespace viewer { namespace detail {
// Camera position, projected position/view depth, and already shaded RGB.
struct SurfaceVertex {
    float x = 0, y = 0, z = 0, u = 0, v = 0, vz = 0;
    float r = 0, g = 0, b = 0;
};
CNDCAM_SURFACE_HD inline bool continuousSurface(const SurfaceVertex& a,
        const SurfaceVertex& b, const SurfaceVertex& c, float edge) {
    // Never join a foreground surface to a background across a depth edge.
    return a.vz > 0.01f && b.vz > 0.01f && c.vz > 0.01f &&
        fmaxf(a.z, fmaxf(b.z, c.z)) - fminf(a.z, fminf(b.z, c.z)) <= edge;
}
CNDCAM_SURFACE_HD inline bool surfaceWeights(const SurfaceVertex& a,
        const SurfaceVertex& b, const SurfaceVertex& c, float u, float v,
        float& wa, float& wb, float& wc, float& vz) {
    const float det = (b.v-c.v)*(a.u-c.u) + (c.u-b.u)*(a.v-c.v);
    if (fabsf(det) < 1e-6f) return false;
    wa = ((b.v-c.v)*(u-c.u) + (c.u-b.u)*(v-c.v)) / det;
    wb = ((c.v-a.v)*(u-c.u) + (a.u-c.u)*(v-c.v)) / det;
    wc = 1.0f - wa - wb;
    if (wa < -1e-5f || wb < -1e-5f || wc < -1e-5f) return false;
    // Perspective correction keeps depth, texture, and measurement picks consistent.
    wa = fmaxf(wa, 0.0f) / a.vz;
    wb = fmaxf(wb, 0.0f) / b.vz;
    wc = fmaxf(wc, 0.0f) / c.vz;
    vz = 1.0f / (wa + wb + wc);
    wa *= vz; wb *= vz; wc *= vz;
    return true;
}
// Two consistently wound triangles per original 2x2 sample cell.
CNDCAM_SURFACE_HD inline bool surfaceIndices(const int* grid, int cols, int rows,
        int triangle, int& a, int& b, int& c) {
    const int cell = triangle / 2, x = cell % (cols-1), y = cell / (cols-1);
    if (y >= rows-1) return false;
    a = grid[y*cols+x]; c = grid[(y+1)*cols+x+1];
    b = (triangle & 1) ? grid[(y+1)*cols+x] : grid[y*cols+x+1];
    return a >= 0 && b >= 0 && c >= 0 && a != 0x7f7f7f7f && b != 0x7f7f7f7f && c != 0x7f7f7f7f;
}
}}}
#undef CNDCAM_SURFACE_HD
