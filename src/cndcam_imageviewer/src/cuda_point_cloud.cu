// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cuda_point_cloud.hpp"
#include "cloud_surface.hpp"

#include <cuda_runtime.h>

#include <cmath>
#include <cstdint>
#include <utility>

namespace cndcam {
namespace viewer {
namespace detail {

namespace {

// Device memory that only grows, so a decimation switched on and off or a
// smaller mode does not reallocate every frame.
struct Buffer {
    void* data = nullptr;
    std::size_t capacity = 0;

    bool ensure(std::size_t bytes) {
        if (data && bytes <= capacity) return true;
        release();
        if (cudaMalloc(&data, bytes) != cudaSuccess) {
            data = nullptr;
            return false;
        }
        capacity = bytes;
        return true;
    }
    void release() {
        if (data) cudaFree(data);
        *this = Buffer{};
    }
    template <class T> T* as() const { return static_cast<T*>(data); }
};

// One sample of the depth grid. Slots stay in sampling order, valid or not,
// so the raster visits points in the order the host loop pushes them -- which
// is what settles two points at the same depth the same way.
struct CloudPoint {
    float x, y, z;
    float nx, ny, nz;
    uchar4 rgb;   // r, g, b, and w = 1 for a point, 0 for an empty slot.
    uchar3 depth_rgb;
};

// Where a point landed in the last raster: its canvas index (-1 when it fell
// off) and its depth-test key. Kept so the second pass compares the same bits
// the first pass wrote, rather than recomputing them.
struct Projection {
    int index;
    unsigned long long key;
};

constexpr float kEdgeThr = 0.05f;   // As buildCloudInto(): over 5 cm marks a depth edge.

__device__ float depthAt(const uint8_t* depth, std::size_t pitch, int width, int height,
                         int u, int v, double scale, float min_m, float max_m) {
    if (u < 0 || u >= width || v < 0 || v >= height) return 0.0f;
    const uint16_t raw = reinterpret_cast<const uint16_t*>(depth + v * pitch)[u];
    if (raw == 0) return 0.0f;
    const float z = static_cast<float>(raw * scale);
    if (z < min_m || z > max_m) return 0.0f;
    return z;
}

// The colour at depth pixel (u, v) of an image resized to the depth's size
// with INTER_LINEAR: the same source coordinate and edge clamping.
__device__ uchar3 sampleBgr(const uint8_t* color, std::size_t pitch, int cw, int ch,
                            float scale_x, float scale_y, int u, int v) {
    float sx = (u + 0.5f) * scale_x - 0.5f;
    float sy = (v + 0.5f) * scale_y - 0.5f;
    int x0 = static_cast<int>(floorf(sx));
    int y0 = static_cast<int>(floorf(sy));
    float ax = sx - x0, ay = sy - y0;
    if (x0 < 0) { x0 = 0; ax = 0.0f; }
    if (y0 < 0) { y0 = 0; ay = 0.0f; }
    if (x0 >= cw - 1) { x0 = cw - 1; ax = 0.0f; }
    if (y0 >= ch - 1) { y0 = ch - 1; ay = 0.0f; }
    const int x1 = x0 + 1 < cw ? x0 + 1 : x0;
    const int y1 = y0 + 1 < ch ? y0 + 1 : y0;
    const uint8_t* r0 = color + y0 * pitch;
    const uint8_t* r1 = color + y1 * pitch;
    float out[3];
    for (int c = 0; c < 3; ++c) {
        const float top = r0[x0 * 3 + c] * (1.0f - ax) + r0[x1 * 3 + c] * ax;
        const float bottom = r1[x0 * 3 + c] * (1.0f - ax) + r1[x1 * 3 + c] * ax;
        out[c] = top * (1.0f - ay) + bottom * ay + 0.5f;
    }
    return make_uchar3(static_cast<unsigned char>(out[0]), static_cast<unsigned char>(out[1]),
                       static_cast<unsigned char>(out[2]));
}

// buildCloudInto()'s loop body, one thread per sample.
__global__ void buildCloud(const uint8_t* depth, std::size_t depth_pitch, int width, int height,
                           const uint8_t* color, std::size_t color_pitch, int cw, int ch,
                           CloudBuildSettings s, int samples_x, int samples_y,
                           CloudPoint* points) {
    const int su = blockIdx.x * blockDim.x + threadIdx.x;
    const int sv = blockIdx.y * blockDim.y + threadIdx.y;
    if (su >= samples_x || sv >= samples_y) return;
    CloudPoint& out = points[sv * samples_x + su];
    out.rgb.w = 0;

    const bool stereo = s.stereo;
    const int step = s.step;
    const int u = su * step, v = sv * step;
    auto at = [&](int uu, int vv) {
        return depthAt(depth, depth_pitch, width, height, uu, vv, s.depth_scale, s.min_m, s.max_m);
    };
    const float z = at(u, v);
    if (z == 0.0f) return;
    const float inv_fx = 1.0f / s.fx;
    const float inv_fy = 1.0f / s.fy;
    const float x = (u - s.cx) * z * inv_fx;
    const float y = (v - s.cy) * z * inv_fy;

    unsigned char r = 200, g = 200, b = 200;
    if (color) {
        const uchar3 bgr = sampleBgr(color, color_pitch, cw, ch,
                                     static_cast<float>(cw) / width,
                                     static_cast<float>(ch) / height, u, v);
        r = bgr.z; g = bgr.y; b = bgr.x;
        // The registered depth path treats black as missing colour.
        // Black is a valid texture sample for NSDNet.
        if (!stereo && r == 0 && g == 0 && b == 0) return;
    }

    // Both paths read Z16. Only the legacy raster needs surface normals for
    // lighting. NSDNet shades its texture or depth colour by distance.
    float nx = 0, ny = 0, nz = 0;
    if (!stereo) {
        const float zl = at(u - step, v), zr = at(u + step, v);
        const float zu = at(u, v - step), zd = at(u, v + step);
        if (zl > 0 && zr > 0 && zu > 0 && zd > 0 &&
            fabsf(zr - zl) < kEdgeThr && fabsf(zd - zu) < kEdgeThr) {
            const float t1x = ((u + step) - s.cx) * zr * inv_fx - ((u - step) - s.cx) * zl * inv_fx;
            const float t1y = (v - s.cy) * zr * inv_fy - (v - s.cy) * zl * inv_fy;
            const float t1z = zr - zl;
            const float t2x = (u - s.cx) * zd * inv_fx - (u - s.cx) * zu * inv_fx;
            const float t2y = ((v + step) - s.cy) * zd * inv_fy - ((v - step) - s.cy) * zu * inv_fy;
            const float t2z = zd - zu;
            nx = t2y * t1z - t2z * t1y;
            ny = t2z * t1x - t2x * t1z;
            nz = t2x * t1y - t2y * t1x;
            const float len = sqrtf(nx * nx + ny * ny + nz * nz);
            if (len > 1e-6f) {
                const float inv = 1.0f / len;
                nx *= inv; ny *= inv; nz *= inv;
                if (nx * x + ny * y + nz * z > 0.0f) { nx = -nx; ny = -ny; nz = -nz; }
            } else {
                nx = ny = nz = 0.0f;
            }
        }
    }

    out.x = x; out.y = y; out.z = z;
    out.nx = nx; out.ny = ny; out.nz = nz;
    out.rgb = make_uchar4(r, g, b, 1);
    if (stereo) {
        const float t = fminf(fmaxf((z - s.min_m) / (s.max_m - s.min_m), 0.0f), 1.0f) * 4;
        out.depth_rgb = make_uchar3(
            static_cast<uint8_t>(roundf(255 * fminf(fmaxf(t - 2, 0), 1))),
            static_cast<uint8_t>(roundf(255 * fminf(fmaxf(fminf(t, 4 - t), 0), 1))),
            static_cast<uint8_t>(roundf(255 * fminf(fmaxf(2 - t, 0), 1))));
    }
}

using CellKey = unsigned long long;
constexpr CellKey kEmptyCell = ~CellKey{0};

// Open-addressed spatial grid. Each cell owns a linked list of sample indices.
__device__ int cellAxis(float value, float inverse) {
    return static_cast<int>(fmin(fmax(floor(static_cast<double>(value) * inverse),
                                     -1048576.0), 1048575.0));
}
__device__ unsigned int encodeAxis(int value) {
    return static_cast<unsigned int>(max(-1048576, min(1048575, value)) + 1048576);
}
__device__ CellKey cellKey(int x, int y, int z) {
    return encodeAxis(x) | (static_cast<CellKey>(encodeAxis(y)) << 21) |
           (static_cast<CellKey>(encodeAxis(z)) << 42);
}
__device__ unsigned int cellSlot(CellKey key, unsigned int mask) {
    key = (key ^ (key >> 30)) * 0xBF58476D1CE4E5B9ULL;
    key = (key ^ (key >> 27)) * 0x94D049BB133111EBULL;
    return static_cast<unsigned int>(key ^ (key >> 31)) & mask;
}

__global__ void indexCloud(const CloudPoint* points, int n, float inverse,
                           CellKey* keys, int* heads, int* next, unsigned int mask) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n || !points[i].rgb.w) return;
    const CloudPoint p = points[i];
    const CellKey key = cellKey(cellAxis(p.x, inverse), cellAxis(p.y, inverse),
                                cellAxis(p.z, inverse));
    unsigned int slot = cellSlot(key, mask);
    for (;;) {
        const CellKey old = atomicCAS(keys + slot, kEmptyCell, key);
        if (old == kEmptyCell || old == key) break;
        slot = (slot + 1) & mask;
    }
    next[i] = atomicExch(heads + slot, i);
}

__global__ void findOutliers(const CloudPoint* points, int n, CloudBuildSettings s,
                             const CellKey* keys, const int* heads, const int* next,
                             unsigned int mask, uint8_t* keep) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    keep[i] = 0;
    const CloudPoint p = points[i];
    if (!p.rgb.w) return;
    const float inverse = 1.0f / s.outlier_radius_m;
    const float radius2 = s.outlier_radius_m * s.outlier_radius_m;
    const int x = cellAxis(p.x, inverse), y = cellAxis(p.y, inverse), z = cellAxis(p.z, inverse);
    const int offsets[3] = {0, -1, 1};
    int found = 0;
    for (int dz : offsets) for (int dy : offsets) for (int dx : offsets) {
        if (x + dx < -1048576 || x + dx > 1048575 ||
            y + dy < -1048576 || y + dy > 1048575 ||
            z + dz < -1048576 || z + dz > 1048575) continue;
        const CellKey key = cellKey(x + dx, y + dy, z + dz);
        unsigned int slot = cellSlot(key, mask);
        while (keys[slot] != kEmptyCell && keys[slot] != key) slot = (slot + 1) & mask;
        if (keys[slot] == kEmptyCell) continue;
        for (int j = heads[slot]; j >= 0; j = next[j]) {
            if (j == i) continue;
            const float ax = points[j].x - p.x, ay = points[j].y - p.y, az = points[j].z - p.z;
            if (ax * ax + ay * ay + az * az <= radius2 && ++found >= s.outlier_neighbors) {
                keep[i] = 1;
                return;
            }
        }
    }
}

__global__ void applyOutliers(CloudPoint* points, int n, const uint8_t* keep) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i < n) points[i].rgb.w = keep[i];
}

// Points in each voxel are disjoint. Keep the centroid and mean texture RGB
// in the earliest slot, preserving the raster's tie-break by sample order.
__global__ void voxelCentroids(CloudPoint* points, const int* heads, const int* next,
                               unsigned int slots) {
    const unsigned int slot = blockIdx.x * blockDim.x + threadIdx.x;
    if (slot >= slots || heads[slot] < 0) return;
    int first = heads[slot], count = 0;
    double x = 0, y = 0, z = 0, r = 0, g = 0, b = 0;
    unsigned int dr = 0, dg = 0, db = 0;
    for (int i = first; i >= 0; i = next[i]) {
        CloudPoint& p = points[i];
        x += p.x; y += p.y; z += p.z;
        r += p.rgb.x; g += p.rgb.y; b += p.rgb.z;
        dr += p.depth_rgb.x; dg += p.depth_rgb.y; db += p.depth_rgb.z;
        p.rgb.w = 0;
        first = min(first, i);
        ++count;
    }
    points[first] = {static_cast<float>(x / count), static_cast<float>(y / count),
                     static_cast<float>(z / count), 0, 0, 0,
                     make_uchar4(static_cast<uint8_t>(round(r / count)),
                                 static_cast<uint8_t>(round(g / count)),
                                 static_cast<uint8_t>(round(b / count)), 1),
                     make_uchar3(static_cast<uint8_t>((dr + count / 2) / count),
                                 static_cast<uint8_t>((dg + count / 2) / count),
                                 static_cast<uint8_t>((db + count / 2) / count))};
}

__global__ void sumCloud(const CloudPoint* points, int n, int* count, double* sum) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    const bool valid = i < n && points[i].rgb.w != 0;
    const unsigned mask = __activemask();
    double x = valid ? points[i].x : 0;
    double y = valid ? points[i].y : 0;
    double z = valid ? points[i].z : 0;
    int kept = valid;
    for (int offset = 16; offset > 0; offset /= 2) {
        x += __shfl_down_sync(mask, x, offset);
        y += __shfl_down_sync(mask, y, offset);
        z += __shfl_down_sync(mask, z, offset);
        kept += __shfl_down_sync(mask, kept, offset);
    }
    if ((threadIdx.x & 31) == 0 && kept) {
        atomicAdd(count, kept);
        atomicAdd(sum, x);
        atomicAdd(sum + 1, y);
        atomicAdd(sum + 2, z);
    }
}

// rasterCloud()'s view transform for a point, and for its normal.
__device__ void toView(const CloudView& w, float x, float y, float z,
                       float& vx, float& vy, float& vz) {
    if (w.optical) { vx = x; vy = y; vz = z; return; }
    const float X = x - w.center_x, Y = y - w.center_y, Z = z - w.center_z;
    const float x1 = w.cos_yaw * X + w.sin_yaw * Z;
    const float z1 = -w.sin_yaw * X + w.cos_yaw * Z;
    vy = w.cos_pitch * Y - w.sin_pitch * z1 + w.center_y;
    vz = w.sin_pitch * Y + w.cos_pitch * z1 + w.center_z;
    vx = x1 + w.center_x;
}

__device__ void normalToView(const CloudView& w, float nx, float ny, float nz,
                             float& vx, float& vy, float& vz) {
    if (w.optical) { vx = nx; vy = ny; vz = nz; return; }
    const float nx1 = w.cos_yaw * nx + w.sin_yaw * nz;
    const float nz1 = -w.sin_yaw * nx + w.cos_yaw * nz;
    vy = w.cos_pitch * ny - w.sin_pitch * nz1;
    vz = w.sin_pitch * ny + w.cos_pitch * nz1;
    vx = nx1;
}

// First pass: where each point lands, and the nearest one per pixel. The key
// is the view depth's bits over the point's index, so the minimum is the
// nearest point and, between two at the same depth, the earlier one -- the
// point the host loop's strict `<` keeps.
__global__ void projectCloud(const CloudPoint* points, int n, CloudView w, int width, int height,
                             Projection* proj, unsigned long long* zkey) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    proj[i].index = -1;
    const CloudPoint p = points[i];
    if (p.rgb.w == 0) return;
    float vx, vy, vz;
    toView(w, p.x, p.y, p.z, vx, vy, vz);
    if (vz <= (w.stereo ? 0.01f : 0.1f)) return;
    const float x = w.foc_x * vx / vz + w.ccx, y = w.foc_y * vy / vz + w.ccy;
    if (!(x >= 0 && x < width && y >= 0 && y < height)) return;
    const int px = static_cast<int>(x), py = static_cast<int>(y);
    const unsigned long long key =
        (static_cast<unsigned long long>(__float_as_uint(vz)) << 32) | static_cast<unsigned int>(i);
    proj[i].index = py * width + px;
    proj[i].key = key;
    for (int yy = max(0, py - int(w.stereo)); yy < min(height, py + 1); ++yy)
        for (int xx = max(0, px - int(w.stereo)); xx < min(width, px + 1); ++xx)
            atomicMin(zkey + yy * width + xx, key);
}

// Second pass: the winner of each pixel draws itself, shaded as rasterCloud()
// shades it, and leaves what the hover readout and the pick need.
__global__ void shadeCloud(const CloudPoint* points, int n, CloudView w, int width, int height, const Projection* proj,
                           const unsigned long long* zkey, uint8_t* canvas,
                           float* dist, float* xs, float* ys) {
    const int i = blockIdx.x * blockDim.x + threadIdx.x;
    if (i >= n) return;
    const Projection pr = proj[i];
    if (pr.index < 0) return;
    const CloudPoint p = points[i];
    const float vz = __uint_as_float(static_cast<unsigned int>(pr.key >> 32));

    unsigned char r, g, b;
    if (w.stereo && w.color_mode == 1) {
        r = p.depth_rgb.x; g = p.depth_rgb.y; b = p.depth_rgb.z;
    } else if (w.color_mode == 1) {
        const float t = fminf(fmaxf((p.z - w.dz_min) / w.dz_range, 0.0f), 1.0f);
        r = static_cast<unsigned char>(fminf(fmaxf(1.5f - fabsf(4.0f * t - 3.0f), 0.0f), 1.0f) * 255);
        g = static_cast<unsigned char>(fminf(fmaxf(1.5f - fabsf(4.0f * t - 2.0f), 0.0f), 1.0f) * 255);
        b = static_cast<unsigned char>(fminf(fmaxf(1.5f - fabsf(4.0f * t - 1.0f), 0.0f), 1.0f) * 255);
    } else {
        r = p.rgb.x; g = p.rgb.y; b = p.rgb.z;
    }

    // Distance fog times Lambert lighting from the fixed upper-left light.
    const float fog_t = fminf(fmaxf(((w.stereo ? p.z : vz) - w.dz_min) / w.dz_range, 0.0f), 1.0f);
    float shade = 1.0f - fog_t * (w.stereo ? 0.35f : 0.6f);
    if (w.diffuse && (p.nx != 0.0f || p.ny != 0.0f || p.nz != 0.0f)) {
        constexpr float lx = 0.408f, ly = -0.408f, lz = -0.816f;
        constexpr float kAmbient = 0.25f;
        float nvx, nvy, nvz;
        normalToView(w, p.nx, p.ny, p.nz, nvx, nvy, nvz);
        shade *= fmaxf(kAmbient, nvx * lx + nvy * ly + nvz * lz);
    }
    const int px = pr.index % width, py = pr.index / width;
    for (int yy = max(0, py - int(w.stereo)); yy < min(height, py + 1); ++yy) {
        for (int xx = max(0, px - int(w.stereo)); xx < min(width, px + 1); ++xx) {
            const int index = yy * width + xx;
            if (zkey[index] != pr.key) continue;
            uint8_t* out = canvas + static_cast<std::size_t>(index) * 3;
            out[0] = static_cast<uint8_t>(b * shade);
            out[1] = static_cast<uint8_t>(g * shade);
            out[2] = static_cast<uint8_t>(r * shade);
            dist[index] = p.z;
            xs[index] = p.x;
            ys[index] = p.y;
        }
    }
}

// Recreate camera-grid adjacency after filtering, including optional voxel reduction.
// A removed sample is never bridged by searching farther-away cells.
__global__ void surfaceVertices(const CloudPoint* points, int n, CloudBuildSettings build,
        CloudView view, int cols, int rows, SurfaceVertex* vertices, int* grid) {
    const int i=blockIdx.x*blockDim.x+threadIdx.x;
    if (i>=n) return;
    vertices[i]=SurfaceVertex{};
    const auto p=points[i];
    if (!p.rgb.w || !(p.z>0)) return;
    SurfaceVertex v;
    v.x=p.x; v.y=p.y; v.z=p.z;
    float vx,vy;
    toView(view,p.x,p.y,p.z,vx,vy,v.vz);
    if (v.vz<=0.01f) return;
    v.u=view.foc_x*vx/v.vz+view.ccx; v.v=view.foc_y*vy/v.vz+view.ccy;
    const float fog=1.0f-0.35f*fminf(fmaxf((p.z-view.dz_min)/view.dz_range,0.0f),1.0f);
    v.r=(view.color_mode==1 ? p.depth_rgb.x : p.rgb.x)*fog;
    v.g=(view.color_mode==1 ? p.depth_rgb.y : p.rgb.y)*fog;
    v.b=(view.color_mode==1 ? p.depth_rgb.z : p.rgb.z)*fog;
    vertices[i]=v;
    const int x=static_cast<int>(roundf((build.fx*p.x/p.z+build.cx)/build.step));
    const int y=static_cast<int>(roundf((build.fy*p.y/p.z+build.cy)/build.step));
    if (x>=0 && x<cols && y>=0 && y<rows) atomicMin(grid+y*cols+x,i);
}

// A deterministic depth key selects one triangle per pixel before any color writes.
__global__ void projectSurface(const SurfaceVertex* vertices, const int* grid, int cols,
        int rows, float edge, int width, int height, unsigned long long* keys) {
    const int t=blockIdx.x*blockDim.x+threadIdx.x;
    if (t>=2*(cols-1)*(rows-1)) return;
    int ia,ib,ic;
    if (!surfaceIndices(grid,cols,rows,t,ia,ib,ic)) return;
    const auto a=vertices[ia], b=vertices[ib], c=vertices[ic];
    if (!continuousSurface(a,b,c,edge)) return;
    const int x0=static_cast<int>(floorf(fminf(fmaxf(fminf(a.u,fminf(b.u,c.u)),0.0f),float(width-1))));
    const int x1=static_cast<int>(ceilf(fminf(fmaxf(fmaxf(a.u,fmaxf(b.u,c.u)),0.0f),float(width-1))));
    const int y0=static_cast<int>(floorf(fminf(fmaxf(fminf(a.v,fminf(b.v,c.v)),0.0f),float(height-1))));
    const int y1=static_cast<int>(ceilf(fminf(fmaxf(fmaxf(a.v,fmaxf(b.v,c.v)),0.0f),float(height-1))));
    for (int y=y0; y<=y1; ++y) for (int x=x0; x<=x1; ++x) {
        float wa,wb,wc,z;
        if (!surfaceWeights(a,b,c,x+0.5f,y+0.5f,wa,wb,wc,z)) continue;
        const auto key=(static_cast<unsigned long long>(__float_as_uint(z))<<32) |
            static_cast<unsigned int>(t);
        atomicMin(keys+y*width+x,key);
    }
}

__global__ void shadeSurface(const SurfaceVertex* vertices, const int* grid, int cols,
        int rows, CloudView view, int width, int height, const unsigned long long* keys,
        uint8_t* canvas, float* dist, float* xs, float* ys) {
    const int i=blockIdx.x*blockDim.x+threadIdx.x;
    if (i>=width*height || keys[i]==~0ULL) return;
    int ia,ib,ic;
    if (!surfaceIndices(grid,cols,rows,static_cast<int>(keys[i]),ia,ib,ic)) return;
    const auto a=vertices[ia], b=vertices[ib], c=vertices[ic];
    float wa,wb,wc,z;
    if (!surfaceWeights(a,b,c,i%width+0.5f,i/width+0.5f,wa,wb,wc,z)) return;
    if (dist[i]>0) {
        float vx,vy,vz;
        toView(view,xs[i],ys[i],dist[i],vx,vy,vz);
        if (z>=vz) return;
    }
    canvas[i*3]=static_cast<uint8_t>(fminf(fmaxf(wa*a.b+wb*b.b+wc*c.b,0.0f),255.0f));
    canvas[i*3+1]=static_cast<uint8_t>(fminf(fmaxf(wa*a.g+wb*b.g+wc*c.g,0.0f),255.0f));
    canvas[i*3+2]=static_cast<uint8_t>(fminf(fmaxf(wa*a.r+wb*b.r+wc*c.r,0.0f),255.0f));
    dist[i]=wa*a.z+wb*b.z+wc*c.z;
    xs[i]=wa*a.x+wb*b.x+wc*c.x; ys[i]=wa*a.y+wb*b.y+wc*c.y;
}

} // namespace

struct CudaCloud {
    Buffer surface_vertices, surface_grid, surface_keys;
    CloudBuildSettings build_settings;
    int grid_cols = 0, grid_rows = 0;
    Buffer points, proj, counters;   // counters: int count, then three doubles.
    Buffer cell_keys, cell_heads, next, keep;
    int samples = 0;
    Buffer zkey, canvas, dist, xs, ys;
    int width = 0, height = 0;       // Of the last raster.
};

CudaCloud* createCudaCloud() { return new CudaCloud; }

void destroyCudaCloud(CudaCloud* c) {
    if (!c) return;
    for (Buffer* b : {&c->surface_vertices, &c->surface_grid, &c->surface_keys, &c->points, &c->proj, &c->counters, &c->zkey, &c->canvas, &c->dist,
                      &c->xs, &c->ys, &c->cell_keys, &c->cell_heads, &c->next, &c->keep})
        b->release();
    delete c;
}

bool buildCudaCloud(CudaCloud* c, const CudaImageBuffer& depth, const CudaImageBuffer& color,
                    const CloudBuildSettings& s, int* count, double sum[3]) {
    const bool stereo = s.stereo;
    if (!c || !count || depth.empty() || depth.format != PixelFormat::Z16 || s.step <= 0 ||
        (stereo && (!(s.max_m > s.min_m) ||
                    (s.outlier_neighbors > 0 && !(s.outlier_radius_m > 0)))))
        return false;
    *count = 0;
    sum[0] = sum[1] = sum[2] = 0.0;
    c->samples = 0;
    if (s.fx <= 0.0f || s.fy <= 0.0f) return true;   // No intrinsics: no cloud.

    const int samples_x = (depth.width + s.step - 1) / s.step;
    const int samples_y = (depth.height + s.step - 1) / s.step;
    c->build_settings = s;
    c->grid_cols = samples_x; c->grid_rows = samples_y;
    const auto samples = static_cast<std::size_t>(samples_x) * samples_y;
    if (samples > static_cast<std::size_t>(INT32_MAX) || (stereo && samples > 1000000)) return false;
    const int n = static_cast<int>(samples);
    constexpr std::size_t kCounterBytes = 8 + 3 * sizeof(double);
    if (!c->points.ensure(static_cast<std::size_t>(n) * sizeof(CloudPoint)) ||
        !c->proj.ensure(static_cast<std::size_t>(n) * sizeof(Projection)) ||
        !c->counters.ensure(kCounterBytes))
        return false;
    if (cudaMemset(c->counters.data, 0, kCounterBytes) != cudaSuccess) return false;

    const bool use_color = !color.empty() && color.format == PixelFormat::BGR8;
    int* d_count = c->counters.as<int>();
    double* d_sum = reinterpret_cast<double*>(c->counters.as<uint8_t>() + 8);
    const dim3 block(32, 8);
    const dim3 grid((samples_x + block.x - 1) / block.x, (samples_y + block.y - 1) / block.y);
    buildCloud<<<grid, block>>>(static_cast<const uint8_t*>(depth.data),
                                static_cast<std::size_t>(depth.stride), depth.width, depth.height,
                                use_color ? static_cast<const uint8_t*>(color.data) : nullptr,
                                use_color ? static_cast<std::size_t>(color.stride) : 0,
                                use_color ? color.width : 0, use_color ? color.height : 0,
                                s, samples_x, samples_y, c->points.as<CloudPoint>());
    if (cudaGetLastError() != cudaSuccess) return false;
    constexpr int threads = 256;
    const int blocks = (n + threads - 1) / threads;
    // Apply the radius filter before averaging points within each voxel.
    // This keeps isolated samples from shifting the retained voxel centroids.
    if (stereo && (s.outlier_neighbors > 0 || s.voxel_leaf_m > 0)) {
        unsigned int slots = 16;
        while (slots < static_cast<unsigned int>(n) * 2) slots *= 2;
        if (!c->cell_keys.ensure(slots * sizeof(CellKey)) ||
            !c->cell_heads.ensure(slots * sizeof(int)) ||
            !c->next.ensure(static_cast<std::size_t>(n) * sizeof(int))) return false;
        auto* keys = c->cell_keys.as<CellKey>();
        auto* heads = c->cell_heads.as<int>();
        auto* next = c->next.as<int>();
        auto* points = c->points.as<CloudPoint>();
        const auto index = [&](float radius) {
            if (cudaMemset(keys, 0xFF, slots * sizeof(CellKey)) != cudaSuccess ||
                cudaMemset(heads, 0xFF, slots * sizeof(int)) != cudaSuccess) return false;
            indexCloud<<<blocks, threads>>>(points, n, 1.0f / radius, keys, heads, next, slots - 1);
            return cudaGetLastError() == cudaSuccess;
        };
        if (s.outlier_neighbors > 0) {
            if (!c->keep.ensure(n) || !index(s.outlier_radius_m)) return false;
            auto* keep = c->keep.as<uint8_t>();
            findOutliers<<<blocks, threads>>>(points, n, s, keys, heads, next, slots - 1, keep);
            if (cudaGetLastError() != cudaSuccess) return false;
            applyOutliers<<<blocks, threads>>>(points, n, keep);
            if (cudaGetLastError() != cudaSuccess) return false;
        }
        if (s.voxel_leaf_m > 0) {
            // Rebuild the grid from surviving points at the voxel size.
            if (!index(s.voxel_leaf_m)) return false;
            voxelCentroids<<<(slots + threads - 1) / threads, threads>>>(points, heads, next, slots);
            if (cudaGetLastError() != cudaSuccess) return false;
        }
    }
    sumCloud<<<blocks, threads>>>(c->points.as<CloudPoint>(), n, d_count, d_sum);
    // The count is what the view's caption shows and the sum sets the pivot:
    // a few bytes, and the launch above has to finish before either is known.
    alignas(double) uint8_t host[kCounterBytes];
    if (cudaGetLastError() != cudaSuccess ||
        cudaMemcpy(host, c->counters.data, kCounterBytes, cudaMemcpyDeviceToHost) != cudaSuccess)
        return false;
    *count = *reinterpret_cast<const int*>(host);
    const double* host_sum = reinterpret_cast<const double*>(host + 8);
    sum[0] = host_sum[0]; sum[1] = host_sum[1]; sum[2] = host_sum[2];
    c->samples = n;
    return true;
}

bool rasterCudaCloud(CudaCloud* c, const CloudView& view, int width, int height,
                     CudaImageBuffer* canvas) {
    if (!c || !canvas || width <= 0 || height <= 0) return false;
    const std::size_t pixels = static_cast<std::size_t>(width) * height;
    if (!c->zkey.ensure(pixels * sizeof(unsigned long long)) ||
        !c->canvas.ensure(pixels * 3) || !c->dist.ensure(pixels * sizeof(float)) ||
        !c->xs.ensure(pixels * sizeof(float)) || !c->ys.ensure(pixels * sizeof(float)))
        return false;
    // The background rasterCloud() clears to, (15, 15, 15), is one byte value.
    if (cudaMemset(c->zkey.data, 0xFF, pixels * sizeof(unsigned long long)) != cudaSuccess ||
        cudaMemset(c->canvas.data, 15, pixels * 3) != cudaSuccess ||
        cudaMemset(c->dist.data, 0, pixels * sizeof(float)) != cudaSuccess ||
        cudaMemset(c->xs.data, 0, pixels * sizeof(float)) != cudaSuccess ||
        cudaMemset(c->ys.data, 0, pixels * sizeof(float)) != cudaSuccess)
        return false;
    c->width = width;
    c->height = height;

    if (c->samples > 0) {
        const int block = 256;
        const int grid = (c->samples + block - 1) / block;
        projectCloud<<<grid, block>>>(c->points.as<CloudPoint>(), c->samples, view, width, height,
                                      c->proj.as<Projection>(),
                                      c->zkey.as<unsigned long long>());
        if (cudaGetLastError() != cudaSuccess) return false;
        shadeCloud<<<grid, block>>>(c->points.as<CloudPoint>(), c->samples, view, width, height,
                                    c->proj.as<Projection>(), c->zkey.as<unsigned long long>(),
                                    c->canvas.as<uint8_t>(), c->dist.as<float>(),
                                    c->xs.as<float>(), c->ys.as<float>());
        if (cudaGetLastError() != cudaSuccess) return false;
    }
    if (view.stereo && view.surface_mesh && c->samples>0 && c->grid_cols>1 && c->grid_rows>1) {
        const size_t cells=static_cast<size_t>(c->grid_cols)*c->grid_rows;
        if (!c->surface_vertices.ensure(static_cast<size_t>(c->samples)*sizeof(SurfaceVertex)) ||
            !c->surface_grid.ensure(cells*sizeof(int)) ||
            !c->surface_keys.ensure(pixels*sizeof(unsigned long long))) return false;
        // A positive sentinel is the empty grid slot for atomicMin; keys use UINT64_MAX.
        if (cudaMemset(c->surface_grid.data,0x7f,cells*sizeof(int))!=cudaSuccess ||
            cudaMemset(c->surface_keys.data,0xff,pixels*sizeof(unsigned long long))!=cudaSuccess) return false;
        constexpr int threads=256;
        surfaceVertices<<<(c->samples+threads-1)/threads,threads>>>(c->points.as<CloudPoint>(),c->samples,
            c->build_settings,view,c->grid_cols,c->grid_rows,c->surface_vertices.as<SurfaceVertex>(),c->surface_grid.as<int>());
        if (cudaGetLastError()!=cudaSuccess) return false;
        const int triangles=2*(c->grid_cols-1)*(c->grid_rows-1);
        projectSurface<<<(triangles+threads-1)/threads,threads>>>(c->surface_vertices.as<SurfaceVertex>(),
            c->surface_grid.as<int>(),c->grid_cols,c->grid_rows,view.surface_depth_edge_m,width,height,
            c->surface_keys.as<unsigned long long>());
        if (cudaGetLastError()!=cudaSuccess) return false;
        shadeSurface<<<(pixels+threads-1)/threads,threads>>>(c->surface_vertices.as<SurfaceVertex>(),
            c->surface_grid.as<int>(),c->grid_cols,c->grid_rows,view,width,height,c->surface_keys.as<unsigned long long>(),
            c->canvas.as<uint8_t>(),c->dist.as<float>(),c->xs.as<float>(),c->ys.as<float>());
        if (cudaGetLastError()!=cudaSuccess) return false;
    }
    canvas->data = c->canvas.data;
    canvas->width = width;
    canvas->height = height;
    canvas->stride = width * 3;
    canvas->format = PixelFormat::BGR8;
    return true;
}

bool readCudaCloudPixels(const CudaCloud* c, int x, int y, int width, int height,
                         float* distance, float* px, float* py) {
    if (!c || !c->dist.data || width <= 0 || height <= 0 || x < 0 || y < 0 ||
        x + width > c->width || y + height > c->height)
        return false;
    const std::size_t pitch = static_cast<std::size_t>(c->width) * sizeof(float);
    const std::size_t offset = static_cast<std::size_t>(y) * pitch + x * sizeof(float);
    const std::size_t row = static_cast<std::size_t>(width) * sizeof(float);
    for (const auto& plane : {std::make_pair(&c->dist, distance), std::make_pair(&c->xs, px),
                              std::make_pair(&c->ys, py)}) {
        if (cudaMemcpy2D(plane.second, row, plane.first->as<uint8_t>() + offset, pitch, row,
                         static_cast<std::size_t>(height), cudaMemcpyDeviceToHost) != cudaSuccess)
            return false;
    }
    return true;
}

std::size_t cudaCloudBytes(const CudaCloud* c, int* count) {
    std::size_t total = 0;
    int n = 0;
    if (c) {
        for (const Buffer* b : {&c->surface_vertices, &c->surface_grid, &c->surface_keys, &c->points, &c->proj, &c->counters, &c->zkey, &c->canvas,
                                &c->dist, &c->xs, &c->ys, &c->cell_keys, &c->cell_heads, &c->next, &c->keep}) {
            if (!b->data) continue;
            total += b->capacity;
            ++n;
        }
    }
    if (count) *count = n;
    return total;
}

} // namespace detail
} // namespace viewer
} // namespace cndcam
