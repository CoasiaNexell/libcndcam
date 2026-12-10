// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/decorators/align_decorator.hpp"
#include <opencv2/core.hpp>
#include <cmath>
#include <cstdint>
#include <memory>

// Depth-to-color alignment by reprojection. Pinhole model:
//   3D_depth = K_depth^-1 · [u,v,1] · Z      (deproject)
//   3D_color = R * 3D_depth + t              (depth-to-color extrinsics)
//   [u',v']  = project(K_color · 3D_color)   (project)
// A z-buffer retains only the nearest overlapping pixel. Input is Z16 with raw*depth_scale in meters.
namespace cndcam {
namespace detail {
namespace {

// Own the aligned depth Mat together with the original holder retaining color/confidence memory.
struct AlignHolder {
    std::shared_ptr<void> inner;
    cv::Mat               depth;
};

}  // namespace

void alignDepthToColor(Frame& f, const AlignParams& ap) {
    const Intrinsics& kd = f.intrinsics;
    const Intrinsics& kc = ap.color_intrinsics;
    // Pass through unchanged without a target, with an unsupported format, or with invalid depth intrinsics.
    if (f.depth.empty() || f.depth.format != PixelFormat::Z16) return;
    if (kc.width <= 0 || kc.height <= 0) return;
    if (kd.fx <= 0.0 || kd.fy <= 0.0) return;

    const int Wd = f.depth.width,  Hd = f.depth.height;
    const int Wc = kc.width,       Hc = kc.height;
    const double ds = kd.depth_scale > 0.0 ? kd.depth_scale : 0.001;  // Raw to meters; output keeps the same units.
    const double* R = ap.R;
    const double* t = ap.t;

    auto reproject = [&](const ImageBuffer& src) {
        cv::Mat out(Hc, Wc, CV_16U, cv::Scalar(0));
        for (int v = 0; v < Hd; ++v) {
            const uint16_t* drow =
                reinterpret_cast<const uint16_t*>(src.data + static_cast<size_t>(v) * src.stride);
            for (int u = 0; u < Wd; ++u) {
                const uint16_t zr = drow[u];
                if (zr == 0) continue;                       // Invalid.
                const double Z = zr * ds;                    // m
                const double X = (u - kd.cx) / kd.fx * Z;
                const double Y = (v - kd.cy) / kd.fy * Z;
                // Depth-to-color rigid transform.
                const double Xc = R[0]*X + R[1]*Y + R[2]*Z + t[0];
                const double Yc = R[3]*X + R[4]*Y + R[5]*Z + t[1];
                const double Zc = R[6]*X + R[7]*Y + R[8]*Z + t[2];
                if (Zc <= 0.0) continue;                     // Behind the camera.
                const int uc = static_cast<int>(std::lround(kc.fx * Xc / Zc + kc.cx));
                const int vc = static_cast<int>(std::lround(kc.fy * Yc / Zc + kc.cy));
                if (uc < 0 || uc >= Wc || vc < 0 || vc >= Hc) continue;
                const long zc_raw = std::lround(Zc / ds);
                if (zc_raw <= 0 || zc_raw > 65535) continue;
                uint16_t& cur = out.at<uint16_t>(vc, uc);
                if (cur == 0 || static_cast<uint16_t>(zc_raw) < cur)
                    cur = static_cast<uint16_t>(zc_raw);     // Z-buffer: keep the nearer value.
            }
        }
        return out;
    };

    cv::Mat out = reproject(f.depth);

    // Replace only depth with the aligned result while retaining original color/confidence memory.
    auto h = std::make_shared<AlignHolder>();
    h->inner = f.holder;
    h->depth = std::move(out);
    f.holder = h;
    f.depth  = { h->depth.data, Wc, Hc, static_cast<int>(h->depth.step), PixelFormat::Z16 };

    Intrinsics out_intr = kc;      // Depth is now in the color frame.
    out_intr.depth_scale = ds;     // Preserve depth units.
    f.intrinsics = out_intr;

    // Clear depth-frame confidence because alignment breaks pixel correspondence; reprojection is future work.
    f.confidence = ImageBuffer{};
}

}  // namespace detail
}  // namespace cndcam
