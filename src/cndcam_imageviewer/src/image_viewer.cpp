// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/logging.hpp"
#include "cndcam/image_viewer.hpp"
#include "cloud_surface.hpp"
#include "disparity_chain.hpp"   // Depth post-processing through cndcam_depthfilter, in disparity.

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#if defined(CNDCAM_HAS_CUDA)
#  include <opencv2/core/cuda.hpp>
#  include <opencv2/cudaimgproc.hpp>
#  include <opencv2/cudawarping.hpp>
#endif
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
#  include "calibration_view.hpp"
#endif
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
#  include "cuda_depth_filters.hpp"
#  include "cuda_gl_texture.hpp"
#  include "cuda_point_cloud.hpp"
#endif
#include <GLFW/glfw3.h>
#include "imgui.h"
#include "backends/imgui_impl_glfw.h"
#include "backends/imgui_impl_opengl3.h"
#include "file_browser.hpp"
#include "validation_view.hpp"

#if defined(NXVIEW_GLES)
#  include <GLES3/gl3.h>
#  define NXVIEW_GLSL_VERSION "#version 300 es"
#else
#  include <GL/gl.h>
#  define NXVIEW_GLSL_VERSION "#version 130"
#endif

#include <cstdint>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>
#include <iostream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <atomic>
#include <cstdio>
#include <functional>
#include <utility>
#include <unordered_map>

namespace cndcam {
namespace viewer {

namespace {
// nx, ny, nz: surface normal (unit vector in the point coordinate system). (0,0,0) is invalid, so skip lighting.
struct Point3D {
    float x, y, z;
    unsigned char r, g, b;
    float nx, ny, nz;
    cv::Vec3b depth_rgb{};
};

constexpr float kStereoMinDepth = 0.2f, kStereoMaxDepth = 6.0f, kOutlierRadius = 0.06f;
constexpr int kMaxStereoSamples = 1000000;

cv::Vec3b stereoDepthColor(float z) {
    const float t = std::clamp((z - kStereoMinDepth) / (kStereoMaxDepth - kStereoMinDepth),
                               0.0f, 1.0f) * 4;
    const auto channel = [](float v) {
        return static_cast<uint8_t>(std::lround(255 * std::clamp(v, 0.0f, 1.0f)));
    };
    return {channel(t - 2), channel(std::min(t, 4 - t)), channel(2 - t)};
}

struct CloudCell {
    int x, y, z;
};
CloudCell cloudCell(const Point3D& p, float inverse) {
    const auto axis = [inverse](float value) {
        return static_cast<int>(std::clamp(
            std::floor(static_cast<double>(value) * inverse), -1048576.0, 1048575.0));
    };
    return {axis(p.x), axis(p.y), axis(p.z)};
}
uint64_t cloudCellKey(int x, int y, int z) {
    return static_cast<uint64_t>(x + 1048576) |
           (static_cast<uint64_t>(y + 1048576) << 21) |
           (static_cast<uint64_t>(z + 1048576) << 42);
}

void filterStereoCloud(std::vector<Point3D>& points, int neighbors, float leaf) {
    if (points.empty()) return;
    if (neighbors > 0) {
        std::unordered_map<uint64_t, int> heads;
        heads.reserve(points.size());
        std::vector<int> next(points.size(), -1);
        const float inverse = 1.0f / kOutlierRadius;
        for (int i = 0; i < static_cast<int>(points.size()); ++i) {
            const auto cell = cloudCell(points[i], inverse);
            const auto [it, inserted] = heads.emplace(cloudCellKey(cell.x, cell.y, cell.z), i);
            if (!inserted) {
                next[i] = it->second;
                it->second = i;
            }
        }
        const auto& grid = heads;
        std::vector<uint8_t> keep(points.size());
        cv::parallel_for_(cv::Range(0, static_cast<int>(points.size())), [&](const cv::Range& range) {
            constexpr int offsets[] = {0, -1, 1};
            constexpr float radius2 = kOutlierRadius * kOutlierRadius;
            for (int i = range.start; i < range.end; ++i) {
                const Point3D& p = points[i];
                const auto cell = cloudCell(p, inverse);
                int found = 0;
                for (int dz : offsets) for (int dy : offsets) for (int dx : offsets) {
                    if (found >= neighbors) continue;
                    const int x = cell.x + dx, y = cell.y + dy, z = cell.z + dz;
                    if (x < -1048576 || x > 1048575 || y < -1048576 || y > 1048575 ||
                        z < -1048576 || z > 1048575) continue;
                    const auto it = grid.find(cloudCellKey(x, y, z));
                    if (it == grid.end()) continue;
                    for (int j = it->second; j >= 0; j = next[j]) {
                        if (i == j) continue;
                        const float ax = p.x - points[j].x, ay = p.y - points[j].y;
                        const float az = p.z - points[j].z;
                        if (ax * ax + ay * ay + az * az <= radius2 && ++found >= neighbors)
                            break;
                    }
                }
                keep[i] = found >= neighbors;
            }
        });
        size_t count = 0;
        for (size_t i = 0; i < points.size(); ++i)
            if (keep[i]) points[count++] = points[i];
        points.resize(count);
    }
    if (leaf <= 0) return;
    struct Centroid {
        cv::Vec3d position{0, 0, 0}, color{0, 0, 0}, depth_rgb{0, 0, 0};
        int count = 0;
    };
    const float inverse = 1.0f / leaf;
    std::unordered_map<uint64_t, size_t> slots;
    std::vector<Centroid> cells;
    for (const auto& p : points) {
        const auto cell = cloudCell(p, inverse);
        const auto [it, inserted] = slots.emplace(cloudCellKey(cell.x, cell.y, cell.z), cells.size());
        if (inserted) cells.emplace_back();
        auto& centroid = cells[it->second];
        centroid.position += cv::Vec3d(p.x, p.y, p.z);
        centroid.color += cv::Vec3d(p.r, p.g, p.b);
        centroid.depth_rgb += cv::Vec3d(p.depth_rgb);
        ++centroid.count;
    }
    points.resize(cells.size());
    for (size_t i = 0; i < cells.size(); ++i) {
        const auto& cell = cells[i];
        const cv::Vec3f p(cell.position / cell.count);
        const auto channel = [&](double sum) { return static_cast<uint8_t>(std::lround(sum / cell.count)); };
        points[i] = {p[0], p[1], p[2], channel(cell.color[0]), channel(cell.color[1]),
                     channel(cell.color[2]), 0, 0, 0,
                     {channel(cell.depth_rgb[0]), channel(cell.depth_rgb[1]), channel(cell.depth_rgb[2])}};
    }
}


int cudaDeviceCount() {
#if defined(CNDCAM_HAS_CUDA)
    try {
        return cv::cuda::getCudaEnabledDeviceCount();
    } catch (const cv::Exception& e) {
        CNDCAM_LOG_WARN("ImageViewer", "OpenCV CUDA probe failed: " << e.what());
    } catch (const std::exception& e) {
        CNDCAM_LOG_WARN("ImageViewer", "OpenCV CUDA probe std::exception: " << e.what());
    } catch (...) {
        CNDCAM_LOG_WARN("ImageViewer", "OpenCV CUDA probe unknown exception");
    }
#endif
    return 0;
}

bool cudaEnabled() {
#if defined(CNDCAM_HAS_CUDA)
    static const bool enabled = cudaDeviceCount() > 0;
    return enabled;
#else
    return false;
#endif
}

cv::Mat cudaCvtColor(const cv::Mat& src, int code) {
    if (src.empty() || !cudaEnabled()) return {};
#if defined(CNDCAM_HAS_CUDA)
    try {
        cv::cuda::GpuMat gpu_src(src), gpu_dst;
        cv::cuda::cvtColor(gpu_src, gpu_dst, code);
        cv::Mat dst;
        gpu_dst.download(dst);
        return dst;
    } catch (...) {
        return {};
    }
#else
    (void)code;
    return {};
#endif
}

// Wrap a raw ImageBuffer as BGR8. Returns empty for formats the preview view
// does not handle; callers treat that as "nothing to show".
cv::Mat bufferToBgr(const ImageBuffer& buf) {
    if (buf.empty()) return {};
    const int w = buf.width, h = buf.height;
    void* p = const_cast<uint8_t*>(buf.data);
    cv::Mat out;
    switch (buf.format) {
        case PixelFormat::BGR8:
            return cv::Mat(h, w, CV_8UC3, p, buf.stride).clone();
        case PixelFormat::RGB8:
            cv::cvtColor(cv::Mat(h, w, CV_8UC3, p, buf.stride), out, cv::COLOR_RGB2BGR);
            return out;
        case PixelFormat::GRAY8:
            cv::cvtColor(cv::Mat(h, w, CV_8UC1, p, buf.stride), out, cv::COLOR_GRAY2BGR);
            return out;
        case PixelFormat::YUYV:
            cv::cvtColor(cv::Mat(h, w, CV_8UC2, p, buf.stride), out, cv::COLOR_YUV2BGR_YUYV);
            return out;
        default:
            return {};
    }
}

cv::Mat cudaResize(const cv::Mat& src, cv::Size size, int interp) {
    if (src.empty() || !cudaEnabled()) return {};
#if defined(CNDCAM_HAS_CUDA)
    try {
        cv::cuda::GpuMat gpu_src(src), gpu_dst;
        cv::cuda::resize(gpu_src, gpu_dst, size, 0, 0, interp);
        cv::Mat dst;
        gpu_dst.download(dst);
        return dst;
    } catch (...) {
        return {};
    }
#else
    (void)size; (void)interp;
    return {};
#endif
}
} // namespace

struct ImageViewer::Impl {
    // Calibration: calibration_view.hpp, there when a pipeline in this process
    // rectifies a stream in software.
    enum class ViewMode { View2D = 0, View3D = 1, Preview = 2, Calibration = 3, Sparse = 4,
                          Validation = 5 };

    // Point-cloud downsampling interval in buildCloudInto, in pixels.
    static constexpr int kCloudDownsampleStep = 2;

    struct DeviceSelectorState {
        DeviceSelector selector;
        std::vector<DeviceEntry> cache;
        double refresh_at = 0.0;
    };

    ViewerOptions opts;
    HardwareControls hw_controls_;
    std::vector<DeviceSelectorState> device_selectors_;
    std::vector<OptionControl> options_;
    std::vector<ActionControl> actions_;
    std::vector<TextControl> text_fields_;
    // setSourceSelector(): radio buttons at the top of the Controls panel.
    OptionControl source_selector_;
    // The file picker a text field's Browse button opens, and the label of the
    // field it fills -- by label, since the fields may be replaced meanwhile.
    detail::FileBrowser file_browser_;
    std::string browse_target_;
    GLFWwindow*   window = nullptr;
    GLuint        color_tex = 0;
    GLuint        depth_tex = 0;
    GLuint        cloud_tex = 0;
    int           color_w = 0, color_h = 0;
    int           depth_w = 0, depth_h = 0;
    int           cloud_w = 0, cloud_h = 0;
    bool          have_color = false, have_depth = false, have_cloud = false;
    // Preview view: raw left/right pair. updateStereo() runs on the caller's
    // thread and hands the pair over under stereo_mtx_; spinOnce() uploads it
    // where the GL context is current.
    GLuint        left_tex = 0, right_tex = 0;
    int           left_w = 0, left_h = 0, right_w = 0, right_h = 0;
    bool          have_left = false, have_right = false;
    std::mutex    stereo_mtx_;
    cv::Mat       staging_left_rgba_, staging_right_rgba_;   // Caller's thread only.
    cv::Mat       pending_left_rgba_, pending_right_rgba_;   // Guarded by stereo_mtx_.
    cv::Mat       shown_left_rgba_, shown_right_rgba_;       // spinOnce() only.
    bool          stereo_pending_ = false;                    // Guarded by stereo_mtx_.
    // Set once the caller supplies a stereo pair. Apps that never do (a single
    // depth camera, say) should not be offered a Preview view that can only
    // render two empty panels.
    std::atomic<bool> stereo_supplied_{false};
    // Whether the stream being shown carries depth at all. Unlike
    // stereo_supplied_ this is not a latch: a source can change what it
    // produces -- an eSP876 asked for a raw pair stops sending depth
    // altogether -- and a depth panel that outlives the depth shows the last
    // frame of a mode that is no longer running, which reads as a frozen
    // camera. Starts true so a caller that has not sent a frame yet is not
    // told it has no depth.
    std::atomic<bool> depth_supplied_{true};
    std::vector<std::string> preview_info_;   // setPreviewInfo(), drawn over Preview.
    std::vector<std::string> view2d_info_;    // setView2DInfo(), drawn over 2D.
    std::vector<InfoSection> preview_panel_;  // setPreviewPanel(), the Log strip on Preview.
    std::vector<InfoSection> view2d_panel_;   // setView2DPanel(), on 2D and 3D.
    double module_temp_c_ = std::numeric_limits<double>::quiet_NaN();  // setModuleTemperature()
    cv::Mat       depth_hover_z16_;
    double        depth_hover_scale_ = 0.001;
    // Grid over the colour panels -- 2D Color and both Preview eyes -- from
    // the toolbar: on/off, and how many cells a side. GL thread.
    bool          grid_on_ = false;
    int           grid_mode_ = 1;   // 0: 2x2, 1: 3x3, 2: 4x4
    // Where the 2D Color panel's second eye starts, as a fraction of its
    // width, when the frame brought a pair and the worker laid them side by
    // side; 0 for a single image. The grid is drawn over each eye on its own,
    // not over the pair as one picture. Written by the worker.
    std::atomic<float> color_pair_split_{0.0f};
    // ViewerOptions::depth_min_m/depth_max_m, changed by setDepthRange() on the
    // GUI thread and read by the worker too.
    std::atomic<double> depth_min_m_{0.0};
    std::atomic<double> depth_max_m_{0.0};
    bool          depth_readback_warned_ = false;
    bool          depth_filter_warned_ = false;
    std::atomic<bool>     initialized{false};             // Read by updateStereo()'s thread.
    std::atomic<ViewMode> view_mode_{ViewMode::View2D};  // Likewise.
    float         controls_w_ = 420.0f;
    // setSessionBar(): with sessions, the view buttons move to a tab bar under
    // the toolbar. setStatusText() is drawn at that bar's right. GUI thread.
    SessionBar    session_bar_;
    std::string   status_text_;
    // setHoleFillUnavailable(): why Hole Fill is off for this source; empty
    // while it is available. GUI thread.
    std::string   hole_fill_reason_;
    // setAboutInfo(): the About window, from the (i) button after the session
    // buttons. GUI thread.
    AboutInfo     about_;
    double        about_copied_at_ = -1.0;   // ImGui time of the last Copy, for its "Copied"
    // setSparseModeControls(): the Sparse view's panel. GUI thread.
    SparseModeControls sparse_;
    std::string   sparse_note_;               // "Saved", "Failed": shown for a moment
    double        sparse_note_at_ = -1.0;
    // setOverlayText(): drawn over the views while not empty. Set from any
    // thread, and taken down by the first picture after hideOverlayOnFrame().
    std::mutex        overlay_mtx_;
    std::string       overlay_text_;
    std::atomic<bool> overlay_hide_on_frame_{false};
    void overlayFrameArrived() {
        if (!overlay_hide_on_frame_.exchange(false)) return;
        {
            std::lock_guard<std::mutex> lk(overlay_mtx_);
            overlay_text_.clear();
        }
        markContent();
    }
    int           tab_bar_mode_ = -1;   // the ViewMode the session tab bar showed last frame; -1 before it was drawn
    // A recalibration is running (CalibrationView::busy): the session
    // buttons, the tabs and the Controls panel take no click until it ends.
    bool          calib_busy_ = false;
    int           confirm_pick_ = -1;   // the session a confirmation box is asking about
    std::string   confirm_text_;
    // Raised by resetViewState() on the GUI thread; the worker drops its
    // temporal history before the next frame it converts.
    std::atomic<bool> reset_worker_history_{false};
    // False while the frames on screen carry no stereo baseline (f * B
    // unknown), which turns the depth filters off; the panel says so.
    std::atomic<bool> disp_scale_known_{true};
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
    std::unique_ptr<detail::CalibrationView> calib_view_;   // GL thread
#endif
    // Validation view: fed from update() while the view is shown.
    detail::LiveValidation validation_;
    bool validation_shown_ = false;   // GL thread: the view was on screen last pass
    bool roi_dragging_ = false;       // GL thread: the Validation ROI is being moved

    // When spinOnce() draws. Every redraw is GPU time taken from the depth
    // engine -- the compositor's as well as ours -- and a vsync-paced loop
    // redraws an unchanged picture two or three times per camera frame.
    //
    // content_pending_ is raised by whatever hands over something to show and
    // lowered when spinOnce() takes it; input_frames_ counts the frames still
    // owed to input, since ImGui settles hover and active state a frame after
    // the event. The idle redraw keeps what is read rather than handed over
    // -- device lists, sensor readouts, a status line -- no more than 100 ms old.
    static constexpr int    kInputFrames  = 3;
    static constexpr double kIdleRedrawS  = 0.1;
    std::atomic<bool> content_pending_{false};
    int    input_frames_   = kInputFrames;   // GL thread only. Draw the first frames.
    double last_render_s_  = 0.0;            // glfwGetTime() of the last drawn frame.
    // glfwPostEmptyEvent() is callable from any thread but not after
    // glfwTerminate(); the flag and its mutex keep a late notify out.
    std::mutex wake_mtx_;
    bool       wake_ok_ = false;             // Guarded by wake_mtx_.

    void wake() {
        std::lock_guard<std::mutex> lk(wake_mtx_);
        if (wake_ok_) glfwPostEmptyEvent();
    }
    void markContent() {
        content_pending_.store(true);
        wake();
    }
    static void onInput(GLFWwindow* window) {
        if (auto* self = static_cast<Impl*>(glfwGetWindowUserPointer(window)))
            self->input_frames_ = kInputFrames;
    }
    bool renderDue(double now) const {
        if (input_frames_ > 0 || content_pending_.load()) return true;
        return now - last_render_s_ >= kIdleRedrawS;
    }
    // How long spinOnce() may sleep before the idle redraw comes due.
    double idleWaitS(double now) const {
        return std::max(kIdleRedrawS - (now - last_render_s_), 0.0);
    }

    // 3D view state, owned by the main thread.
    std::vector<Point3D> cloud_;
    float center_x = 0, center_y = 0, center_z = 1.5f; // Current orbit pivot.
    bool orbit_pivot_set_ = false; // Render thread, shared by host and CUDA clouds.
    bool  view_dirty_ = true; // Rerasterize only when the cloud/view changes to avoid stutter.
    // rasterCloud projection: camera intrinsics scaled to the canvas size and updated in spinOnce.
    float cloud_raster_fx_  = 600.0f;
    float cloud_raster_fy_  = 600.0f;
    float cloud_raster_ccx_ = 320.0f;
    float cloud_raster_ccy_ = 240.0f;
    float pitch_ = -0.17453293f, yaw_ = -0.26179939f, zoom_ = 1.0f;
    bool surface_mesh_ = true;
    float surface_depth_edge_m_ = 0.05f;
    float pan_offset_x_ = 0.0f, pan_offset_y_ = 0.0f;  // In canvas pixels.
    int   cloud_color_mode_ = 1;  // 0=Color Texture, 1=Depth Gradient
    int   stereo_color_mode_ = 0;
    int& displayedCloudColorMode() {
        return stereo_cloud_ ? stereo_color_mode_ : cloud_color_mode_;
    }
    bool stereo_cloud_ = false, cloud_has_texture_ = false;
    std::atomic<int> stereo_outlier_neighbors_{3};
    std::atomic<float> stereo_voxel_leaf_m_{0.0f};
    cv::Mat canvas_; // 3D raster buffer (BGR).
    // The cloud on show was built on the device (cuda_cloud_), not in cloud_:
    // its points, its raster and the canvas size live there. Always false
    // without CUDA-GL. Main thread.
    bool   cloud_on_device_ = false;
    size_t device_cloud_points_ = 0;
    int    device_canvas_w_ = 0, device_canvas_h_ = 0;
    // Per canvas pixel: view-space z for nearest-point z-testing and camera distance
    // in meters for hover display, as in realsense-viewer.
    std::vector<float> zbuf_;    // View-space z; smaller values are closer.
    std::vector<float> distbuf_; // Camera distance of the rendered point; 0 means no point.

    // Conversion worker thread.
    // Run expensive CPU conversions (cvtColor/applyColorMap/buildCloud) on the worker.
    // GL texture upload, rasterization, and rendering stay on the GL context's main thread.
    std::thread             worker_;
    std::atomic<bool>       worker_run_{false};
    std::mutex              in_mtx_;
    std::condition_variable in_cv_;
    Frame                   pending_;            // Latest input only; older inputs are dropped.
    bool                    has_pending_ = false;

    std::mutex           out_mtx_;               // Protects converted worker output.
    cv::Mat              out_color_rgba_, out_depth_rgba_, out_depth_hover_z16_;
    double               out_depth_hover_scale_ = 0.001;
    std::vector<Point3D> out_cloud_;
    bool                 out_stereo_cloud_ = false, out_cloud_has_texture_ = false;
    float                out_cx_ = 0, out_cy_ = 0, out_cz_ = 1.5f;
    // Camera intrinsics used to build the cloud, for rasterCloud FOV correction.
    float                out_cloud_K_fx_  = 600.0f;
    float                out_cloud_K_fy_  = 600.0f;
    float                out_cloud_K_cx_  = 320.0f;
    float                out_cloud_K_cy_  = 240.0f;
    int                  out_cloud_img_w_ = 640;
    int                  out_cloud_img_h_ = 480;
    bool                 out_have_color_ = false, out_have_depth_ = false, out_have_cloud_ = false;
    bool                 out_ready_ = false;     // New output is waiting for the main thread.
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    std::mutex gpu_mtx_;
    Frame gpu_pending_;
    bool gpu_ready_ = false;
    detail::CudaGlTexture* color_cuda_gl_ = nullptr;
    detail::CudaGlTexture* depth_cuda_gl_ = nullptr;
    // Preview through CUDA-GL. updateStereo() copies the pair into these
    // textures' own device memory and spinOnce() uploads it, both under
    // stereo_mtx_. One failure sends Preview back to the host path for good.
    detail::CudaGlTexture* left_cuda_gl_ = nullptr;
    detail::CudaGlTexture* right_cuda_gl_ = nullptr;
    bool stereo_cuda_pending_ = false;
    bool stereo_cuda_failed_ = false;
    // The 2D filters for a frame that arrives on the device, which never reaches
    // the worker. GL thread only, like the textures.
    detail::CudaFilters* cuda_filters_ = nullptr;

    detail::ColorFilterSettings colorFilterSettings() const {
        detail::ColorFilterSettings s;
        s.decimation = filt_color_decimation_;
        s.decimation_magnitude = filt_color_decimation_magnitude_;
        return s;
    }

    // The 3D view of a frame on the device: its own filters, with their own
    // temporal state as on the host path, and the cloud. GL thread only.
    detail::CudaFilters* cuda_filters_3d_ = nullptr;
    detail::CudaCloud* cuda_cloud_ = nullptr;
    detail::CudaGlTexture* cloud_cuda_gl_ = nullptr;
    bool cloud_cuda_warned_ = false;

    detail::ColorFilterSettings color3DFilterSettings() const {
        detail::ColorFilterSettings s;
        s.decimation = filt_3d_color_decimation_;
        s.decimation_magnitude = filt_3d_color_decimation_magnitude_;
        return s;
    }
#endif

    // Worker-only centroid EMA state.
    float wcenter_x_ = 0, wcenter_y_ = 0, wcenter_z_ = 1.5f;
    std::atomic<bool> wcentroid_init_{false};

    // Post-processing filters. The UI writes and the worker reads; W-2 permits a race and applies changes next frame.
    // Depth filters work on disparity (see disparity_chain.hpp); one set per view.
    detail::DispFilterSettings filt2d_;
    detail::DispFilterSettings filt3d_;
    // Temporal history, private to the worker thread, one per view.
    cndcam::depthfilter::TemporalFilter temporal2d_;
    cndcam::depthfilter::TemporalFilter temporal3d_;
    // Last filter failure reported, so a bad state logs once rather than every frame.
    std::string filter_error_2d_, filter_error_3d_;

    // Color post-processing filters for the 2D color window.
    bool  filt_color_decimation_           = false;
    int   filt_color_decimation_magnitude_ = 2;

    // 3D-only color filters, independent of the 2D settings.
    bool  filt_3d_color_decimation_           = false;
    int   filt_3d_color_decimation_magnitude_ = 2;

    // 3D shader option, enabled by default. Lambert shading conveys surface relief, like rtabmap Lighting.
    bool  diffuse_lighting_ = true;

    // Per-panel pause state.
    bool  pause_color_ = false;
    bool  pause_depth_ = false;
    bool  pause_3d_    = false;

    // Measurement tool, owned by the main thread.
    bool  measure_mode_  = false;
    bool  mpt_a_valid_   = false;
    float mpt_a_x_ = 0, mpt_a_y_ = 0, mpt_a_z_ = 0;
    bool  mpt_b_valid_   = false;
    float mpt_b_x_ = 0, mpt_b_y_ = 0, mpt_b_z_ = 0;
    std::vector<float> xbuf_;
    std::vector<float> ybuf_;

    bool  hw_auto_exposure_ = true;
    int   hw_exposure_us_ = 8500;
    int   hw_gain_ = 16;
    int   hw_right_exposure_us_ = 8500;
    int   hw_right_gain_ = 16;
    bool  hw_auto_white_balance_ = true;
    int   hw_white_balance_kelvin_ = 4600;
    int   hw_power_line_frequency_ = 3;
    // Capture-mode list, cached because listing it means asking the backend to
    // re-enumerate the device. Refreshed when the panel opens, not per frame.

    HardwareControlRange hw_exposure_us_range_{1.0f, 33000.0f, 1.0f, 8500.0f};
    HardwareControlRange hw_gain_range_{0.0f, 248.0f, 1.0f, 16.0f};
    HardwareControlRange hw_white_balance_kelvin_range_{2800.0f, 6500.0f, 10.0f, 4600.0f};


    // Drawn only when the camera has something to put in it, so a camera with
    // no hardware controls does not show a tree node that opens onto nothing.
    bool hasSensorOptionControls() const {
        return hw_controls_.set_auto_exposure ||
               hw_controls_.set_exposure_us ||
               hw_controls_.set_gain ||
               hw_controls_.set_right_exposure_us ||
               hw_controls_.set_right_gain ||
               hw_controls_.set_auto_white_balance ||
               hw_controls_.set_white_balance_kelvin ||
               hw_controls_.set_power_line_frequency;
    }

    // Clamped, because a range is carried as float and an int control's bound
    // can exceed what a float represents exactly. A V4L2 driver that does not
    // constrain a control reports INT_MAX for it -- the eSP876's
    // exposure_time_absolute is one -- and 2147483647 becomes 2147483648.0f on
    // the way in, which is out of int range on the way back out. Casting that
    // is undefined, and in practice yields INT_MIN: the slider is then handed
    // min 1 and max -2147483648, inverted, so it pins the value at one end and
    // nothing the user drags moves.
    static int rangeIntBound(float value) {
        const float rounded = std::round(value);
        if (rounded <= static_cast<float>(std::numeric_limits<int>::min()))
            return std::numeric_limits<int>::min();
        if (rounded >= static_cast<float>(std::numeric_limits<int>::max()))
            return std::numeric_limits<int>::max();
        return static_cast<int>(rounded);
    }

    static int rangeMinInt(const HardwareControlRange& range) {
        return rangeIntBound(range.min);
    }

    static int rangeMaxInt(const HardwareControlRange& range) {
        return rangeIntBound(range.max);
    }

    static bool validRange(const HardwareControlRange& range) {
        return range.max > range.min;
    }

    bool sliderIntControl(const char* label, int& value, const HardwareControlRange& range) {
        const int min_v = rangeMinInt(range);
        const int max_v = rangeMaxInt(range);
        // Checked on the integers the slider will actually get, not on the
        // floats: rounding to int can collapse a range that looked valid.
        if (max_v <= min_v) return false;
        if (!validRange(range) || !ImGui::SliderInt(label, &value, min_v, max_v)) return false;
        const int step = std::max(1, static_cast<int>(std::round(range.step)));
        value = min_v + ((value - min_v + step / 2) / step) * step;
        value = std::max(min_v, std::min(value, max_v));
        return true;
    }

    bool sliderFloatControl(const char* label, float& value, const HardwareControlRange& range,
                            const char* format = "%.3f") {
        if (!validRange(range) || !ImGui::SliderFloat(label, &value, range.min, range.max, format)) return false;
        if (range.step > 0.0f) {
            value = range.min + std::round((value - range.min) / range.step) * range.step;
            value = std::max(range.min, std::min(value, range.max));
        }
        return true;
    }

    void drawColorHardwareControls(const char* id_suffix) {
        if (!hasSensorOptionControls())
            return;

        ImGui::PushID("color_hw");
        ImGui::PushID(id_suffix);
        if (!ImGui::TreeNode("HW Controls")) {
            ImGui::PopID();
            ImGui::PopID();
            return;
        }
        ImGui::Indent();

        if (hasSensorOptionControls() && ImGui::TreeNode("Sensor Options")) {
            // Read back every frame: the source may decline the request, or
            // turn the loop off itself, and the box should say so.
            if (hw_controls_.get_auto_exposure) hw_controls_.get_auto_exposure(hw_auto_exposure_);
            if (hw_controls_.set_auto_exposure &&
                ImGui::Checkbox("Auto Exposure##hw", &hw_auto_exposure_))
                hw_controls_.set_auto_exposure(hw_auto_exposure_);
            // While the camera's loop owns exposure and gain the sliders follow
            // it instead of fighting it: a drag would be overwritten at the next
            // commit, and one eye dragged alone would leave the pair apart.
            const bool auto_exposure_on = hw_controls_.set_auto_exposure && hw_auto_exposure_;
            // Read back only from a camera that publishes what its loop is
            // doing. One that does not returns the last value a slider wrote,
            // and showing that while the loop runs says the exposure is 28 when
            // it is whatever the camera decided -- a stale number is worse than
            // no number, because it looks live.
            const bool exposure_is_readable = !auto_exposure_on ||
                                              hw_controls_.exposure_tracks_auto;
            if (auto_exposure_on) {
                if (exposure_is_readable) {
                    if (hw_controls_.get_exposure_us)
                        hw_controls_.get_exposure_us(hw_exposure_us_);
                    if (hw_controls_.get_right_exposure_us)
                        hw_controls_.get_right_exposure_us(hw_right_exposure_us_);
                }
                if (hw_controls_.get_gain) hw_controls_.get_gain(hw_gain_);
                if (hw_controls_.get_right_gain) hw_controls_.get_right_gain(hw_right_gain_);
            }
            // A stereo pair gets one slider per eye; a single sensor keeps the
            // unqualified label so the common case reads no differently.
            const bool stereo_pair = hw_controls_.set_right_exposure_us ||
                                     hw_controls_.set_right_gain;
            if (!exposure_is_readable) {
                // The row stays, so the control does not appear and disappear
                // with the checkbox, but it says who owns the value instead of
                // showing one.
                if (hw_controls_.set_exposure_us)
                    ImGui::TextDisabled("%s  the camera's loop owns this",
                                        stereo_pair ? "Exposure(us) L" : "Exposure(us)");
                if (hw_controls_.set_right_exposure_us)
                    ImGui::TextDisabled("Exposure(us) R  the camera's loop owns this");
            } else {
                ImGui::BeginDisabled(auto_exposure_on);
                if (hw_controls_.set_exposure_us &&
                    sliderIntControl(stereo_pair ? "Exposure(us) L##hw" : "Exposure(us)##hw",
                                     hw_exposure_us_, hw_exposure_us_range_))
                    hw_controls_.set_exposure_us(hw_exposure_us_);
                if (hw_controls_.set_right_exposure_us &&
                    sliderIntControl("Exposure(us) R##hw", hw_right_exposure_us_,
                                     hw_exposure_us_range_))
                    hw_controls_.set_right_exposure_us(hw_right_exposure_us_);
                ImGui::EndDisabled();
            }
            ImGui::BeginDisabled(auto_exposure_on);
            if (hw_controls_.set_gain &&
                sliderIntControl(stereo_pair ? "Gain L##hw" : "Gain##hw", hw_gain_,
                                 hw_gain_range_))
                hw_controls_.set_gain(hw_gain_);
            if (hw_controls_.set_right_gain &&
                sliderIntControl("Gain R##hw", hw_right_gain_, hw_gain_range_))
                hw_controls_.set_right_gain(hw_right_gain_);
            ImGui::EndDisabled();
            // White balance, handled exactly as exposure is above, because it
            // is the same arrangement: an automatic control that owns a manual
            // one. Previously it was read once at setHardwareControls() and
            // never again, so the checkbox drifted away from the device, and
            // the slider stayed live under the automatic control -- where a
            // drag is reported "inactive" by the driver and silently dropped.
            if (hw_controls_.get_auto_white_balance)
                hw_controls_.get_auto_white_balance(hw_auto_white_balance_);
            if (hw_controls_.set_auto_white_balance &&
                ImGui::Checkbox("Auto White Balance##hw", &hw_auto_white_balance_))
                hw_controls_.set_auto_white_balance(hw_auto_white_balance_);
            const bool auto_wb_on = hw_controls_.set_auto_white_balance && hw_auto_white_balance_;
            const bool wb_is_readable = !auto_wb_on || hw_controls_.white_balance_tracks_auto;
            if (auto_wb_on && wb_is_readable && hw_controls_.get_white_balance_kelvin)
                hw_controls_.get_white_balance_kelvin(hw_white_balance_kelvin_);
            if (!wb_is_readable) {
                if (hw_controls_.set_white_balance_kelvin)
                    ImGui::TextDisabled("White Balance(K)  the camera's loop owns this");
            } else {
                ImGui::BeginDisabled(auto_wb_on);
                if (hw_controls_.set_white_balance_kelvin &&
                    sliderIntControl("White Balance(K)##hw", hw_white_balance_kelvin_,
                                     hw_white_balance_kelvin_range_))
                    hw_controls_.set_white_balance_kelvin(hw_white_balance_kelvin_);
                ImGui::EndDisabled();
            }
            if (hw_controls_.set_power_line_frequency) {
                static const char* kPowerLineLabels[] = {"Disabled", "50Hz", "60Hz", "Auto"};
                if (ImGui::Combo("Power Line##hw", &hw_power_line_frequency_,
                                 kPowerLineLabels, IM_ARRAYSIZE(kPowerLineLabels)))
                    hw_controls_.set_power_line_frequency(hw_power_line_frequency_);
            }
            ImGui::TreePop();
        }

        ImGui::Unindent();
        ImGui::TreePop();
        ImGui::PopID();
        ImGui::PopID();
    }

    void syncHardwareControlValues() {
        if (hw_controls_.get_exposure_us_range) hw_controls_.get_exposure_us_range(hw_exposure_us_range_);
        if (hw_controls_.get_gain_range) hw_controls_.get_gain_range(hw_gain_range_);
        if (hw_controls_.get_white_balance_kelvin_range)
            hw_controls_.get_white_balance_kelvin_range(hw_white_balance_kelvin_range_);

        if (hw_controls_.get_auto_exposure) hw_controls_.get_auto_exposure(hw_auto_exposure_);
        if (hw_controls_.get_exposure_us) hw_controls_.get_exposure_us(hw_exposure_us_);
        if (hw_controls_.get_gain) hw_controls_.get_gain(hw_gain_);
        if (hw_controls_.get_right_exposure_us)
            hw_controls_.get_right_exposure_us(hw_right_exposure_us_);
        if (hw_controls_.get_right_gain) hw_controls_.get_right_gain(hw_right_gain_);
        if (hw_controls_.get_auto_white_balance) hw_controls_.get_auto_white_balance(hw_auto_white_balance_);
        if (hw_controls_.get_white_balance_kelvin) hw_controls_.get_white_balance_kelvin(hw_white_balance_kelvin_);
        if (hw_controls_.get_power_line_frequency) hw_controls_.get_power_line_frequency(hw_power_line_frequency_);
        // No capture-mode read here. The panel stopped drawing one when the mode
        // left this section, and get_capture_mode() is an ioctl to the device
        // on every refresh -- worth nothing once the answer goes nowhere.
        // HardwareControls still carries the three callbacks, because the
        // bridge fills them and an application is free to build its own mode
        // UI from them, which is what cndcam-viewer's CND session does.
    }

    explicit Impl(const ViewerOptions& o) : opts(o) {
        canvas_.create(480, 640, CV_8UC3);
        depth_min_m_ = o.depth_min_m;
        depth_max_m_ = o.depth_max_m;
        filt2d_.threshold_min_m = static_cast<float>(o.depth_min_m);
        filt2d_.threshold_max_m = static_cast<float>(o.depth_max_m);
    }

    void ensureTexture(GLuint& texture) {
        if (texture != 0) return;
        glGenTextures(1, &texture);
        glBindTexture(GL_TEXTURE_2D, texture);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
        glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    }

    void uploadRGBA(GLuint& tex, int& tw, int& th, const cv::Mat& rgba) {
        ensureTexture(tex);
        glBindTexture(GL_TEXTURE_2D, tex);
        glPixelStorei(GL_UNPACK_ALIGNMENT, 1);
        if (rgba.cols != tw || rgba.rows != th) {
            glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, rgba.cols, rgba.rows, 0,
                         GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
            tw = rgba.cols; th = rgba.rows;
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
            // The device path draws into these textures too and keeps a size
            // of its own, which it gives the texture only when that changes.
            // A host frame of another size in between (the 3D view going from
            // a host cloud to a device one, or Preview falling back to the
            // host) would leave it writing its image into a texture of the
            // wrong size, which GL refuses, and the panel would freeze.
            if (&tex == &color_tex) detail::cudaGlTextureResized(color_cuda_gl_);
            else if (&tex == &depth_tex) detail::cudaGlTextureResized(depth_cuda_gl_);
            else if (&tex == &left_tex) detail::cudaGlTextureResized(left_cuda_gl_);
            else if (&tex == &right_tex) detail::cudaGlTextureResized(right_cuda_gl_);
            else if (&tex == &cloud_tex) detail::cudaGlTextureResized(cloud_cuda_gl_);
#endif
        } else {
            glTexSubImage2D(GL_TEXTURE_2D, 0, 0, 0, rgba.cols, rgba.rows,
                            GL_RGBA, GL_UNSIGNED_BYTE, rgba.data);
        }
    }

    // A status strip along the bottom of a view, where the 3D view already
    // keeps its own one. The foreground draw list rather than a window: a
    // window falls behind a panel the moment that panel is clicked, and
    // numbers that disappear on a click are not much use to read.
    void drawInfoOverlay(const std::vector<std::string>& lines, float view_x, float view_y,
                         float view_w, float view_h) {
        if (lines.empty()) return;
        ImDrawList* draw = ImGui::GetForegroundDrawList();
        const float pad = 6.0f;
        const float line_h = ImGui::GetTextLineHeightWithSpacing();
        const float strip_h = line_h * static_cast<float>(lines.size()) + 2.0f * pad;
        const ImVec2 origin(view_x, view_y + view_h - strip_h);
        draw->AddRectFilled(origin, ImVec2(view_x + view_w, origin.y + strip_h),
                            IM_COL32(0, 0, 0, 170));
        for (size_t i = 0; i < lines.size(); ++i) {
            draw->AddText(ImVec2(origin.x + 10.0f, origin.y + pad + line_h * static_cast<float>(i)),
                          IM_COL32(215, 215, 215, 255), lines[i].c_str());
        }
    }

    // The Log strip's text: a line per section, its [Title] and then its rows
    // side by side, a row's details in brackets after its value.
    static std::vector<std::string> logLines(const std::vector<InfoSection>& sections) {
        const auto rowText = [](const InfoRow& row) {
            // A section with one value has no label for it: [Temperature]  41.5 C.
            std::string text = row.label.empty() ? row.value : row.label + " " + row.value;
            for (size_t i = 0; i < row.details.size(); ++i) {
                text += i == 0 ? " (" : " / ";
                text += row.details[i].label + " " + row.details[i].value;
            }
            if (!row.details.empty()) text += ")";
            return text;
        };
        std::vector<std::string> lines;
        for (const InfoSection& section : sections) {
            if (section.rows.empty()) continue;
            std::string text = "[" + section.title + "]";
            for (const InfoRow& row : section.rows) text += "  " + rowText(row);
            lines.push_back(std::move(text));
        }
        return lines;
    }

    static float logStripHeight(size_t lines) {
        if (lines == 0) return 0.0f;
        return ImGui::GetFrameHeight() + 2.0f * ImGui::GetStyle().WindowPadding.y +
               ImGui::GetTextLineHeightWithSpacing() * static_cast<float>(lines);
    }

    static void drawLogStrip(const std::vector<std::string>& lines, float x, float y, float w,
                             float h) {
        ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(w, h), ImGuiCond_Always);
        // The title bar in the blue of the Controls panel's section headers,
        // focused or not, so the strip reads as one block apart from the views
        // above it; the text under it stays on the usual background. The
        // theme's header colour is translucent and those bars are seen over the
        // window background, so it is laid over that here to come out the same.
        const ImVec4 bg = ImGui::GetStyleColorVec4(ImGuiCol_WindowBg);
        const ImVec4 hd = ImGui::GetStyleColorVec4(ImGuiCol_Header);
        const auto over = [&](float h_c, float b_c) { return h_c * hd.w + b_c * (1.0f - hd.w); };
        const ImVec4 blue(over(hd.x, bg.x), over(hd.y, bg.y), over(hd.z, bg.z), 1.0f);
        ImGui::PushStyleColor(ImGuiCol_TitleBg, blue);
        ImGui::PushStyleColor(ImGuiCol_TitleBgActive, blue);
        ImGui::Begin("Log", nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse);
        for (const std::string& line : lines) ImGui::TextUnformatted(line.c_str());
        ImGui::End();
        ImGui::PopStyleColor(2);
    }

    void drawImagePanel(const char* title, GLuint tex, int w, int h, bool present,
                        const cv::Mat* hover_depth = nullptr, double depth_scale = 0.001,
                        bool grid = false, float pair_split = 0.0f,
                        const float* roi_frac = nullptr,
                        const std::function<void(float, float)>& on_roi_drag = {}) {
        ImGui::Begin(title, nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoCollapse);
        ImGui::Separator();
        if (present && tex != 0) {
            ImVec2 avail = ImGui::GetContentRegionAvail();
            float scale = (w > 0 && h > 0)
                ? std::min(avail.x / (float)w, avail.y / (float)h) : 1.0f;
            if (scale <= 0.0f) scale = 1.0f;
            const ImVec2 image_size(w * scale, h * scale);
            const float offset_x = std::max(0.0f, (avail.x - image_size.x) * 0.5f);
            const float offset_y = std::max(0.0f, (avail.y - image_size.y) * 0.5f);
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + offset_x);
            ImGui::SetCursorPosY(ImGui::GetCursorPosY() + offset_y);
            ImGui::Image((ImTextureID)(intptr_t)tex, image_size);
            if (on_roi_drag) {
                // A press on the picture starts a drag; while the button is
                // held the ROI's centre follows the pointer, as fractions of
                // the picture, even once the pointer leaves it.
                if (ImGui::IsItemHovered() && ImGui::IsMouseClicked(ImGuiMouseButton_Left))
                    roi_dragging_ = true;
                if (roi_dragging_ && image_size.x > 0.0f && image_size.y > 0.0f) {
                    const ImVec2 lo = ImGui::GetItemRectMin();
                    const ImVec2 m = ImGui::GetMousePos();
                    on_roi_drag(std::clamp((m.x - lo.x) / image_size.x, 0.0f, 1.0f),
                                std::clamp((m.y - lo.y) / image_size.y, 0.0f, 1.0f));
                }
            }
            if (roi_frac) {
                // {x0, y0, x1, y1} as fractions of the picture.
                const ImVec2 lo = ImGui::GetItemRectMin();
                const ImVec2 hi = ImGui::GetItemRectMax();
                const float sx = hi.x - lo.x, sy = hi.y - lo.y;
                ImGui::GetWindowDrawList()->AddRect(
                    ImVec2(lo.x + sx * roi_frac[0], lo.y + sy * roi_frac[1]),
                    ImVec2(lo.x + sx * roi_frac[2], lo.y + sy * roi_frac[3]),
                    IM_COL32(255, 255, 0, 255), 0.0f, 0, 2.0f);
            }
            if (grid && grid_on_) {
                // Equal cells over the picture itself, not the panel around
                // it, so the lines cut the image into thirds (or halves,
                // quarters) whatever the window's shape. A side-by-side pair
                // gets a grid per eye, split where the second eye starts.
                const int cells = 2 + std::clamp(grid_mode_, 0, 2);
                const ImVec2 lo = ImGui::GetItemRectMin();
                const ImVec2 hi = ImGui::GetItemRectMax();
                ImDrawList* draw = ImGui::GetWindowDrawList();
                const ImU32 colour = IM_COL32(255, 255, 255, 160);
                const auto drawGrid = [&](float x0, float x1) {
                    for (int i = 1; i < cells; ++i) {
                        const float x = x0 + (x1 - x0) * i / cells;
                        const float y = lo.y + (hi.y - lo.y) * i / cells;
                        draw->AddLine(ImVec2(x, lo.y), ImVec2(x, hi.y), colour, 1.0f);
                        draw->AddLine(ImVec2(x0, y), ImVec2(x1, y), colour, 1.0f);
                    }
                };
                const float split = pair_split;
                if (split > 0.0f && split < 1.0f) {
                    const float mid = lo.x + (hi.x - lo.x) * split;
                    drawGrid(lo.x, mid);
                    drawGrid(mid, hi.x);
                    draw->AddLine(ImVec2(mid, lo.y), ImVec2(mid, hi.y), colour, 2.0f);
                } else {
                    drawGrid(lo.x, hi.x);
                }
            }
            if (hover_depth && !hover_depth->empty() &&
                hover_depth->type() == CV_16UC1 && ImGui::IsItemHovered()) {
                const ImVec2 mouse = ImGui::GetMousePos();
                const ImVec2 image_min = ImGui::GetItemRectMin();
                const float local_x = mouse.x - image_min.x;
                const float local_y = mouse.y - image_min.y;
                const int px = std::clamp(
                    static_cast<int>(local_x * hover_depth->cols / image_size.x),
                    0, hover_depth->cols - 1);
                const int py = std::clamp(
                    static_cast<int>(local_y * hover_depth->rows / image_size.y),
                    0, hover_depth->rows - 1);
                const uint16_t raw = hover_depth->ptr<uint16_t>(py)[px];
                if (raw != 0) {
                    ImGui::SetTooltip("Distance: %.3f m\nPixel: (%d, %d)",
                                      raw * depth_scale, px, py);
                } else {
                    ImGui::SetTooltip("Distance: invalid\nPixel: (%d, %d)", px, py);
                }
            }
        } else {
            ImGui::TextUnformatted("(no frame)");
        }
        ImGui::End();
    }

    static constexpr const char* kAboutPopup = "About##cndcam_about";

    // A round (i), frame-high, at the cursor. The default font has no such
    // glyph, so it is drawn.
    bool aboutButton() {
        const float h = ImGui::GetFrameHeight();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const bool pressed = ImGui::InvisibleButton("##about", ImVec2(h, h));
        const bool hovered = ImGui::IsItemHovered();
        const ImU32 col = ImGui::GetColorU32(hovered ? ImGuiCol_Text : ImGuiCol_TextDisabled);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 c(p.x + h * 0.5f, p.y + h * 0.5f);
        dl->AddCircle(c, h * 0.36f, col, 0, 1.5f);
        const ImVec2 ts = ImGui::CalcTextSize("i");
        dl->AddText(ImVec2(c.x - ts.x * 0.5f, c.y - ts.y * 0.5f), col, "i");
        if (hovered) ImGui::SetTooltip("About");
        return pressed;
    }

    std::string aboutText(const std::vector<InfoSection>& sections) const {
        std::string t = about_.title;
        if (!about_.subtitle.empty()) t += " " + about_.subtitle;
        t += "\n";
        for (const InfoSection& s : sections) {
            t += "\n[" + s.title + "]\n";
            for (const InfoRow& r : s.rows) t += r.label + ": " + r.value + "\n";
        }
        if (!about_.footer.empty()) t += "\n" + about_.footer + "\n";
        return t;
    }

    // The Validation view's figures at (x, y), w wide; returns the height it took.
    float drawValidationPanel(float x, float y, float w) {
        const ImGuiStyle& st = ImGui::GetStyle();
        const float row = ImGui::GetTextLineHeightWithSpacing() + st.CellPadding.y * 2.0f;
        const float h = ImGui::GetFrameHeight() + st.WindowPadding.y * 2.0f + row * 7.0f + 4.0f;
        ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(w, h), ImGuiCond_Always);
        ImGui::Begin("Validation", nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar);
        const detail::LiveValidationResult r = validation_.result();
        const bool have_gt = validation_.groundTruth() > 0.0;
        // Shown with or without depth, as cndcam-validation's Live tab does.
        char temp_text[32] = "-";
        if (!std::isnan(module_temp_c_))
            std::snprintf(temp_text, sizeof(temp_text), "%.1f C", module_temp_c_);
        // Every move starts the figures over, so while the box is dragged
        // there are none to show; one line instead of a flickering table.
        if (roi_dragging_) {
            ImGui::TextDisabled("moving ROI: measured again on release");
            ImGui::End();
            return h;
        }
        if (!r.valid) {
            ImGui::TextDisabled("waiting for depth");
            ImGui::Text("Module temperature  %s", temp_text);
            ImGui::End();
            return h;
        }
        const bool gated = r.fill_rate < detail::LiveValidation::kNoiseMinFill;
        const ImVec4 warn(1.0f, 0.6f, 0.2f, 1.0f);
        char buf[64];
        const auto rowOut = [&](const char* label, const char* value, bool is_warn) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            ImGui::TextUnformatted(label);
            ImGui::TableNextColumn();
            if (is_warn) ImGui::TextColored(warn, "%s", value);
            else ImGui::TextUnformatted(value);
        };
        if (ImGui::BeginTable("##validation", 2, ImGuiTableFlags_SizingFixedFit |
                                                     ImGuiTableFlags_RowBg)) {
            ImGui::TableSetupColumn("##k", ImGuiTableColumnFlags_WidthFixed, 160.0f);
            ImGui::TableSetupColumn("##v", ImGuiTableColumnFlags_WidthFixed, 240.0f);
            if (r.roi_centred)
                std::snprintf(buf, sizeof(buf), "%d %% %dx%d, center", r.roi_percent,
                              r.roi_w, r.roi_h);
            else
                std::snprintf(buf, sizeof(buf), "%d %% %dx%d at (%d, %d)", r.roi_percent,
                              r.roi_w, r.roi_h, r.roi_x + r.roi_w / 2, r.roi_y + r.roi_h / 2);
            rowOut("ROI", buf, false);
            std::snprintf(buf, sizeof(buf), "%.2f %%", r.fill_rate * 100.0);
            rowOut("Fill rate", buf, gated);
            if (!have_gt) {
                rowOut("Z accuracy (median)", "set GT", false);
                rowOut("Z accuracy (MAE)", "set GT", false);
                rowOut("Spatial noise", "set GT", false);
                rowOut("Temporal noise", "set GT", false);
            } else {
                std::snprintf(buf, sizeof(buf), "%.2f %%", r.z_accuracy_pct);
                rowOut("Z accuracy (median)", buf, false);
                std::snprintf(buf, sizeof(buf), "%.2f %%", r.z_accuracy_mae_pct);
                rowOut("Z accuracy (MAE)", buf, false);
                if (gated) {
                    rowOut("Spatial noise", "N/A (fill < 95%)", false);
                } else {
                    std::snprintf(buf, sizeof(buf), "%.2f %%", r.spatial_pct);
                    rowOut("Spatial noise", buf, false);
                }
                if (r.temporal_frames == 0) {
                    rowOut("Temporal noise", "collecting...", false);
                } else if (gated) {
                    rowOut("Temporal noise", "N/A (fill < 95%)", false);
                } else {
                    std::snprintf(buf, sizeof(buf), "%.2f %%", r.temporal_pct);
                    rowOut("Temporal noise", buf, false);
                }
            }
            rowOut("Module temperature", temp_text, false);
            ImGui::EndTable();
        }
        ImGui::End();
        return h;
    }

    // The Sparse view's panel at (x, y), w wide; returns the height it took.
    // Laid out like the chip vendor's Sparse Mode tab: per row the name, the
    // minimum, the slider with its value above, the maximum; Enable, Reset,
    // Save and Factory Reset in a column to the right.
    float drawSparsePanel(float x, float y, float w, float max_h) {
        SparseModeControls& c = sparse_;
        const ImGuiStyle& st = ImGui::GetStyle();
        const float line = ImGui::GetTextLineHeight();
        const float frame = ImGui::GetFrameHeight();
        const float row_h = line + frame + st.ItemSpacing.y * 1.5f;
        const int n = static_cast<int>(c.sliders.size());
        const float title_h = ImGui::GetFrameHeight();
        const float want_h = title_h + st.WindowPadding.y * 2.0f + n * row_h;
        const float h = std::min(want_h, max_h);
        ImGui::SetNextWindowPos(ImVec2(x, y), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(w, h), ImGuiCond_Always);
        ImGui::Begin("Sparse Mode", nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoCollapse);

        float label_w = 0.0f;
        for (const auto& sl : c.sliders)
            label_w = std::max(label_w, ImGui::CalcTextSize(sl.label.c_str()).x);
        label_w += 32.0f;
        const float num_w = ImGui::CalcTextSize("0000").x;
        const float button_w =
            std::max(84.0f, ImGui::CalcTextSize("Factory Reset").x + st.FramePadding.x * 2.0f);
        const float slider_w = std::clamp(w - label_w - num_w * 2.0f - button_w - 96.0f,
                                          120.0f, 320.0f);
        const ImVec2 origin = ImGui::GetCursorPos();
        const float min_x = origin.x + label_w;
        const float slider_x = min_x + num_w + 8.0f;
        const float max_x = slider_x + slider_w + 8.0f;
        const float side_x = max_x + num_w + 24.0f;
        const float text_dy = (frame - line) * 0.5f;

        const auto note = [&](const char* text) {
            sparse_note_ = text;
            sparse_note_at_ = ImGui::GetTime();
        };
        const auto take = [&](const std::vector<int>& values) {
            if (values.size() != c.sliders.size()) return;
            for (int i = 0; i < n; ++i)
                c.sliders[i].value = std::clamp(values[i], c.sliders[i].min, c.sliders[i].max);
        };
        const auto values = [&] {
            std::vector<int> v;
            for (const auto& sl : c.sliders) v.push_back(sl.value);
            return v;
        };

        for (int i = 0; i < n; ++i) {
            SparseModeControls::Slider& sl = c.sliders[i];
            const float y0 = origin.y + i * row_h;
            const float y1 = y0 + line + 1.0f;
            const std::string value = std::to_string(sl.value);
            const std::string lo = std::to_string(sl.min);
            ImGui::SetCursorPos(ImVec2(
                slider_x + (slider_w - ImGui::CalcTextSize(value.c_str()).x) * 0.5f, y0));
            ImGui::TextUnformatted(value.c_str());
            ImGui::SetCursorPos(ImVec2(origin.x, y1 + text_dy));
            ImGui::TextUnformatted(sl.label.c_str());
            ImGui::SetCursorPos(ImVec2(min_x + num_w - ImGui::CalcTextSize(lo.c_str()).x, y1 + text_dy));
            ImGui::TextUnformatted(lo.c_str());
            ImGui::SetCursorPos(ImVec2(slider_x, y1));
            ImGui::SetNextItemWidth(slider_w);
            ImGui::BeginDisabled(!c.enabled);
            int v = sl.value;
            const std::string id = "##sparse" + std::to_string(i);
            if (ImGui::SliderInt(id.c_str(), &v, sl.min, sl.max, " ") && v != sl.value) {
                const auto on_change = c.on_change;
                if (!on_change || on_change(i, v)) sl.value = v;
                else note("Failed");
            }
            ImGui::EndDisabled();
            ImGui::SetCursorPos(ImVec2(max_x, y1 + text_dy));
            ImGui::Text("%d", sl.max);

            // The side column, against the first three rows.
            if (i == 0) {
                ImGui::SetCursorPos(ImVec2(side_x, y1));
                bool on = c.enabled;
                if (ImGui::Checkbox("Enable", &on)) {
                    std::vector<int> applied;
                    const auto on_enable = c.on_enable;
                    if (on_enable && on_enable(on, applied)) {
                        c.enabled = on;
                        take(applied);
                    } else {
                        note("Failed");
                    }
                }
            } else if (i == 1) {
                ImGui::SetCursorPos(ImVec2(side_x, y1));
                ImGui::BeginDisabled(!c.enabled);
                if (ImGui::Button("Reset", ImVec2(button_w, 0.0f))) {
                    std::vector<int> saved;
                    const auto on_reset = c.on_reset;
                    if (on_reset && on_reset(saved)) take(saved);
                    else note("Failed");
                }
                ImGui::EndDisabled();
            } else if (i == 2) {
                ImGui::SetCursorPos(ImVec2(side_x, y1));
                ImGui::BeginDisabled(!c.enabled);
                if (ImGui::Button("Save", ImVec2(button_w, 0.0f))) {
                    const auto on_save = c.on_save;
                    note(on_save && on_save(values()) ? "Saved" : "Save failed");
                }
                ImGui::EndDisabled();
            } else if (i == 3 && c.on_factory_reset) {
                ImGui::SetCursorPos(ImVec2(side_x, y1));
                ImGui::BeginDisabled(!c.enabled);
                if (ImGui::Button("Factory Reset", ImVec2(button_w, 0.0f))) {
                    std::vector<int> defaults;
                    const auto on_factory_reset = c.on_factory_reset;
                    if (on_factory_reset && on_factory_reset(defaults)) take(defaults);
                    else note("Failed");
                }
                ImGui::EndDisabled();
            } else if (i == 4 && sparse_note_at_ >= 0.0) {
                if (ImGui::GetTime() - sparse_note_at_ < 2.0) {
                    ImGui::SetCursorPos(ImVec2(side_x, y1 + text_dy));
                    ImGui::TextDisabled("%s", sparse_note_.c_str());
                } else {
                    sparse_note_at_ = -1.0;
                }
            }
        }
        ImGui::End();
        return h;
    }

    void drawAboutPopup() {
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(vp->GetCenter(), ImGuiCond_Appearing, ImVec2(0.5f, 0.5f));
        bool open = true;
        if (!ImGui::BeginPopupModal(kAboutPopup, &open,
                                    ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoSavedSettings))
            return;
        ImGui::SetWindowFontScale(1.35f);
        ImGui::TextUnformatted(about_.title.c_str());
        ImGui::SetWindowFontScale(1.0f);
        if (!about_.subtitle.empty()) ImGui::TextDisabled("%s", about_.subtitle.c_str());

        const std::vector<InfoSection>& sections = about_.sections;
        for (const InfoSection& s : sections) {
            ImGui::Spacing();
            ImGui::SeparatorText(s.title.c_str());
            if (ImGui::BeginTable(s.title.c_str(), 2, ImGuiTableFlags_SizingFixedFit)) {
                for (const InfoRow& r : s.rows) {
                    ImGui::TableNextRow();
                    ImGui::TableSetColumnIndex(0);
                    ImGui::TextDisabled("%s", r.label.c_str());
                    ImGui::TableSetColumnIndex(1);
                    ImGui::TextUnformatted(r.value.empty() ? "-" : r.value.c_str());
                }
                ImGui::EndTable();
            }
        }
        if (!about_.footer.empty()) {
            ImGui::Spacing();
            ImGui::Separator();
            ImGui::TextDisabled("%s", about_.footer.c_str());
        }

        ImGui::Spacing();
        if (ImGui::Button("Copy")) {
            ImGui::SetClipboardText(aboutText(sections).c_str());
            about_copied_at_ = ImGui::GetTime();
        }
        if (about_copied_at_ >= 0.0 && ImGui::GetTime() - about_copied_at_ < 2.0) {
            ImGui::SameLine();
            ImGui::TextDisabled("Copied");
        }
        ImGui::SameLine();
        if (ImGui::Button("Close") || ImGui::IsKeyPressed(ImGuiKey_Escape)) open = false;
        if (!open) {
            about_copied_at_ = -1.0;
            ImGui::CloseCurrentPopup();
        }
        ImGui::EndPopup();
    }

    // The toolbar with a session bar. First row: the sessions, then what the
    // view on screen offers of its own (3D: Reset, Diffuse, Measure, colour;
    // Calibration: its toolbar). Second row: the view tabs, and at the right
    // the status line, Pause and -- off the 3D view -- Grid.
    void drawSessionToolbar(bool calib_available) {
        SessionBar& bar = session_bar_;
        const auto selectedButton = [](const char* label, bool selected, ImVec2 size = ImVec2(0, 0)) {
            if (selected) {
                ImGui::PushStyleColor(ImGuiCol_Button, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
                ImGui::PushStyleColor(ImGuiCol_ButtonHovered, ImGui::GetStyleColorVec4(ImGuiCol_ButtonActive));
            }
            const bool pressed = ImGui::Button(label, size);
            if (selected) ImGui::PopStyleColor(2);
            return pressed;
        };

        // Row 1: the view tabs on the left, the status and the session
        // buttons at the top right. Row 2: a strip in the selected tab's colour
        // holding the selected view's own tools, so tab and strip read as one
        // surface, as an editor's tab and its content do.
        const ImGuiStyle& st = ImGui::GetStyle();
        const ImVec2 row1 = ImGui::GetCursorPos();

        // Status and session buttons, measured from the right edge. A session
        // press is handed over after the toolbar is drawn: the callback may
        // replace the bar being walked.
        const float session_btn_w = 64.0f;
        const int n_sessions = static_cast<int>(bar.sessions.size());
        const float sessions_w = n_sessions * session_btn_w + std::max(0, n_sessions - 1) * 2.0f;
        const float status_w = status_text_.empty() ? 0.0f
                                                    : ImGui::CalcTextSize(status_text_.c_str()).x + 16.0f;
        const bool has_about = !about_.title.empty();
        const float about_w = has_about ? ImGui::GetFrameHeight() + 6.0f : 0.0f;
        const float right_x = ImGui::GetWindowContentRegionMax().x - sessions_w - status_w - about_w;
        ImGui::SetCursorPos(ImVec2(std::max(row1.x + 420.0f, right_x), row1.y));
        if (!status_text_.empty()) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextDisabled("%s", status_text_.c_str());
            ImGui::SameLine(0.0f, 16.0f);
        }
        int picked = -1;
        for (int i = 0; i < n_sessions; ++i) {
            if (i > 0) ImGui::SameLine(0.0f, 2.0f);
            const bool enabled = !calib_busy_ && (!bar.session_enabled || bar.session_enabled(i));
            ImGui::BeginDisabled(!enabled);
            ImGui::PushID(5000 + i);
            if (selectedButton(bar.sessions[i].c_str(), i == bar.current, ImVec2(session_btn_w, 0.0f)) &&
                i != bar.current)
                picked = i;
            ImGui::PopID();
            ImGui::EndDisabled();
        }
        if (has_about) {
            ImGui::SameLine(0.0f, 6.0f);
            if (aboutButton()) ImGui::OpenPopup(kAboutPopup);
            drawAboutPopup();
        }

        // The tabs. One with nothing to show is drawn disabled, and the view
        // leaves it for the first one that has something.
        const bool en_preview = bar.tab_preview &&
            (bar.preview_enabled ? bar.preview_enabled() : stereo_supplied_.load());
        const bool en_2d = !bar.view2d_enabled || bar.view2d_enabled();
        const bool en_3d = bar.tab_3d && opts.show_3d &&
            (bar.view3d_enabled ? bar.view3d_enabled() : depth_supplied_.load());
        const bool en_sparse = bar.tab_sparse;
        const bool en_calib = bar.tab_calibration && calib_available &&
            (!bar.calibration_enabled || bar.calibration_enabled());
        const bool en_validation = bar.tab_validation && depth_supplied_.load();
        const auto enabledFor = [&](ViewMode m) {
            switch (m) {
                case ViewMode::Preview:     return en_preview;
                case ViewMode::View2D:      return en_2d;
                case ViewMode::View3D:      return en_3d;
                case ViewMode::Sparse:      return en_sparse;
                case ViewMode::Calibration: return en_calib;
                case ViewMode::Validation:  return en_validation;
            }
            return false;
        };
        if (!enabledFor(view_mode_.load()))
            view_mode_ = en_2d ? ViewMode::View2D : en_preview ? ViewMode::Preview : ViewMode::View2D;

        // The bar keeps its own selection, so a view set from outside
        // (setCurrentView, a disabled tab's fallback) is handed to it with
        // SetSelected, and the bar's answer that frame is not taken as a click.
        struct Tab { const char* label; ViewMode mode; bool shown; };
        const Tab tabs[] = {
            {"Preview", ViewMode::Preview, bar.tab_preview},
            {"2D", ViewMode::View2D, true},
            {"3D", ViewMode::View3D, bar.tab_3d},
            {"Sparse", ViewMode::Sparse, bar.tab_sparse},
            {"Calibration", ViewMode::Calibration, bar.tab_calibration},
            {"Validation", ViewMode::Validation, bar.tab_validation},
        };
        const ViewMode want = view_mode_.load();
        const bool force = tab_bar_mode_ != static_cast<int>(want);
        const ImVec4 tab_sel(0.20f, 0.22f, 0.25f, 1.00f);
        const ImVec4 tab_idle(0.09f, 0.09f, 0.10f, 1.00f);
        const ImVec4 tab_hover(0.15f, 0.16f, 0.18f, 1.00f);
        const ImVec4 overline(0.26f, 0.59f, 0.98f, 1.00f);
        ImGui::PushStyleColor(ImGuiCol_Tab, tab_idle);
        ImGui::PushStyleColor(ImGuiCol_TabDimmed, tab_idle);
        ImGui::PushStyleColor(ImGuiCol_TabHovered, tab_hover);
        ImGui::PushStyleColor(ImGuiCol_TabSelected, tab_sel);
        ImGui::PushStyleColor(ImGuiCol_TabDimmedSelected, tab_sel);
        ImGui::PushStyleColor(ImGuiCol_TabSelectedOverline, overline);
        ImGui::PushStyleColor(ImGuiCol_TabDimmedSelectedOverline, overline);
        ImGui::PushStyleVar(ImGuiStyleVar_TabRounding, 0.0f);
        ImGui::PushStyleVar(ImGuiStyleVar_ItemInnerSpacing, ImVec2(1.0f, st.ItemInnerSpacing.y));
        ImGui::SetCursorPos(row1);
        ViewMode shown_mode = want;
        if (ImGui::BeginTabBar("##view_tabs", ImGuiTabBarFlags_DrawSelectedOverline |
                                              ImGuiTabBarFlags_FittingPolicyScroll)) {
            for (const Tab& t : tabs) {
                if (!t.shown) continue;
                ImGuiTabItemFlags flags = ImGuiTabItemFlags_NoCloseWithMiddleMouseButton |
                                          ImGuiTabItemFlags_NoReorder;
                if (force && t.mode == want) flags |= ImGuiTabItemFlags_SetSelected;
                ImGui::PushStyleColor(ImGuiCol_Text, ImGui::GetStyleColorVec4(
                    t.mode == want ? ImGuiCol_Text : ImGuiCol_TextDisabled));
                ImGui::BeginDisabled(calib_busy_ || !enabledFor(t.mode));
                ImGui::SetNextItemWidth(
                    (t.mode == ViewMode::Calibration || t.mode == ViewMode::Validation) ? 100.0f : 76.0f);
                if (ImGui::BeginTabItem(t.label, nullptr, flags)) {
                    shown_mode = t.mode;
                    ImGui::EndTabItem();
                }
                ImGui::EndDisabled();
                ImGui::PopStyleColor();
            }
            ImGui::EndTabBar();
        }
        ImGui::PopStyleVar(2);
        ImGui::PopStyleColor(7);
        if (!force && shown_mode != want && enabledFor(shown_mode)) view_mode_ = shown_mode;
        // A SetSelected lands on the bar's next layout; until the bar shows the
        // wanted tab, it keeps being asked.
        tab_bar_mode_ = static_cast<int>(shown_mode);

        // Row 2: the strip, from under the tab bar to the window's bottom edge,
        // and the view's tools centred in it.
        const float strip_top = ImGui::GetCursorScreenPos().y - st.ItemSpacing.y;
        const ImVec2 win_pos = ImGui::GetWindowPos();
        const float win_bottom = win_pos.y + ImGui::GetWindowHeight();
        ImGui::GetWindowDrawList()->AddRectFilled(ImVec2(win_pos.x, strip_top),
                                                  ImVec2(win_pos.x + ImGui::GetWindowWidth(), win_bottom),
                                                  ImGui::GetColorU32(tab_sel));
        ImGui::SetCursorScreenPos(ImVec2(ImGui::GetCursorScreenPos().x,
            strip_top + std::max(0.0f, (win_bottom - strip_top - ImGui::GetFrameHeight()) * 0.5f)));

        const ViewMode mode = view_mode_.load();
        const bool on_3d = mode == ViewMode::View3D;
        const bool on_pictures = mode == ViewMode::View2D || mode == ViewMode::Preview;
        if (on_3d || on_pictures) {
            const bool paused = on_3d ? pause_3d_ : (pause_color_ && pause_depth_);
            if (ImGui::Button(paused ? "Resume" : "Pause", ImVec2(64.0f, 0.0f))) {
                if (on_3d) {
                    pause_3d_ = !pause_3d_;
                } else {
                    pause_color_ = !paused;
                    pause_depth_ = !paused;
                }
            }
        }
        if (on_pictures) {
            ImGui::SameLine(0.0f, 16.0f);
            ImGui::Checkbox("Grid", &grid_on_);
            ImGui::SameLine();
            static const char* kGridModes[] = {"2x2", "3x3", "4x4"};
            ImGui::SetNextItemWidth(70.0f);
            ImGui::Combo("##grid_mode", &grid_mode_, kGridModes, IM_ARRAYSIZE(kGridModes));
        } else if (on_3d) {
            ImGui::SameLine(0.0f, 16.0f);
            if (ImGui::Button("Reset")) reset3DView();
            ImGui::SameLine();
            if (!stereo_cloud_ && ImGui::Checkbox("Diffuse", &diffuse_lighting_)) view_dirty_ = true;
            ImGui::SameLine();
            if (ImGui::Checkbox("Measure", &measure_mode_)) {
                if (!measure_mode_) {
                    mpt_a_valid_ = mpt_b_valid_ = false;
                    view_dirty_ = true;
                }
            }
            if (measure_mode_) {
                ImGui::SameLine();
                if (ImGui::SmallButton("Clear measure")) {
                    mpt_a_valid_ = mpt_b_valid_ = false;
                    view_dirty_ = true;
                }
            }
            ImGui::SameLine();
            static const char* kColorModes[] = {"Color", "Depth"};
            ImGui::SetNextItemWidth(110.0f);
            if (ImGui::Combo("##color_mode", &displayedCloudColorMode(), kColorModes,
                             IM_ARRAYSIZE(kColorModes)))
                view_dirty_ = true;
        } else if (mode == ViewMode::Calibration) {
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
            calib_view_->drawToolbar();
#endif
        } else if (mode == ViewMode::Validation) {
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted("GT");
            ImGui::SameLine();
            double gt = validation_.groundTruth();
            ImGui::SetNextItemWidth(110.0f);
            if (ImGui::InputDouble("m##validation_gt", &gt, 0.0, 0.0, "%.3f")) {
                validation_.setGroundTruth(std::max(0.0, gt));
                validation_.reset();
            }
            // ROI size: each side as a percentage of the frame's, centred.
            ImGui::SameLine();
            ImGui::TextUnformatted("ROI");
            ImGui::SameLine();
            const int roi_pct = validation_.roiPercent();
            char roi_label[16];
            std::snprintf(roi_label, sizeof(roi_label), "%d %%", roi_pct);
            ImGui::SetNextItemWidth(80.0f);
            if (ImGui::BeginCombo("##validation_roi", roi_label)) {
                for (int p : detail::LiveValidation::kRoiPresets) {
                    std::snprintf(roi_label, sizeof(roi_label), "%d %%", p);
                    if (ImGui::Selectable(roi_label, p == roi_pct)) validation_.setRoiPercent(p);
                    if (p == roi_pct) ImGui::SetItemDefaultFocus();
                }
                ImGui::EndCombo();
            }
            // Drag the box on the picture to move it; this puts it back.
            ImGui::SameLine();
            ImGui::BeginDisabled(validation_.roiCentred());
            if (ImGui::Button("Center##validation_roi")) validation_.centreRoi();
            ImGui::EndDisabled();
        }

        // A press either switches at once or asks first. The box is modal, so
        // nothing else in the window takes a click until it is answered.
        if (picked >= 0) {
            const std::string ask = bar.confirm_switch ? bar.confirm_switch() : std::string();
            if (ask.empty()) {
                auto on_select = bar.on_select;   // the call may replace the bar
                if (on_select) on_select(picked);
            } else {
                confirm_pick_ = picked;
                confirm_text_ = ask;
                ImGui::OpenPopup("Switch session");
            }
        }
        if (ImGui::BeginPopupModal("Switch session", nullptr, ImGuiWindowFlags_AlwaysAutoResize)) {
            ImGui::TextUnformatted(confirm_text_.c_str());
            ImGui::Spacing();
            const int pick = confirm_pick_;
            bool go = false;
            if (ImGui::Button("OK", ImVec2(96.0f, 0.0f))) { go = true; ImGui::CloseCurrentPopup(); }
            ImGui::SameLine();
            if (ImGui::Button("Cancel", ImVec2(96.0f, 0.0f))) ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
            if (go && pick >= 0) {
                confirm_pick_ = -1;
                auto on_select = session_bar_.on_select;
                if (on_select) on_select(pick);
            }
        }
    }

    // The post-processing settings as a fresh window has them, Threshold over
    // the current depth range. The worker reads these without a lock, as it
    // does when the panel changes them (W-2), and sees the change next frame.
    // The depth post-processing panel for one view's settings. Every filter
    // works in pixels of disparity; see disparity_chain.hpp for the order.
    void drawDepthFilterPanel(detail::DispFilterSettings& s) {
        if (!disp_scale_known_.load()) {
            ImGui::TextWrapped("This source publishes no stereo baseline, so depth cannot be "
                               "turned into disparity and the filters are off.");
        }
        ImGui::Checkbox("Decimation##d", &s.decimation);
        if (s.decimation) ImGui::SliderInt("  Magnitude##d", &s.decimation_magnitude, 2, 4);

        ImGui::Checkbox("Threshold", &s.threshold);
        if (s.threshold) {
            // Both tracks span the same fixed range; the one just moved wins
            // and the other follows to the crossing point.
            ImGui::SliderFloat("  Min(m)", &s.threshold_min_m, 0.0f, 20.0f);
            ImGui::SliderFloat("  Max(m)", &s.threshold_max_m, 0.0f, 20.0f);
            if (s.threshold_min_m > s.threshold_max_m) {
                if (ImGui::IsItemActive()) s.threshold_min_m = s.threshold_max_m;
                else                       s.threshold_max_m = s.threshold_min_m;
            }
        }

        ImGui::Checkbox("Spatial", &s.edge);   // edgePreserving
        if (s.edge) {
            ImGui::SliderInt("  Iterations##ep", &s.edge_params.iterations, 1, 5);
            ImGui::SliderFloat("  Sigma (px)##ep", &s.edge_params.sigma_px, 0.5f, 10.0f, "%.2f");
            ImGui::SliderFloat("  Lambda##ep", &s.edge_params.lambda, 0.05f, 0.25f, "%.2f");
        }

        if (s.hole_fill_unavailable) {
            ImGui::BeginDisabled();
            bool off = false;
            ImGui::Checkbox("Hole Fill", &off);
            ImGui::EndDisabled();
            if (ImGui::IsItemHovered(ImGuiHoveredFlags_AllowWhenDisabled) && !hole_fill_reason_.empty())
                ImGui::SetTooltip("%s", hole_fill_reason_.c_str());
        } else {
            ImGui::Checkbox("Hole Fill", &s.hole_fill);
        }
        if (s.holeFillOn()) {
            ImGui::SliderFloat("  Max side diff (px)##hf", &s.hole.max_diff_px, 0.0f, 8.0f, "%.2f");
            ImGui::SliderInt("  Max width (0 = any)##hf", &s.hole.max_width, 0, 64);
        }

        ImGui::Checkbox("Temporal", &s.temporal);
        if (s.temporal) {
            ImGui::SliderFloat("  Alpha##td", &s.temporal_params.alpha, 0.05f, 1.0f, "%.2f");
            ImGui::SliderFloat("  Reset (px)##td", &s.temporal_params.reset_threshold_px, 1.0f, 32.0f, "%.1f");
            ImGui::SliderInt("  Hold holes (frames)##td", &s.temporal_params.hole_persist_frames, 0, 8);
        }
    }

    void resetFilters() {
        filt2d_ = detail::DispFilterSettings{};
        filt2d_.threshold_min_m = static_cast<float>(depth_min_m_.load());
        filt2d_.threshold_max_m = static_cast<float>(depth_max_m_.load());
        filt3d_ = detail::DispFilterSettings{};   // the 3D range does not follow setDepthRange()
        filt2d_.hole_fill_unavailable = filt3d_.hole_fill_unavailable = !hole_fill_reason_.empty();
        filt_color_decimation_ = false;    filt_color_decimation_magnitude_ = 2;
        filt_3d_color_decimation_ = false; filt_3d_color_decimation_magnitude_ = 2;
    }

    void setInitialOrbitPivot(float x, float y, float z) {
        if (orbit_pivot_set_ || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
            return;
        center_x = x;
        center_y = y;
        center_z = z;
        orbit_pivot_set_ = true;
    }

    void reset3DView() {
        pitch_ = -0.17453293f;
        yaw_ = -0.26179939f;
        zoom_ = 1.0f;
        pan_offset_x_ = 0.0f;
        pan_offset_y_ = 0.0f;
        wcentroid_init_ = false;
        orbit_pivot_set_ = false;
        pause_3d_ = false;
        view_dirty_ = true;
    }

    // Convert depth (Z16), optional RGBA color, and intrinsics to a camera-frame point cloud.
    // Called on the worker thread: write through output parameters and keep
    // the metric-depth pivot in worker-only wcenter_* state.
    void buildCloudInto(const cv::Mat& d16, const cv::Mat& rgba, const Intrinsics& K, double max_m,
                        std::vector<Point3D>& out, float& ocx, float& ocy, float& ocz) {
        out.clear();
        ocx = wcenter_x_; ocy = wcenter_y_; ocz = wcenter_z_;
        if (K.fx <= 0.0 || K.fy <= 0.0) return; // No intrinsics.
        const double scale = K.depth_scale > 0 ? K.depth_scale : 0.001;
        const bool has_color = (!rgba.empty() && rgba.cols == d16.cols && rgba.rows == d16.rows);
        const int step = kCloudDownsampleStep; // Downsample for performance.
        const float inv_fx = 1.0f / static_cast<float>(K.fx);
        const float inv_fy = 1.0f / static_cast<float>(K.fy);
        const float Kcx = static_cast<float>(K.cx), Kcy = static_cast<float>(K.cy);
        constexpr float kEdgeThr = 0.05f;  // A difference over 5 cm marks a depth edge; omit its normal.

        // Read pixel depth in meters; out-of-range or invalid values return 0.
        auto depth_at = [&](int uu, int vv) -> float {
            if (uu < 0 || uu >= d16.cols || vv < 0 || vv >= d16.rows) return 0.0f;
            const uint16_t raw = d16.ptr<uint16_t>(vv)[uu];
            if (raw == 0) return 0.0f;
            const float z = static_cast<float>(raw * scale);
            if (z < 0.1f || z > static_cast<float>(max_m)) return 0.0f;
            return z;
        };

        double sx = 0, sy = 0, sz = 0; size_t n = 0;
        out.reserve((d16.cols / step) * (d16.rows / step));
        for (int v = 0; v < d16.rows; v += step) {
            for (int u = 0; u < d16.cols; u += step) {
                const float z = depth_at(u, v);
                if (z == 0.0f) continue;
                const float x = (u - Kcx) * z * inv_fx;
                const float y = (v - Kcy) * z * inv_fy;
                unsigned char r = 200, g = 200, b = 200;
                if (has_color) {
                    const cv::Vec4b& c = rgba.at<cv::Vec4b>(v, u); // RGBA
                    r = c[0]; g = c[1]; b = c[2];
                    // Exclude depth pixels without registered color (r=g=b=0).
                    // Accumulating such black points would look like ghosting.
                    if (r == 0 && g == 0 && b == 0) continue;
                }

                // Surface normal: cross 3D tangent vectors from centered horizontal/vertical differences, excluding depth edges.
                float nx = 0, ny = 0, nz = 0;
                const float zl = depth_at(u - step, v), zr = depth_at(u + step, v);
                const float zu = depth_at(u, v - step), zd = depth_at(u, v + step);
                if (zl > 0 && zr > 0 && zu > 0 && zd > 0 &&
                    std::abs(zr - zl) < kEdgeThr && std::abs(zd - zu) < kEdgeThr) {
                    const float t1x = ((u+step) - Kcx)*zr*inv_fx - ((u-step) - Kcx)*zl*inv_fx;
                    const float t1y = (v - Kcy)*zr*inv_fy - (v - Kcy)*zl*inv_fy;
                    const float t1z = zr - zl;
                    const float t2x = (u - Kcx)*zd*inv_fx - (u - Kcx)*zu*inv_fx;
                    const float t2y = ((v+step) - Kcy)*zd*inv_fy - ((v-step) - Kcy)*zu*inv_fy;
                    const float t2z = zd - zu;
                    nx = t2y*t1z - t2z*t1y;
                    ny = t2z*t1x - t2x*t1z;
                    nz = t2x*t1y - t2y*t1x;
                    const float len = std::sqrt(nx*nx + ny*ny + nz*nz);
                    if (len > 1e-6f) {
                        const float inv = 1.0f / len;
                        nx *= inv; ny *= inv; nz *= inv;
                        // Orient toward the camera at the origin: flip when aligned with P, preserving n*P < 0.
                        if (nx*x + ny*y + nz*z > 0.0f) { nx = -nx; ny = -ny; nz = -nz; }
                    } else { nx = ny = nz = 0.0f; }
                }

                out.push_back({x, y, z, r, g, b, nx, ny, nz});
                sx += x; sy += y; sz += z; ++n;
            }
        }
        if (n > 0) {
            // Set the rotation pivot (centroid) only once, then keep it fixed.
            // Updating it every frame, as the old EMA approach did, makes it follow
            // moving foreground objects and causes view drift without mouse input.
            // A fixed pivot prevents static-scene jitter and view movement as the scene changes.
            if (!wcentroid_init_) {
                wcenter_x_ = static_cast<float>(sx / n);
                wcenter_y_ = static_cast<float>(sy / n);
                wcenter_z_ = static_cast<float>(sz / n);
                wcentroid_init_ = true;
            }
            ocx = wcenter_x_; ocy = wcenter_y_; ocz = wcenter_z_;
        }
    }

    void buildStereoCloudInto(const cv::Mat& depth, const cv::Mat& color,
                              const Intrinsics& K, std::vector<Point3D>& out,
                              float& ocx, float& ocy, float& ocz) {
        out.clear();
        const int step = kCloudDownsampleStep;
        if (depth.empty() || K.fx <= 0 || K.fy <= 0 ||
            static_cast<size_t>((depth.cols + step - 1) / step) *
                ((depth.rows + step - 1) / step) > kMaxStereoSamples) return;
        cv::Mat texture = color;
        if (!color.empty() && color.size() != depth.size())
            cv::resize(color, texture, depth.size(), 0, 0, cv::INTER_LINEAR);
        const float fx = static_cast<float>(K.fx), fy = static_cast<float>(K.fy);
        const float cx = static_cast<float>(K.cx), cy = static_cast<float>(K.cy);
        const double depth_scale = K.depth_scale > 0 ? K.depth_scale : 0.001;
        for (int v = 0; v < depth.rows; v += step) {
            const auto* row = depth.ptr<uint16_t>(v);
            for (int u = 0; u < depth.cols; u += step) {
                const float z = static_cast<float>(row[u] * depth_scale);
                if (!std::isfinite(z) || z < kStereoMinDepth || z > kStereoMaxDepth) continue;
                const float x = (u - cx) * z / fx, y = (v - cy) * z / fy;
                if (!std::isfinite(x) || !std::isfinite(y)) continue;
                const cv::Vec3b bgr = texture.empty() ? cv::Vec3b(200, 200, 200) :
                                                       texture.at<cv::Vec3b>(v, u);
                out.push_back({x, y, z, bgr[2], bgr[1], bgr[0], 0, 0, 0, stereoDepthColor(z)});
            }
        }
        filterStereoCloud(out, stereo_outlier_neighbors_.load(), stereo_voxel_leaf_m_.load());
        if (out.empty()) return;
        cv::Vec3d sum(0, 0, 0);
        for (const auto& p : out) sum += cv::Vec3d(p.x, p.y, p.z);
        const cv::Vec3f center(sum / static_cast<double>(out.size()));
        ocx = center[0]; ocy = center[1]; ocz = center[2];
    }

    // Convert a Frame to RGBA texture sources and a point cloud. Worker-only; no GL access.
    void convert(const Frame& f,
                 cv::Mat& color_rgba, cv::Mat& depth_rgba, cv::Mat& depth_hover_z16,
                 double& depth_hover_scale,
                 std::vector<Point3D>& cloud, float& ccx, float& ccy, float& ccz,
                 bool& hc, bool& hd, bool& hcl, bool& stereo, bool& texture,
                 float& K_fx, float& K_fy, float& K_cx, float& K_cy,
                 int& img_w, int& img_h) {
        hc = hd = hcl = stereo = texture = false;

        // Decode color to raw BGR.
        //
        // Factored out because a frame can carry two eyes. A source that hands
        // over a stereo pair fills Frame::color_right beside Frame::color, and
        // both go through exactly the same decode -- so it lives in one place
        // rather than being written twice and drifting.
        const auto decodeBgr = [this](const ImageBuffer& src) -> cv::Mat {
            cv::Mat out;
            if (src.empty()) return out;
            const int w = src.width, h = src.height;
            switch (src.format) {
                case PixelFormat::BGR8:  { cv::Mat m(h, w, CV_8UC3, (void*)src.data, src.stride); out = m; break; }
                case PixelFormat::RGB8:  { cv::Mat m(h, w, CV_8UC3, (void*)src.data, src.stride); out = cudaCvtColor(m, cv::COLOR_RGB2BGR); if (out.empty()) cv::cvtColor(m, out, cv::COLOR_RGB2BGR);  break; }
                case PixelFormat::GRAY8: { cv::Mat m(h, w, CV_8UC1, (void*)src.data, src.stride); out = cudaCvtColor(m, cv::COLOR_GRAY2BGR); if (out.empty()) cv::cvtColor(m, out, cv::COLOR_GRAY2BGR); break; }
                case PixelFormat::YUYV:  { cv::Mat m(h, w, CV_8UC2, (void*)src.data, src.stride); out = cudaCvtColor(m, cv::COLOR_YUV2BGR_YUYV); if (out.empty()) cv::cvtColor(m, out, cv::COLOR_YUV2BGR_YUYV); break; }
                default: break;
            }
            return out;
        };

        cv::Mat color_bgr_raw;
        cv::Mat left_color_bgr;
        if (!f.color.empty()) {
            color_bgr_raw = decodeBgr(f.color);
            // Keep the reference eye for 3D before joining the 2D stereo view.
            left_color_bgr = color_bgr_raw;
            // A second eye is laid beside the first, which is how the device
            // sent it before the backend split the frame apart. Only when the
            // two agree about height and type: a pair that does not is not a
            // pair, and joining them would put a diagonal seam on screen rather
            // than failing.
            float pair_split = 0.0f;
            if (!f.color_right.empty() && !color_bgr_raw.empty()) {
                const cv::Mat right_bgr = decodeBgr(f.color_right);
                if (!right_bgr.empty() && right_bgr.rows == color_bgr_raw.rows &&
                    right_bgr.type() == color_bgr_raw.type()) {
                    cv::Mat pair;
                    cv::hconcat(color_bgr_raw, right_bgr, pair);
                    pair_split = static_cast<float>(color_bgr_raw.cols) / pair.cols;
                    color_bgr_raw = std::move(pair);
                }
            }
            color_pair_split_ = pair_split;
            if (opts.show_color && !color_bgr_raw.empty()) {
                const bool need = filt_color_decimation_;
                cv::Mat color_vis = need ? color_bgr_raw.clone() : color_bgr_raw;
                if (need) applyColorFilters(color_vis);
                color_rgba = cudaCvtColor(color_vis, cv::COLOR_BGR2RGBA);
                if (color_rgba.empty()) cv::cvtColor(color_vis, color_rgba, cv::COLOR_BGR2RGBA);
                hc = true;
            }
        }

        // Decode depth to raw d16. The library publishes depth unfiltered.
        cv::Mat d16;
        if (!f.depth.empty() && f.depth.format == PixelFormat::Z16) {
            d16 = cv::Mat(f.depth.height, f.depth.width, CV_16UC1,
                          (void*)f.depth.data, f.depth.stride);
        }
        const depthfilter::DispScale disp_scale = detail::frameDispScale(f, d16.cols);
        if (!d16.empty()) disp_scale_known_ = disp_scale.valid();
        const double frame_depth_scale = f.intrinsics.depth_scale > 0 ? f.intrinsics.depth_scale : 0.001;

        if (!d16.empty()) {

            if (opts.show_depth) {
                const detail::DispFilterSettings settings = filt2d_;   // one consistent snapshot
                cv::Mat d16_vis = d16;
                if (settings.any() && disp_scale.valid()) {
                    cv::Mat filtered;
                    const Status st = detail::applyDispChainHost(d16, frame_depth_scale, disp_scale,
                                                                 settings, temporal2d_, filtered);
                    if (st) {
                        d16_vis = filtered;
                        filter_error_2d_.clear();
                    } else if (st.toString() != filter_error_2d_) {
                        filter_error_2d_ = st.toString();
                        CNDCAM_LOG_WARN("ImageViewer", "2D depth filters: " << filter_error_2d_);
                    }
                }

                // Normalize the colormap over [depth_min_m, depth_max_m] for full blue-to-red contrast.
                // With min=0, an empty near range wastes blue and compresses actual values into blue-to-green.
                const double scale = f.intrinsics.depth_scale > 0 ? f.intrinsics.depth_scale : 0.001;
                depth_hover_z16 = d16_vis.clone();
                depth_hover_scale = scale;
                const double lo_raw  = depth_min_m_.load() / scale;
                const double max_raw = depth_max_m_.load() / scale;
                const double span    = (max_raw - lo_raw) > 1.0 ? (max_raw - lo_raw) : 1.0;
                cv::Mat d8; d16_vis.convertTo(d8, CV_8U, 255.0 / span, -lo_raw * 255.0 / span);
                cv::Mat cmap; cv::applyColorMap(d8, cmap, cv::COLORMAP_JET);
                cmap.setTo(cv::Scalar(0, 0, 0), d16_vis == 0);
                depth_rgba = cudaCvtColor(cmap, cv::COLOR_BGR2RGBA);
                if (depth_rgba.empty()) cv::cvtColor(cmap, depth_rgba, cv::COLOR_BGR2RGBA);
                hd = true;
            }
        }

        // 3D-only filters are independent of the 2D display path.
        if (!opts.show_3d || view_mode_ != ViewMode::View3D) return;
        // All Z16 sources use the same point-cloud filters and rendering.
        if (!d16.empty()) {
            cv::Mat color_bgr_3d;
            if (!left_color_bgr.empty()) {
                const bool need = filt_3d_color_decimation_;
                color_bgr_3d = need ? left_color_bgr.clone() : left_color_bgr;
                if (need) apply3DColorFilters(color_bgr_3d);
            }
            const detail::DispFilterSettings settings_3d = filt3d_;
            cv::Mat d16_3d = d16;
            if (settings_3d.any() && disp_scale.valid()) {
                cv::Mat filtered;
                const Status st = detail::applyDispChainHost(d16, frame_depth_scale, disp_scale,
                                                             settings_3d, temporal3d_, filtered);
                if (st) {
                    d16_3d = filtered;
                    filter_error_3d_.clear();
                } else if (st.toString() != filter_error_3d_) {
                    filter_error_3d_ = st.toString();
                    CNDCAM_LOG_WARN("ImageViewer", "3D depth filters: " << filter_error_3d_);
                }
            }
            const int decimation = settings_3d.decimation ? settings_3d.decimation_magnitude : 1;
            const Intrinsics K_3d = detail::chainIntrinsics(f.intrinsics, d16.cols, d16.rows,
                                                            d16_3d.cols, d16_3d.rows, decimation);

            buildStereoCloudInto(d16_3d, color_bgr_3d, K_3d, cloud, ccx, ccy, ccz);
            stereo = true;
            texture = !color_bgr_3d.empty();
            K_fx = static_cast<float>(K_3d.fx); K_fy = static_cast<float>(K_3d.fy);
            K_cx = static_cast<float>(K_3d.cx); K_cy = static_cast<float>(K_3d.cy);
            img_w = d16_3d.cols; img_h = d16_3d.rows;
            hcl = true;
        }
    }

    // Worker loop: convert the latest pending_ frame and store it in out_*.
    void workerLoop() {
        while (worker_run_.load()) {
            Frame f;
            {
                std::unique_lock<std::mutex> lk(in_mtx_);
                in_cv_.wait(lk, [&]{ return has_pending_ || !worker_run_.load(); });
                if (!worker_run_.load()) break;
                f = pending_;          // Shallow copy; holder shared_ptr keeps pixels alive.
                has_pending_ = false;
            }
            if (reset_worker_history_.exchange(false)) {
                temporal2d_.reset();
                temporal3d_.reset();
            }
            cv::Mat c, d, depth_hover; std::vector<Point3D> cl;
            double depth_hover_scale = 0.001;
            float cx = 0, cy = 0, cz = 0;
            bool hc = false, hd = false, hcl = false, stereo = false, texture = false;
            float K_fx = 600.0f, K_fy = 600.0f, K_cx = 320.0f, K_cy = 240.0f;
            int img_w = 640, img_h = 480;
            convert(f, c, d, depth_hover, depth_hover_scale,
                    cl, cx, cy, cz, hc, hd, hcl, stereo, texture,
                    K_fx, K_fy, K_cx, K_cy, img_w, img_h);
            {
                std::lock_guard<std::mutex> lk(out_mtx_);
                if (hc) out_color_rgba_ = std::move(c);
                if (hd) {
                    out_depth_rgba_ = std::move(d);
                    out_depth_hover_z16_ = std::move(depth_hover);
                    out_depth_hover_scale_ = depth_hover_scale;
                }
                if (hcl) {
                    out_stereo_cloud_ = stereo; out_cloud_has_texture_ = texture;
                    out_cloud_.swap(cl); out_cx_ = cx; out_cy_ = cy; out_cz_ = cz;
                    out_cloud_K_fx_ = K_fx; out_cloud_K_fy_ = K_fy;
                    out_cloud_K_cx_ = K_cx; out_cloud_K_cy_ = K_cy;
                    out_cloud_img_w_ = img_w; out_cloud_img_h_ = img_h;
                }
                out_have_color_ = hc; out_have_depth_ = hd; out_have_cloud_ = hcl;
                out_ready_ = true;
            }
            markContent();
        }
    }

    void cloudProjection(float& fx, float& fy, float& cx, float& cy) const {
        fx = cloud_raster_fx_ * zoom_;
        fy = cloud_raster_fy_ * zoom_;
        cx = cloud_raster_ccx_ + pan_offset_x_;
        cy = cloud_raster_ccy_ + pan_offset_y_;
        // Offset the scaled projection so zoom keeps the projected cloud
        // centroid at the same canvas position.
        if (center_z > 0.01f) {
            cx += cloud_raster_fx_ * center_x / center_z * (1.0f - zoom_);
            cy += cloud_raster_fy_ * center_y / center_z * (1.0f - zoom_);
        }
    }

    // Rasterize cloud_ onto canvas_ using the current pitch, yaw, zoom, and pan.
    void rasterCloud() {
        canvas_.setTo(cv::Scalar(15, 15, 15));
        const int w = canvas_.cols, h = canvas_.rows;
        const size_t N = static_cast<size_t>(w) * h;
        zbuf_.assign(N, 1e30f);
        distbuf_.assign(N, 0.0f);
        xbuf_.assign(N, 0.0f);
        ybuf_.assign(N, 0.0f);
        if (cloud_.empty()) return;
        float foc_x, foc_y, ccx, ccy;
        cloudProjection(foc_x, foc_y, ccx, ccy);
        const float cp   = std::cos(pitch_), sp = std::sin(pitch_);
        const float cy_r = std::cos(yaw_),   sy_r = std::sin(yaw_);
        const bool optical_view = std::abs(pitch_) < 1e-6f && std::abs(yaw_) < 1e-6f;
        const float dz_min = stereo_cloud_ ? kStereoMinDepth : static_cast<float>(depth_min_m_.load());
        const float dz_rng = stereo_cloud_ ? kStereoMaxDepth - kStereoMinDepth :
            std::max(static_cast<float>(depth_max_m_.load()) - dz_min, 0.1f);
        // View-space lighting: fixed upper-left light, normalized from (0.5,-0.5,-1.0).
        constexpr float lx = 0.408f, ly = -0.408f, lz = -0.816f;
        constexpr float kAmbient = 0.25f;   // Maintain minimum brightness on shadowed surfaces.
        for (const auto& pt : cloud_) {
            // Compute view-space vx,vy,vz with a pure orbit. nv* applies the same
            // rotation without translation to normals for view-space Lambert lighting.
            float vx, vy, vz;
            float nvx = 0, nvy = 0, nvz = 0;
            const bool has_normal = diffuse_lighting_ &&
                                    (pt.nx != 0.0f || pt.ny != 0.0f || pt.nz != 0.0f);
            if (optical_view) {
                vx = pt.x;
                vy = pt.y;
                vz = pt.z;
                if (has_normal) {
                    nvx = pt.nx;
                    nvy = pt.ny;
                    nvz = pt.nz;
                }
            } else {
                const float X = pt.x - center_x, Y = pt.y - center_y, Z = pt.z - center_z;
                const float x1 =  cy_r * X + sy_r * Z;   // Yaw around the vertical axis.
                const float z1 = -sy_r * X + cy_r * Z;
                const float y1 =  Y;
                vy = cp * y1 - sp * z1 + center_y;       // Orbit around the cloud centroid.
                vz = sp * y1 + cp * z1 + center_z;
                vx = x1 + center_x;
                if (has_normal) {
                    const float nx1 =  cy_r * pt.nx + sy_r * pt.nz;
                    const float nz1 = -sy_r * pt.nx + cy_r * pt.nz;
                    nvy = cp * pt.ny - sp * nz1;
                    nvz = sp * pt.ny + cp * nz1;
                    nvx = nx1;
                }
            }
            if (vz <= (stereo_cloud_ ? 0.01f : 0.1f)) continue;
            const float x = foc_x * vx / vz + ccx, y = foc_y * vy / vz + ccy;
            if (!(x >= 0 && x < w && y >= 0 && y < h)) continue;
            const int px = static_cast<int>(x), py = static_cast<int>(y);

            // Determine color.
            uint8_t pr, pg, pb;
            if (stereo_cloud_ && (stereo_color_mode_ == 1 || !cloud_has_texture_)) {
                pr = pt.depth_rgb[0]; pg = pt.depth_rgb[1]; pb = pt.depth_rgb[2];
            } else if (!stereo_cloud_ && cloud_color_mode_ == 1) {  // Depth Gradient (jet)
                const float t = std::clamp((pt.z - dz_min) / dz_rng, 0.0f, 1.0f);
                pr = static_cast<uint8_t>(std::clamp(1.5f - std::abs(4.0f*t - 3.0f), 0.0f, 1.0f) * 255);
                pg = static_cast<uint8_t>(std::clamp(1.5f - std::abs(4.0f*t - 2.0f), 0.0f, 1.0f) * 255);
                pb = static_cast<uint8_t>(std::clamp(1.5f - std::abs(4.0f*t - 1.0f), 0.0f, 1.0f) * 255);
            } else {  // Color Texture
                pr = pt.r; pg = pt.g; pb = pt.b;
            }

            // Final brightness is distance fog times Lambert lighting.
            // Fog makes nearby points brighter and distant points darker for absolute depth cues.
            // Lambert shading conveys surface relief from normal direction; use 1.0 without a normal.
            float shade;
            {
                const float fog_t = std::clamp((pt.z - dz_min) / dz_rng, 0.0f, 1.0f);
                shade = 1.0f - fog_t * (stereo_cloud_ ? 0.35f : 0.6f);
            }
            if (has_normal) {
                // Rotation preserves unit normals, so no renormalization is needed.
                const float ndl = nvx*lx + nvy*ly + nvz*lz;
                shade *= std::max(kAmbient, ndl);
            }
            pr = static_cast<uint8_t>(pr * shade);
            pg = static_cast<uint8_t>(pg * shade);
            pb = static_cast<uint8_t>(pb * shade);

            // Fixed 2x2 points; nearest-Z resolves overlapping surfaces.
            for (int yy = std::max(0, py - 1); yy < std::min(h, py + 1); ++yy) {
                for (int xx = std::max(0, px - 1); xx < std::min(w, px + 1); ++xx) {
                    const size_t idx = static_cast<size_t>(yy) * w + xx;
                    if (vz >= zbuf_[idx]) continue;
                    zbuf_[idx] = vz;
                    distbuf_[idx] = pt.z;
                    xbuf_[idx] = pt.x;
                    ybuf_[idx] = pt.y;
                    canvas_.at<cv::Vec3b>(yy, xx) = cv::Vec3b(pb, pg, pr);
                }
            }
        }

        rasterSurface();

        // The old screen-neighbor approximate diffuse pass is gone. buildCloudInto
        // now precomputes real depth normals and the raster loop applies view-space Lambert lighting directly.

        // The measurement overlay is drawn over the image by drawMeasureOverlay(),
        // the same for this canvas and for one rasterised on the device.
    }

    // Join only adjacent camera samples; missing/filtered samples leave holes.
    void rasterSurface() {
        if (!surface_mesh_ || !stereo_cloud_ || cloud_.empty()) return;
        const int w = canvas_.cols, h = canvas_.rows;
        const int cols = (w + kCloudDownsampleStep-1) / kCloudDownsampleStep;
        const int rows = (h + kCloudDownsampleStep-1) / kCloudDownsampleStep;
        if (cols < 2 || rows < 2) return;
        std::vector<int> grid(static_cast<size_t>(cols)*rows, -1);
        std::vector<detail::SurfaceVertex> vertices(cloud_.size());
        float fx, fy, cx, cy;
        cloudProjection(fx, fy, cx, cy);
        const float cp=std::cos(pitch_), sp=std::sin(pitch_);
        const float cr=std::cos(yaw_), sr=std::sin(yaw_);
        for (size_t i=0; i<cloud_.size(); ++i) {
            const auto& p=cloud_[i]; auto& v=vertices[i];
            v.x=p.x; v.y=p.y; v.z=p.z;
            const float X=p.x-center_x, Y=p.y-center_y, Z=p.z-center_z;
            const float rx=cr*X+sr*Z, rz=-sr*X+cr*Z;
            const float vx=rx+center_x, vy=cp*Y-sp*rz+center_y;
            v.vz=sp*Y+cp*rz+center_z;
            if (v.vz <= 0.01f) { v.vz=0; continue; }
            v.u=fx*vx/v.vz+cx; v.v=fy*vy/v.vz+cy;
            const bool depth=stereo_color_mode_==1 || !cloud_has_texture_;
            const float fog=1.0f-0.35f*std::clamp((p.z-kStereoMinDepth)/(kStereoMaxDepth-kStereoMinDepth),0.0f,1.0f);
            v.r=(depth ? p.depth_rgb[0] : p.r)*fog;
            v.g=(depth ? p.depth_rgb[1] : p.g)*fog;
            v.b=(depth ? p.depth_rgb[2] : p.b)*fog;
            const int gx=static_cast<int>(std::lround((cloud_raster_fx_*p.x/p.z+cloud_raster_ccx_)/kCloudDownsampleStep));
            const int gy=static_cast<int>(std::lround((cloud_raster_fy_*p.y/p.z+cloud_raster_ccy_)/kCloudDownsampleStep));
            if (gx>=0 && gx<cols && gy>=0 && gy<rows && grid[gy*cols+gx]<0)
                grid[gy*cols+gx]=static_cast<int>(i);
        }
        const int triangles=2*(cols-1)*(rows-1);
        for (int t=0; t<triangles; ++t) {
            int ia,ib,ic;
            if (!detail::surfaceIndices(grid.data(),cols,rows,t,ia,ib,ic)) continue;
            const auto& a=vertices[ia]; const auto& b=vertices[ib]; const auto& c=vertices[ic];
            if (!detail::continuousSurface(a,b,c,surface_depth_edge_m_)) continue;
            const int x0=static_cast<int>(std::floor(std::clamp(std::min({a.u,b.u,c.u}),0.0f,float(w-1))));
            const int x1=static_cast<int>(std::ceil(std::clamp(std::max({a.u,b.u,c.u}),0.0f,float(w-1))));
            const int y0=static_cast<int>(std::floor(std::clamp(std::min({a.v,b.v,c.v}),0.0f,float(h-1))));
            const int y1=static_cast<int>(std::ceil(std::clamp(std::max({a.v,b.v,c.v}),0.0f,float(h-1))));
            for (int y=y0; y<=y1; ++y) for (int x=x0; x<=x1; ++x) {
                float wa,wb,wc,z;
                if (!detail::surfaceWeights(a,b,c,x+0.5f,y+0.5f,wa,wb,wc,z)) continue;
                const size_t i=static_cast<size_t>(y)*w+x;
                if (z>=zbuf_[i]) continue;
                zbuf_[i]=z;
                distbuf_[i]=wa*a.z+wb*b.z+wc*c.z;
                xbuf_[i]=wa*a.x+wb*b.x+wc*c.x; ybuf_[i]=wa*a.y+wb*b.y+wc*c.y;
                canvas_.at<cv::Vec3b>(y,x)={static_cast<uint8_t>(wa*a.b+wb*b.b+wc*c.b),
                    static_cast<uint8_t>(wa*a.g+wb*b.g+wc*c.g), static_cast<uint8_t>(wa*a.r+wb*b.r+wc*c.r)};
            }
        }
    }

    // The canvas the 3D view shows, wherever it was rasterised.
    int canvasWidth() const { return cloud_on_device_ ? device_canvas_w_ : canvas_.cols; }
    int canvasHeight() const { return cloud_on_device_ ? device_canvas_h_ : canvas_.rows; }
    size_t cloudPointCount() const { return cloud_on_device_ ? device_cloud_points_ : cloud_.size(); }

    // What the last raster drew under the canvas rectangle at (x0,y0), clipped
    // to the canvas, row-major: camera distance in meters (0 with no point) and
    // the point's x and y. For the hover tooltip and the measurement pick. On
    // the device path these few pixels are the only thing read back.
    bool readCloudWindow(int x0, int y0, int w, int h, int& ox, int& oy, int& ow, int& oh,
                         std::vector<float>& dist, std::vector<float>& xs,
                         std::vector<float>& ys) const {
        const int cw = canvasWidth(), ch = canvasHeight();
        ox = std::max(0, x0);
        oy = std::max(0, y0);
        ow = std::min(cw, x0 + w) - ox;
        oh = std::min(ch, y0 + h) - oy;
        if (ow <= 0 || oh <= 0) return false;
        const size_t n = static_cast<size_t>(ow) * oh;
        dist.assign(n, 0.0f);
        xs.assign(n, 0.0f);
        ys.assign(n, 0.0f);
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
        if (cloud_on_device_)
            return detail::readCudaCloudPixels(cuda_cloud_, ox, oy, ow, oh,
                                               dist.data(), xs.data(), ys.data());
#endif
        if (distbuf_.size() != static_cast<size_t>(cw) * ch) return false;
        for (int r = 0; r < oh; ++r) {
            const size_t src = static_cast<size_t>(oy + r) * cw + ox;
            const size_t dst = static_cast<size_t>(r) * ow;
            std::copy_n(distbuf_.begin() + src, ow, dist.begin() + dst);
            std::copy_n(xbuf_.begin() + src, ow, xs.begin() + dst);
            std::copy_n(ybuf_.begin() + src, ow, ys.begin() + dst);
        }
        return true;
    }

    // A stored measurement point through the current view to canvas pixels,
    // as rasterCloud() projects the cloud.
    bool projectToCanvas(float mx, float my, float mz, int& opx, int& opy) const {
        const bool optical_view = std::abs(pitch_) < 1e-6f && std::abs(yaw_) < 1e-6f;
        float x1 = mx, y2 = my, z2 = mz;
        if (!optical_view) {
            const float cp = std::cos(pitch_), sp = std::sin(pitch_);
            const float cy_r = std::cos(yaw_), sy_r = std::sin(yaw_);
            const float X = mx - center_x, Y = my - center_y, Z = mz - center_z;
            x1 = cy_r * X + sy_r * Z + center_x;
            const float z1 = -sy_r * X + cy_r * Z;
            y2 = cp * Y - sp * z1 + center_y;
            z2 = sp * Y + cp * z1 + center_z;
        }
        if (z2 <= (stereo_cloud_ ? 0.01f : 0.1f)) return false;
        float foc_x, foc_y, ccx, ccy;
        cloudProjection(foc_x, foc_y, ccx, ccy);
        const float x = foc_x * x1 / z2 + ccx, y = foc_y * y2 / z2 + ccy;
        if (!(x >= 0 && x < canvasWidth() && y >= 0 && y < canvasHeight())) return false;
        opx = static_cast<int>(x);
        opy = static_cast<int>(y);
        return true;
    }

    // The measurement points, the line between them and its length, over the
    // 3D image whose top-left is `origin` on screen, drawn `scale` times the
    // canvas size. Drawn over the image rather than into the canvas, so a
    // canvas rasterised on the device carries it the same way.
    void drawMeasureOverlay(const ImVec2& origin, float scale) const {
        if (!measure_mode_ || !(mpt_a_valid_ || mpt_b_valid_)) return;
        int ax = 0, ay = 0, bx = 0, by = 0;
        const bool va = mpt_a_valid_ && projectToCanvas(mpt_a_x_, mpt_a_y_, mpt_a_z_, ax, ay);
        const bool vb = mpt_b_valid_ && projectToCanvas(mpt_b_x_, mpt_b_y_, mpt_b_z_, bx, by);
        const auto screen = [&](int px, int py) {
            return ImVec2(origin.x + (px + 0.5f) * scale, origin.y + (py + 0.5f) * scale);
        };
        ImDrawList* draw = ImGui::GetWindowDrawList();
        const ImU32 kCol = IM_COL32(220, 220, 0, 255);   // The colour the canvas overlay used.
        const float radius = std::max(5.0f * scale, 3.0f);
        if (va) draw->AddCircle(screen(ax, ay), radius, kCol, 0, 2.0f);
        if (vb) draw->AddCircle(screen(bx, by), radius, kCol, 0, 2.0f);
        if (va && vb) {
            const ImVec2 a = screen(ax, ay), b = screen(bx, by);
            draw->AddLine(a, b, kCol, 1.0f);
            const float dx = mpt_b_x_ - mpt_a_x_;
            const float dy = mpt_b_y_ - mpt_a_y_;
            const float dz = mpt_b_z_ - mpt_a_z_;
            const float dist = std::sqrt(dx*dx + dy*dy + dz*dz);
            char buf[32];
            if      (dist < 0.01f) std::snprintf(buf, sizeof(buf), "%.1f mm", dist * 1000.f);
            else if (dist < 1.0f)  std::snprintf(buf, sizeof(buf), "%.2f cm", dist * 100.f);
            else                   std::snprintf(buf, sizeof(buf), "%.3f m",  dist);
            const ImVec2 at((a.x + b.x) * 0.5f + 6.0f,
                            (a.y + b.y) * 0.5f - 4.0f - ImGui::GetFontSize());
            for (int ox = -1; ox <= 1; ++ox)        // Outline.
                for (int oy = -1; oy <= 1; ++oy)
                    if (ox || oy) draw->AddText(ImVec2(at.x + ox, at.y + oy), IM_COL32(0, 0, 0, 255), buf);
            draw->AddText(at, kCol, buf);
        }
    }

#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    // Build the Z16 cloud on the GL thread from device buffers.
    // Apply the same point filters and fixed orbit pivot to every source.
    void buildDeviceCloud(const Frame& f) {
        const CudaImageBuffer& source = f.cuda_depth;
        if (source.empty() || !cuda_cloud_) return;
        const double scale = f.intrinsics.depth_scale > 0 ? f.intrinsics.depth_scale : 0.001;
        CudaImageBuffer depth = source;
        const detail::DispFilterSettings depth_filters = filt3d_;
        const depthfilter::DispScale disp_scale = detail::frameDispScale(f, source.width);
        disp_scale_known_ = disp_scale.valid();
        if (depth_filters.any() && disp_scale.valid()) {
            const Status st = detail::filterCudaDepth(cuda_filters_3d_, source, scale,
                                                      disp_scale, depth_filters, &depth);
            if (!st) {
                depth = source;
                if (st.toString() != filter_error_3d_) {
                    filter_error_3d_ = st.toString();
                    CNDCAM_LOG_WARN("ImageViewer", "3D depth filters (device): " << filter_error_3d_);
                }
            }
        }
        CudaImageBuffer color = f.cuda_color;
        const detail::ColorFilterSettings color_filters = color3DFilterSettings();
        if (!color.empty() && color_filters.any() &&
            !detail::filterCudaColor(cuda_filters_3d_, f.cuda_color, color_filters, &color))
            color = f.cuda_color;

        // Intrinsics on the depth grid the chain put out, by the same rule
        // as the host path.
        const int decimation = depth_filters.decimation ? depth_filters.decimation_magnitude : 1;
        const Intrinsics K = detail::chainIntrinsics(f.intrinsics, source.width, source.height,
                                                     depth.width, depth.height, decimation);
        detail::CloudBuildSettings b;
        b.fx = static_cast<float>(K.fx); b.fy = static_cast<float>(K.fy);
        b.cx = static_cast<float>(K.cx); b.cy = static_cast<float>(K.cy);
        b.depth_scale = scale;
        b.stereo = true;
        b.min_m = kStereoMinDepth; b.max_m = kStereoMaxDepth;
        b.outlier_neighbors = stereo_outlier_neighbors_.load();
        b.outlier_radius_m = kOutlierRadius;
        b.voxel_leaf_m = stereo_voxel_leaf_m_.load();
        b.step = kCloudDownsampleStep;
        int count = 0;
        double sum[3] = {};
        if (!detail::buildCudaCloud(cuda_cloud_, depth, color, b, &count, sum)) {
            if (!cloud_cuda_warned_) {
                cloud_cuda_warned_ = true;
                CNDCAM_LOG_WARN("ImageViewer", "the 3D view failed on the device path");
            }
            return;
        }
        if (!orbit_pivot_set_ && count > 0)
            setInitialOrbitPivot(static_cast<float>(sum[0] / count),
                static_cast<float>(sum[1] / count), static_cast<float>(sum[2] / count));
        cloud_on_device_ = true;
        stereo_cloud_ = true;
        cloud_has_texture_ = !color.empty() && color.format == PixelFormat::BGR8;
        device_cloud_points_ = static_cast<size_t>(count);
        if (K.fx > 0 && K.fy > 0) {
            device_canvas_w_ = depth.width;
            device_canvas_h_ = depth.height;
            cloud_raster_fx_ = b.fx;  cloud_raster_fy_ = b.fy;
            cloud_raster_ccx_ = b.cx; cloud_raster_ccy_ = b.cy;
        }
        have_cloud = count > 0;
        view_dirty_ = true;
    }

    // rasterCloud() for the device cloud, straight into the 3D texture.
    void rasterDeviceCloud() {
        if (!cuda_cloud_ || device_canvas_w_ <= 0 || device_canvas_h_ <= 0) return;
        detail::CloudView v;
        cloudProjection(v.foc_x, v.foc_y, v.ccx, v.ccy);
        v.optical = std::abs(pitch_) < 1e-6f && std::abs(yaw_) < 1e-6f;
        v.cos_pitch = std::cos(pitch_); v.sin_pitch = std::sin(pitch_);
        v.cos_yaw = std::cos(yaw_);     v.sin_yaw = std::sin(yaw_);
        v.center_x = center_x; v.center_y = center_y; v.center_z = center_z;
        v.stereo = stereo_cloud_;
        v.surface_mesh = surface_mesh_;
        v.surface_depth_edge_m = surface_depth_edge_m_;
        v.dz_min = stereo_cloud_ ? kStereoMinDepth : 0.3f;
        v.dz_range = stereo_cloud_ ? kStereoMaxDepth - kStereoMinDepth :
            std::max(static_cast<float>(depth_max_m_.load()) - v.dz_min, 0.1f);
        v.diffuse = diffuse_lighting_;
        v.color_mode = stereo_cloud_ && !cloud_has_texture_ ? 1 : displayedCloudColorMode();
        CudaImageBuffer canvas;
        ensureTexture(cloud_tex);
        if (!detail::rasterCudaCloud(cuda_cloud_, v, device_canvas_w_, device_canvas_h_, &canvas) ||
            !detail::uploadCudaBgr(cloud_cuda_gl_, cloud_tex, canvas)) {
            if (!cloud_cuda_warned_) {
                cloud_cuda_warned_ = true;
                CNDCAM_LOG_WARN("ImageViewer", "the 3D view failed on the device path");
            }
            return;
        }
        cloud_w = canvas.width;
        cloud_h = canvas.height;
    }
#endif

    // Color post-processing pipeline, in place on BGR CV_8UC3.
    void applyColorFilters(cv::Mat& bgr) {
        if (filt_color_decimation_) {
            const double s = 1.0 / filt_color_decimation_magnitude_;
            cv::resize(bgr, bgr, cv::Size(), s, s, cv::INTER_AREA);
        }
    }

    // 3D-only color filters using filt_3d_color_*, independent of 2D settings.
    void apply3DColorFilters(cv::Mat& bgr) {
        if (filt_3d_color_decimation_) {
            const double s = 1.0 / filt_3d_color_decimation_magnitude_;
            cv::resize(bgr, bgr, cv::Size(), s, s, cv::INTER_AREA);
        }
    }

};

ImageViewer::ImageViewer(const ViewerOptions& opts) : impl_(std::make_unique<Impl>(opts)) {}
ImageViewer::~ImageViewer() { shutdown(); }

bool ImageViewer::init() {
    if (impl_->initialized) return true;
    std::cout << "[ImageViewer] backend="
#if defined(CNDCAM_HAS_CUDA)
              << (cudaEnabled() ? "cuda" : "cpu-fallback")
#else
              << "cpu"
#endif
              << " opencv=" << CV_VERSION << std::endl;
    if (!glfwInit()) {
        CNDCAM_LOG_WARN("ImageViewer", "glfwInit failed");
        return false;
    }
#if defined(NXVIEW_GLES)
    glfwWindowHint(GLFW_CLIENT_API, GLFW_OPENGL_ES_API);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#else
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 0);
#endif
    impl_->window = glfwCreateWindow(impl_->opts.width, impl_->opts.height,
                                     impl_->opts.title.c_str(), nullptr, nullptr);
    if (!impl_->window) {
        CNDCAM_LOG_WARN("ImageViewer", "glfwCreateWindow failed");
        glfwTerminate();
        return false;
    }
    glfwMakeContextCurrent(impl_->window);
    glfwSwapInterval(1);

    // Input marks a frame as owed. Installed before ImGui's backend, which
    // keeps these and calls them after its own.
    glfwSetWindowUserPointer(impl_->window, impl_.get());
    glfwSetCursorPosCallback(impl_->window, [](GLFWwindow* w, double, double) { Impl::onInput(w); });
    glfwSetMouseButtonCallback(impl_->window, [](GLFWwindow* w, int, int, int) { Impl::onInput(w); });
    glfwSetScrollCallback(impl_->window, [](GLFWwindow* w, double, double) { Impl::onInput(w); });
    glfwSetKeyCallback(impl_->window, [](GLFWwindow* w, int, int, int, int) { Impl::onInput(w); });
    glfwSetCharCallback(impl_->window, [](GLFWwindow* w, unsigned int) { Impl::onInput(w); });
    glfwSetWindowFocusCallback(impl_->window, [](GLFWwindow* w, int) { Impl::onInput(w); });
    glfwSetCursorEnterCallback(impl_->window, [](GLFWwindow* w, int) { Impl::onInput(w); });
    // Not input, but the window needs drawing all the same: uncovered,
    // restored, or resized.
    glfwSetWindowRefreshCallback(impl_->window, [](GLFWwindow* w) { Impl::onInput(w); });
    glfwSetFramebufferSizeCallback(impl_->window, [](GLFWwindow* w, int, int) { Impl::onInput(w); });

    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    // Move windows only by dragging the title bar. Otherwise dragging anywhere in a
    // window also moves it, conflicting with rotation drags in the 3D panel.
    ImGui::GetIO().ConfigWindowsMoveFromTitleBarOnly = true;
    ImGui::StyleColorsDark();
    ImGui_ImplGlfw_InitForOpenGL(impl_->window, true);
    ImGui_ImplOpenGL3_Init(NXVIEW_GLSL_VERSION);

    impl_->initialized = true;
    {
        std::lock_guard<std::mutex> lk(impl_->wake_mtx_);
        impl_->wake_ok_ = true;
    }
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    if (cudaEnabled()) {
        impl_->color_cuda_gl_ = detail::createCudaGlTexture();
        impl_->depth_cuda_gl_ = detail::createCudaGlTexture();
        std::lock_guard<std::mutex> lk(impl_->stereo_mtx_);
        impl_->left_cuda_gl_ = detail::createCudaGlTexture();
        impl_->right_cuda_gl_ = detail::createCudaGlTexture();
        impl_->cuda_filters_ = detail::createCudaFilters();
        impl_->cuda_filters_3d_ = detail::createCudaFilters();
        impl_->cuda_cloud_ = detail::createCudaCloud();
        impl_->cloud_cuda_gl_ = detail::createCudaGlTexture();
    }
#endif

    // Start the conversion worker. The GL context is main-thread-only, so the worker performs CPU conversion only.
    impl_->worker_run_ = true;
    impl_->worker_ = std::thread(&Impl::workerLoop, impl_.get());

    std::cout << "[ImageViewer] initialized (" << impl_->opts.width << "x" << impl_->opts.height << ")" << std::endl;
    return true;
}

void ImageViewer::updateStereo(const StereoFrame& stereo) {
    if (!impl_->initialized) return;
    if (!stereo.left.empty() || !stereo.cuda_left.empty()) impl_->overlayFrameArrived();
    impl_->stereo_supplied_ = true;
    // Only the Preview view consumes these, and converting two full-size images
    // per frame is not free -- skip the work entirely while it is not shown.
    if (impl_->view_mode_ != Impl::ViewMode::Preview) return;
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    // Device views stay on the device. They are copied rather than kept: the
    // source recycles those buffers a few frames on, and spinOnce() may not get
    // here before it does.
    if (!stereo.cuda_left.empty() && !stereo.cuda_right.empty()) {
        std::lock_guard<std::mutex> lk(impl_->stereo_mtx_);
        if (impl_->left_cuda_gl_ && impl_->right_cuda_gl_ && !impl_->stereo_cuda_failed_) {
            if (detail::stageCudaBgr(impl_->left_cuda_gl_, stereo.cuda_left) &&
                detail::stageCudaBgr(impl_->right_cuda_gl_, stereo.cuda_right)) {
                impl_->stereo_cuda_pending_ = true;
                impl_->markContent();
                return;
            }
            impl_->stereo_cuda_failed_ = true;
        }
    }
#endif
    // Convert here (no GL); spinOnce() does the upload on the GL thread. The
    // buffers rotate staging -> pending -> shown by swaps, so none is shared
    // between threads and none is reallocated per frame.
    const cv::Mat left = bufferToBgr(stereo.left);
    const cv::Mat right = bufferToBgr(stereo.right);
    if (left.empty() && right.empty()) return;
    if (!left.empty()) cv::cvtColor(left, impl_->staging_left_rgba_, cv::COLOR_BGR2RGBA);
    else impl_->staging_left_rgba_.release();
    if (!right.empty()) cv::cvtColor(right, impl_->staging_right_rgba_, cv::COLOR_BGR2RGBA);
    else impl_->staging_right_rgba_.release();
    std::lock_guard<std::mutex> lk(impl_->stereo_mtx_);
    std::swap(impl_->staging_left_rgba_, impl_->pending_left_rgba_);
    std::swap(impl_->staging_right_rgba_, impl_->pending_right_rgba_);
    impl_->stereo_pending_ = true;
    impl_->markContent();
}

void ImageViewer::setWindowTitle(const std::string& title) {
    if (!impl_->window) return;
    glfwSetWindowTitle(impl_->window, title.c_str());
}

// No draw of their own: the text comes with a frame, and on the host path the
// frame is still being converted when this is called, so drawing now would put
// the new numbers over the old picture and draw again once the picture lands.
// Text set with no frame behind it shows at the idle redraw.
void ImageViewer::setPreviewInfo(std::vector<std::string> lines) {
    impl_->preview_info_ = std::move(lines);
}

void ImageViewer::setDepthRange(double min_m, double max_m) {
    if (!(min_m >= 0.0 && max_m > min_m)) return;
    impl_->depth_min_m_ = min_m;
    impl_->depth_max_m_ = max_m;
    impl_->filt2d_.threshold_min_m = static_cast<float>(min_m);
    impl_->filt2d_.threshold_max_m = static_cast<float>(max_m);
}

void ImageViewer::setHoleFillUnavailable(std::string reason) {
    impl_->filt2d_.hole_fill_unavailable = impl_->filt3d_.hole_fill_unavailable = !reason.empty();
    impl_->hole_fill_reason_ = std::move(reason);
}

void ImageViewer::setView2DInfo(std::vector<std::string> lines) {
    impl_->view2d_info_ = std::move(lines);
}

void ImageViewer::setPreviewPanel(std::vector<InfoSection> sections) {
    impl_->preview_panel_ = std::move(sections);
}

void ImageViewer::setView2DPanel(std::vector<InfoSection> sections) {
    impl_->view2d_panel_ = std::move(sections);
}

void ImageViewer::setModuleTemperature(double celsius) {
    impl_->module_temp_c_ = celsius;
}


void ImageViewer::notifyFrame() {
    impl_->wake();
}

std::vector<MemoryItem> ImageViewer::memoryUsage() const {
    std::vector<MemoryItem> out;
    const Impl& m = *impl_;
    // GL textures, RGBA8 at the size last uploaded.
    size_t tex = 0;
    int tex_count = 0;
    const auto texture = [&](GLuint id, int w, int h) {
        if (id == 0 || w <= 0 || h <= 0) return;
        tex += static_cast<size_t>(w) * h * 4;
        ++tex_count;
    };
    texture(m.color_tex, m.color_w, m.color_h);
    texture(m.depth_tex, m.depth_w, m.depth_h);
    texture(m.left_tex, m.left_w, m.left_h);
    texture(m.right_tex, m.right_w, m.right_h);
    texture(m.cloud_tex, m.cloud_w, m.cloud_h);
    if (tex_count > 0) out.push_back({"viewer GL textures", tex, tex_count, false});
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    size_t pbo = 0, staged = 0;
    int pbo_count = 0, staged_count = 0;
    for (const detail::CudaGlTexture* t :
         {m.color_cuda_gl_, m.depth_cuda_gl_, m.left_cuda_gl_, m.right_cuda_gl_,
          m.cloud_cuda_gl_}) {
        size_t s = 0;
        int n = 0;
        const size_t b = detail::cudaGlTextureBytes(t, &s, &n);
        if (b > 0) { pbo += b; ++pbo_count; }
        staged += s;
        staged_count += n;
    }
    if (pbo_count > 0) out.push_back({"viewer CUDA-GL pixel buffers", pbo, pbo_count, false});
    if (staged_count > 0)
        out.push_back({"viewer Preview staging copies", staged, staged_count, false});
    int filter_count = 0;
    const size_t filters = detail::cudaFiltersBytes(m.cuda_filters_, &filter_count);
    if (filter_count > 0)
        out.push_back({"viewer 2D filter planes", filters, filter_count, false});
    int filter_3d_count = 0;
    const size_t filters_3d = detail::cudaFiltersBytes(m.cuda_filters_3d_, &filter_3d_count);
    if (filter_3d_count > 0)
        out.push_back({"viewer 3D filter planes", filters_3d, filter_3d_count, false});
    int cloud_count = 0;
    const size_t cloud = detail::cudaCloudBytes(m.cuda_cloud_, &cloud_count);
    if (cloud_count > 0) out.push_back({"viewer 3D cloud and raster", cloud, cloud_count, false});
#endif
    size_t host = 0;
    int host_count = 0;
    for (const cv::Mat* mat : {&m.staging_left_rgba_, &m.staging_right_rgba_,
                               &m.pending_left_rgba_, &m.pending_right_rgba_,
                               &m.shown_left_rgba_, &m.shown_right_rgba_, &m.canvas_,
                               &m.depth_hover_z16_}) {
        if (mat->empty()) continue;
        host += mat->step[0] * static_cast<size_t>(mat->rows);
        ++host_count;
    }
    host += (m.zbuf_.capacity() + m.distbuf_.capacity()) * sizeof(float);
    if (host > 0) out.push_back({"viewer host buffers", host, host_count, true});
    return out;
}

void ImageViewer::update(const Frame& f) {
    // Judged from the frame rather than from the mode, because the frame is
    // what the panels will actually draw. Only a frame that brought something
    // gets a say: an empty call says nothing about what the source produces.
    if (!f.color.empty() || !f.depth.empty() || !f.cuda_color.empty() ||
        !f.cuda_depth.empty())
        impl_->overlayFrameArrived();
    if (!f.color.empty() || !f.depth.empty() || !f.cuda_color.empty() ||
        !f.cuda_depth.empty())
        impl_->depth_supplied_ = !f.depth.empty() || !f.cuda_depth.empty();
    // Here, on the caller's thread, while the pixels are certainly alive.
    if (impl_->view_mode_ == Impl::ViewMode::Validation) impl_->validation_.feed(f);

    if (!impl_->initialized) return;
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    if (!f.cuda_color.empty() || !f.cuda_depth.empty()) {
        std::lock_guard<std::mutex> lk(impl_->gpu_mtx_);
        impl_->gpu_pending_ = f;
        impl_->gpu_ready_ = true;
        impl_->markContent();
        return;
    }
#endif
    // No GL access. Pass only the latest Frame to the worker and return immediately,
    // keeping the GUI loop unblocked. Overwrite stale unprocessed frames so display favors freshness.
    std::lock_guard<std::mutex> lk(impl_->in_mtx_);
    impl_->pending_     = f;   // Shallow copy; holder shared_ptr preserves pixel lifetime.
    impl_->has_pending_ = true;
    impl_->in_cv_.notify_one();
}

ImageViewer::View ImageViewer::currentView() const {
    switch (impl_->view_mode_.load()) {
    case Impl::ViewMode::Preview: return View::Preview;
    case Impl::ViewMode::View3D:  return View::View3D;
    // Calibration reads the rectified pair the depth path makes, so a producer
    // has to keep it running: to the caller it is the 2D view.
    default:                      return View::View2D;
    }
}

void ImageViewer::setCurrentView(View view) {
    switch (view) {
        case View::Preview: impl_->view_mode_ = Impl::ViewMode::Preview; break;
        case View::View3D:  impl_->view_mode_ = Impl::ViewMode::View3D;  break;
        default:            impl_->view_mode_ = Impl::ViewMode::View2D;  break;
    }
    impl_->markContent();
}

void ImageViewer::setSessionBar(SessionBar bar) {
    impl_->session_bar_ = std::move(bar);
    impl_->markContent();
}

void ImageViewer::setOverlayText(std::string text) {
    {
        std::lock_guard<std::mutex> lk(impl_->overlay_mtx_);
        impl_->overlay_text_ = std::move(text);
    }
    impl_->overlay_hide_on_frame_.store(false);
    impl_->markContent();
}

void ImageViewer::hideOverlayOnFrame() {
    impl_->overlay_hide_on_frame_.store(true);
}

void ImageViewer::setStatusText(std::string text) {
    if (text == impl_->status_text_) return;
    impl_->status_text_ = std::move(text);
    impl_->markContent();
}

void ImageViewer::setAboutInfo(AboutInfo info) {
    impl_->about_ = std::move(info);
    impl_->markContent();
}

void ImageViewer::setSparseModeControls(SparseModeControls controls) {
    impl_->sparse_ = std::move(controls);
    impl_->sparse_note_at_ = -1.0;
    impl_->markContent();
}

void ImageViewer::resetViewState() {
    Impl& m = *impl_;
    // Whatever is on its way to the screen goes first, so nothing of the
    // previous camera lands after the reset.
    {
        std::lock_guard<std::mutex> lk(m.in_mtx_);
        m.has_pending_ = false;
        m.pending_ = Frame{};
    }
    {
        std::lock_guard<std::mutex> lk(m.out_mtx_);
        m.out_ready_ = false;
        m.out_cloud_.clear();
    }
    {
        std::lock_guard<std::mutex> lk(m.stereo_mtx_);
        m.stereo_pending_ = false;
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
        m.stereo_cuda_pending_ = false;
#endif
        m.pending_left_rgba_.release();
        m.pending_right_rgba_.release();
    }
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    {
        std::lock_guard<std::mutex> lk(m.gpu_mtx_);
        m.gpu_ready_ = false;
        m.gpu_pending_ = Frame{};
    }
    // The device filters keep their own temporal history; new ones start
    // without. GL thread, where they live.
    if (m.initialized) {
        detail::destroyCudaFilters(m.cuda_filters_);
        detail::destroyCudaFilters(m.cuda_filters_3d_);
        m.cuda_filters_ = detail::createCudaFilters();
        m.cuda_filters_3d_ = detail::createCudaFilters();
        // The device path's textures start again too: their buffers, CUDA
        // registrations and the sizes they remember belong to the previous
        // camera, and the GL textures they size are made anew below.
        const auto renew = [](detail::CudaGlTexture*& texture) {
            if (!texture) return;
            detail::destroyCudaGlTexture(texture);
            texture = detail::createCudaGlTexture();
        };
        renew(m.color_cuda_gl_);
        renew(m.depth_cuda_gl_);
        renew(m.cloud_cuda_gl_);
        {
            // stageCudaBgr() fills these from the producer's thread.
            std::lock_guard<std::mutex> lk(m.stereo_mtx_);
            renew(m.left_cuda_gl_);
            renew(m.right_cuda_gl_);
        }
    }
    m.cloud_on_device_ = false;
    m.stereo_cloud_ = false;
    m.cloud_has_texture_ = false;
    m.device_cloud_points_ = 0;
#endif
    // The GL textures, with the sizes the host path keeps for them: the next
    // camera sizes them from its own first frame. GL thread.
    if (m.initialized) {
        for (GLuint* tex : {&m.left_tex, &m.right_tex, &m.color_tex, &m.depth_tex, &m.cloud_tex}) {
            if (*tex) glDeleteTextures(1, tex);
            *tex = 0;
        }
        m.left_w = m.left_h = m.right_w = m.right_h = 0;
        m.color_w = m.color_h = m.depth_w = m.depth_h = 0;
        m.cloud_w = m.cloud_h = 0;
    }
    m.reset_worker_history_ = true;
    m.have_color = m.have_depth = m.have_cloud = false;
    m.have_left = m.have_right = false;
    m.cloud_.clear();
    m.depth_hover_z16_.release();
    m.stereo_supplied_ = false;
    m.depth_supplied_ = true;
    m.color_pair_split_ = 0.0f;
    m.pause_color_ = m.pause_depth_ = m.pause_3d_ = false;
    m.measure_mode_ = false;
    m.mpt_a_valid_ = m.mpt_b_valid_ = false;
    m.reset3DView();
    m.resetFilters();
    m.preview_info_.clear();
    m.view2d_info_.clear();
    m.preview_panel_.clear();
    m.view2d_panel_.clear();
    m.status_text_.clear();
    m.markContent();
}

bool ImageViewer::cudaUploadAvailable() const {
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    return cudaEnabled();
#else
    return false;
#endif
}

bool ImageViewer::spinOnce() {
    if (!impl_->initialized || !impl_->window) return false;
    if (glfwWindowShouldClose(impl_->window)) return false;

    glfwMakeContextCurrent(impl_->window);

    // Sleep until a frame, input or the idle redraw comes due; notifyFrame()
    // and the callbacks installed in init() are what end the wait early.
    if (!impl_->renderDue(glfwGetTime()))
        glfwWaitEventsTimeout(impl_->idleWaitS(glfwGetTime()));
    else
        glfwPollEvents();
    if (glfwWindowShouldClose(impl_->window)) return false;
    const double render_now = glfwGetTime();
    if (!impl_->renderDue(render_now)) return true;
    // Lowered before the hand-overs are read: one that lands from here on is
    // either taken below or raises the flag again for the next call.
    impl_->content_pending_.store(false);
    impl_->last_render_s_ = render_now;
    if (impl_->input_frames_ > 0) --impl_->input_frames_;

#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    Frame gpu_frame;
    {
        std::lock_guard<std::mutex> lk(impl_->gpu_mtx_);
        if (impl_->gpu_ready_) {
            gpu_frame = std::move(impl_->gpu_pending_);
            impl_->gpu_ready_ = false;
        }
    }
    // On the 3D view a device frame's cloud is built and drawn on the device
    // too. The 2D panels are not on screen then, so their work waits for the
    // next frame after the view changes back.
    const bool device_3d = gpu_frame.holder &&
                           impl_->view_mode_ == Impl::ViewMode::View3D && impl_->opts.show_3d;
    if (device_3d && !impl_->pause_3d_) impl_->buildDeviceCloud(gpu_frame);
    if (gpu_frame.holder && !device_3d) {
        if (impl_->opts.show_color && !gpu_frame.cuda_color.empty() &&
            !impl_->pause_color_) {
            // The colour panel's own decimation and rotation, as the worker
            // applies them on the host path.
            CudaImageBuffer color = gpu_frame.cuda_color;
            const detail::ColorFilterSettings color_filters = impl_->colorFilterSettings();
            if (color_filters.any() &&
                !detail::filterCudaColor(impl_->cuda_filters_, gpu_frame.cuda_color,
                                         color_filters, &color))
                color = gpu_frame.cuda_color;
            impl_->ensureTexture(impl_->color_tex);
            if (detail::uploadCudaBgr(impl_->color_cuda_gl_, impl_->color_tex, color)) {
                impl_->color_w = color.width;
                impl_->color_h = color.height;
                impl_->have_color = true;
            }

        }
        const CudaImageBuffer& source = gpu_frame.cuda_depth;
        if (impl_->opts.show_depth && !source.empty() && !impl_->pause_depth_) {
            const double depth_scale = gpu_frame.intrinsics.depth_scale > 0
                ? gpu_frame.intrinsics.depth_scale : 0.001;
            // The 2D filters, in the order the worker runs them on the host path,
            // into memory the viewer owns. Both the panel and the cursor readout
            // read the result, so they agree about what is there.
            CudaImageBuffer depth = source;
            const detail::DispFilterSettings depth_filters = impl_->filt2d_;
            const depthfilter::DispScale disp_scale = detail::frameDispScale(gpu_frame, source.width);
            impl_->disp_scale_known_ = disp_scale.valid();
            if (depth_filters.any() && disp_scale.valid()) {
                const Status st = detail::filterCudaDepth(impl_->cuda_filters_, source,
                                                          depth_scale, disp_scale, depth_filters, &depth);
                if (!st) {
                    depth = source;
                    if (!impl_->depth_filter_warned_) {
                        impl_->depth_filter_warned_ = true;
                        CNDCAM_LOG_WARN("ImageViewer", "depth filters failed on the device path ("
                                        << st.toString() << "); showing the unfiltered depth");
                    }
                }
            }
            // The texture is built on the device and no pixel is ever read, so
            // the cursor readout has nothing to look at unless the depth comes
            // back. One Z16 image per frame -- about a megabyte at this size,
            // which this board does not notice. Gating it on the cursor being
            // over the image was tried and dropped: it saved nothing worth
            // having and made the readout depend on a flag set a frame earlier.
            impl_->depth_hover_z16_.create(depth.height, depth.width, CV_16UC1);
            if (detail::downloadCudaDepth(depth, impl_->depth_hover_z16_.data,
                                          impl_->depth_hover_z16_.step)) {
                impl_->depth_hover_scale_ = depth_scale;
            } else {
                impl_->depth_hover_z16_.release();
                if (!impl_->depth_readback_warned_) {
                    impl_->depth_readback_warned_ = true;
                    CNDCAM_LOG_WARN("ImageViewer", "depth readback failed; the cursor "
                                 "readout has no value on the device path");
                }
            }
            impl_->ensureTexture(impl_->depth_tex);
            if (detail::uploadCudaDepth(
                    impl_->depth_cuda_gl_, impl_->depth_tex, depth,
                    static_cast<float>(gpu_frame.intrinsics.depth_scale),
                    static_cast<float>(impl_->depth_min_m_.load()),
                    static_cast<float>(impl_->depth_max_m_.load()))) {
                impl_->depth_w = depth.width;
                impl_->depth_h = depth.height;
                impl_->have_depth = true;
            }
        }
    }
#endif

    // Consume the worker's latest conversion; perform main-context-only GL upload here.
    {
        cv::Mat c, d, depth_hover; std::vector<Point3D> cl;
        double depth_hover_scale = 0.001;
        float cx = 0, cy = 0, cz = 0; bool hc = false, hd = false, hcl = false;
        bool stereo = false, texture = false;
        float K_fx = 0, K_fy = 0, K_cx = 0, K_cy = 0; int K_iw = 0, K_ih = 0;
        {
            std::lock_guard<std::mutex> lk(impl_->out_mtx_);
            if (impl_->out_ready_) {
                hc = impl_->out_have_color_; hd = impl_->out_have_depth_; hcl = impl_->out_have_cloud_;
                if (hc)  c = std::move(impl_->out_color_rgba_);
                if (hd) {
                    d = std::move(impl_->out_depth_rgba_);
                    depth_hover = std::move(impl_->out_depth_hover_z16_);
                    depth_hover_scale = impl_->out_depth_hover_scale_;
                }
                if (hcl) {
                    stereo = impl_->out_stereo_cloud_; texture = impl_->out_cloud_has_texture_;
                    cl.swap(impl_->out_cloud_); cx = impl_->out_cx_; cy = impl_->out_cy_; cz = impl_->out_cz_;
                    K_fx = impl_->out_cloud_K_fx_; K_fy = impl_->out_cloud_K_fy_;
                    K_cx = impl_->out_cloud_K_cx_; K_cy = impl_->out_cloud_K_cy_;
                    K_iw = impl_->out_cloud_img_w_; K_ih = impl_->out_cloud_img_h_;
                }
                impl_->out_ready_ = false;
            }
        }
        if (hcl && !impl_->pause_3d_) impl_->cloud_on_device_ = false;
        // Update canvas-scaled raster parameters from the cloud's camera intrinsics.
        if (hcl && !impl_->pause_3d_ && K_fx > 0 && K_fy > 0 && K_iw > 0 && K_ih > 0) {
            if (impl_->canvas_.cols != K_iw || impl_->canvas_.rows != K_ih) {
                impl_->canvas_.create(K_ih, K_iw, CV_8UC3);
                impl_->view_dirty_ = true;
            }
            const float sx = (float)impl_->canvas_.cols / K_iw;
            const float sy = (float)impl_->canvas_.rows / K_ih;
            impl_->cloud_raster_fx_ = K_fx * sx;
            impl_->cloud_raster_fy_ = K_fy * sy;
            impl_->cloud_raster_ccx_ = K_cx * sx;
            impl_->cloud_raster_ccy_ = K_cy * sy;
        }
        // The pair updateStereo() handed over. Host images are swapped out and
        // uploaded once the lock is dropped; the device copy is uploaded under
        // it, since the next updateStereo() writes that same memory.
        // Paused like the 2D panels it shares the Pause button with: a pair that
        // arrives meanwhile is dropped, and the textures keep the last one shown.
        const bool stereo_paused = impl_->pause_color_ && impl_->pause_depth_;
        bool stereo_host = false;
        {
            std::lock_guard<std::mutex> lk(impl_->stereo_mtx_);
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
            if (impl_->stereo_cuda_pending_ && stereo_paused) {
                impl_->stereo_cuda_pending_ = false;
            } else if (impl_->stereo_cuda_pending_) {
                impl_->stereo_cuda_pending_ = false;
                impl_->ensureTexture(impl_->left_tex);
                impl_->ensureTexture(impl_->right_tex);
                if (detail::uploadStagedBgr(impl_->left_cuda_gl_, impl_->left_tex,
                                            &impl_->left_w, &impl_->left_h) &&
                    detail::uploadStagedBgr(impl_->right_cuda_gl_, impl_->right_tex,
                                            &impl_->right_w, &impl_->right_h)) {
                    impl_->have_left = true;
                    impl_->have_right = true;
                } else {
                    impl_->stereo_cuda_failed_ = true;
                }
            }
#endif
            if (impl_->stereo_pending_ && stereo_paused) {
                impl_->stereo_pending_ = false;
            } else if (impl_->stereo_pending_) {
                std::swap(impl_->pending_left_rgba_, impl_->shown_left_rgba_);
                std::swap(impl_->pending_right_rgba_, impl_->shown_right_rgba_);
                impl_->stereo_pending_ = false;
                stereo_host = true;
            }
        }
        if (stereo_host) {
            if (!impl_->shown_left_rgba_.empty()) {
                impl_->uploadRGBA(impl_->left_tex, impl_->left_w, impl_->left_h,
                                  impl_->shown_left_rgba_);
                impl_->have_left = true;
            }
            if (!impl_->shown_right_rgba_.empty()) {
                impl_->uploadRGBA(impl_->right_tex, impl_->right_w, impl_->right_h,
                                  impl_->shown_right_rgba_);
                impl_->have_right = true;
            }
        }
        // Upload outside the lock to avoid blocking the worker; skip streams whose panels are paused.
        if (hc && !c.empty() && !impl_->pause_color_) {
            impl_->uploadRGBA(impl_->color_tex, impl_->color_w, impl_->color_h, c);
            impl_->have_color = true;
        }
        if (hd && !d.empty() && !impl_->pause_depth_) {
            impl_->uploadRGBA(impl_->depth_tex, impl_->depth_w, impl_->depth_h, d);
            impl_->depth_hover_z16_ = std::move(depth_hover);
            impl_->depth_hover_scale_ = depth_hover_scale;
            impl_->have_depth = true;
        }
        if (hcl && !impl_->pause_3d_) {
            impl_->cloud_.swap(cl);
            impl_->stereo_cloud_ = stereo;
            impl_->cloud_has_texture_ = texture;
            impl_->have_cloud = !impl_->cloud_.empty();
            if (impl_->have_cloud)
                impl_->setInitialOrbitPivot(cx, cy, cz);
            impl_->view_dirty_ = true;
        }
    }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui_ImplGlfw_NewFrame();
    ImGui::NewFrame();
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
    if (!impl_->calib_view_) impl_->calib_view_ = std::make_unique<detail::CalibrationView>();
    impl_->calib_view_->tick(impl_->view_mode_ == Impl::ViewMode::Calibration);
    const bool calib_available = impl_->calib_view_->available();
    impl_->calib_busy_ = impl_->calib_view_->busy();
#else
    const bool calib_available = false;
#endif
    // The view goes when its stream does -- the pipeline closed.
    if (!calib_available && impl_->view_mode_ == Impl::ViewMode::Calibration)
        impl_->view_mode_ = Impl::ViewMode::View2D;
    {
        // Frames were not fed while the view was away; its history starts over.
        const bool shown = impl_->view_mode_ == Impl::ViewMode::Validation;
        if (shown && !impl_->validation_shown_) impl_->validation_.reset();
        impl_->validation_shown_ = shown;
    }

    {
        ImGuiViewport* vp = ImGui::GetMainViewport();
        // Two rows with a session bar -- the view tabs and the session buttons
        // on the first, the view's own tools on the second -- one without. The
        // window's title bar is as tall as a frame, and the rows come under it;
        // the tools' strip runs to the window's bottom edge, over the view.
        const bool session_mode = !impl_->session_bar_.sessions.empty();
        const float toolbar_h = session_mode
            ? 3.0f * ImGui::GetFrameHeight() + ImGui::GetStyle().WindowPadding.y + 10.0f
            : 60.0f;
        const float min_controls_w = 360.0f;
        const float max_controls_w = std::max(min_controls_w, vp->Size.x - 480.0f);
        impl_->controls_w_ = std::max(min_controls_w, std::min(impl_->controls_w_, max_controls_w));
        const float controls_w = impl_->controls_w_;
        const float view_x = vp->Pos.x + controls_w;
        const float view_y = vp->Pos.y + toolbar_h;
        const float view_w = vp->Size.x - controls_w;
        // The Log strip under the views, as wide as they are, with room of its
        // own rather than drawn over the picture. Decided from the view the
        // pass starts on: a click on another view's button moves it at the
        // next pass, one frame later.
        const std::vector<std::string> log_lines = Impl::logLines(
            impl_->view_mode_ == Impl::ViewMode::Preview ? impl_->preview_panel_
                                                          : impl_->view2d_panel_);
        const float log_h = Impl::logStripHeight(log_lines.size());
        const float view_h = vp->Size.y - toolbar_h - log_h;

        ImGui::SetNextWindowPos(ImVec2(view_x, vp->Pos.y), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(view_w, toolbar_h), ImGuiCond_Always);
        ImGui::Begin("View Toolbar", nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                     ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollbar |
                     ImGuiWindowFlags_NoScrollWithMouse);

        const bool is_3d = (impl_->view_mode_ == Impl::ViewMode::View3D);
        const bool is_calib = (impl_->view_mode_ == Impl::ViewMode::Calibration);
        const bool is_sparse = (impl_->view_mode_ == Impl::ViewMode::Sparse);
        const bool paused_2d = impl_->pause_color_ && impl_->pause_depth_;
        const float btn_w = 52.0f;
        const float preview_btn_w = 76.0f;
        const float btn_gap = 6.0f;
        const bool show_preview_btn = impl_->stereo_supplied_;
        // No depth, no point cloud to open. Leaving the button would offer a
        // view that can only ever be empty.
        const bool show_3d_btn = impl_->depth_supplied_;
        if (!show_3d_btn && impl_->view_mode_ == Impl::ViewMode::View3D)
            impl_->view_mode_ = Impl::ViewMode::View2D;
        const float calib_btn_w = 100.0f;
        const float sparse_btn_w = 76.0f;
        const bool show_sparse_btn = impl_->opts.show_sparse;
        const float mode_block_w = btn_w + btn_gap +
            (show_3d_btn ? btn_w + btn_gap : 0.0f) +
            (show_sparse_btn ? sparse_btn_w + btn_gap : 0.0f) +
            (show_preview_btn ? preview_btn_w + btn_gap : 0.0f) +
            (calib_available ? calib_btn_w + btn_gap : 0.0f);

        if (session_mode) {
            impl_->drawSessionToolbar(calib_available);
        } else {
        if (is_calib) {
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
            impl_->calib_view_->drawToolbar();
#endif
        } else if (is_sparse) {
            // Nothing to control yet.
        } else if (is_3d) {
            if (ImGui::Button(impl_->pause_3d_ ? "Resume" : "Pause"))
                impl_->pause_3d_ = !impl_->pause_3d_;
            ImGui::SameLine();
            if (ImGui::Button("Reset"))
                impl_->reset3DView();
            ImGui::SameLine();
            if (!impl_->stereo_cloud_ && ImGui::Checkbox("Diffuse", &impl_->diffuse_lighting_))
                impl_->view_dirty_ = true;
            ImGui::SameLine();
            if (ImGui::Checkbox("Measure", &impl_->measure_mode_)) {
                if (!impl_->measure_mode_) {
                    impl_->mpt_a_valid_ = impl_->mpt_b_valid_ = false;
                    impl_->view_dirty_ = true;
                }
            }
            ImGui::SameLine();
            if (impl_->measure_mode_ && ImGui::SmallButton("Clear measure")) {
                impl_->mpt_a_valid_ = impl_->mpt_b_valid_ = false;
                impl_->view_dirty_ = true;
            }
            ImGui::SameLine();
            {
                static const char* kColorModes[] = { "Color", "Depth" };
                ImGui::SetNextItemWidth(110.0f);
                if (ImGui::Combo("##color_mode", &impl_->displayedCloudColorMode(),
                                 kColorModes, IM_ARRAYSIZE(kColorModes)))
                    impl_->view_dirty_ = true;
            }
        } else {
            if (ImGui::Button(paused_2d ? "Resume" : "Pause")) {
                const bool new_pause = !paused_2d;
                impl_->pause_color_ = new_pause;
                impl_->pause_depth_ = new_pause;
            }
            // A grid over the colour panels (2D Color, Preview), for lining a
            // scene up. Not over depth.
            ImGui::SameLine();
            ImGui::Checkbox("Grid", &impl_->grid_on_);
            ImGui::SameLine();
            {
                static const char* kGridModes[] = {"2x2", "3x3", "4x4"};
                ImGui::SetNextItemWidth(70.0f);
                ImGui::Combo("##grid_mode", &impl_->grid_mode_, kGridModes,
                             IM_ARRAYSIZE(kGridModes));
            }
        }

        const float mode_x = ImGui::GetWindowContentRegionMax().x - mode_block_w - 8.0f;
        ImGui::SameLine();
        ImGui::SetCursorPosX(mode_x);
        if (show_preview_btn) {
            if (ImGui::Button("Preview", ImVec2(preview_btn_w, 0.0f)))
                impl_->view_mode_ = Impl::ViewMode::Preview;
            ImGui::SameLine(0.0f, btn_gap);
        }
        if (ImGui::Button("2D", ImVec2(btn_w, 0.0f)))
            impl_->view_mode_ = Impl::ViewMode::View2D;
        if (show_3d_btn) {
            ImGui::SameLine(0.0f, btn_gap);
            if (ImGui::Button("3D", ImVec2(btn_w, 0.0f)))
                impl_->view_mode_ = Impl::ViewMode::View3D;
        }
        if (show_sparse_btn) {
            ImGui::SameLine(0.0f, btn_gap);
            if (ImGui::Button("Sparse", ImVec2(sparse_btn_w, 0.0f)))
                impl_->view_mode_ = Impl::ViewMode::Sparse;
        }
        if (calib_available) {
            ImGui::SameLine(0.0f, btn_gap);
            if (ImGui::Button("Calibration", ImVec2(calib_btn_w, 0.0f)))
                impl_->view_mode_ = Impl::ViewMode::Calibration;
        }
        }   // !session_mode
        // Keep the other sources' refresh cadence. NSDNet clouds are
        // rerasterized when a frame arrives or the view changes, even while paused.
        if (!impl_->stereo_cloud_) impl_->view_dirty_ = true;
        ImGui::End();

        ImGui::SetNextWindowPos(ImVec2(vp->Pos.x, vp->Pos.y), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(controls_w, vp->Size.y), ImGuiCond_Always);
        ImGui::SetNextWindowSizeConstraints(ImVec2(min_controls_w, vp->Size.y),
                                            ImVec2(max_controls_w, vp->Size.y));
        ImGui::Begin("Controls", nullptr,
                     ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoCollapse);
        impl_->controls_w_ = std::max(min_controls_w,
                                      std::min(ImGui::GetWindowSize().x, max_controls_w));
        ImGui::BeginDisabled(impl_->calib_busy_);
        ImGui::Separator();
        // The source choice, above everything it decides.
        if (!impl_->source_selector_.options.empty()) {
            OptionControl& src = impl_->source_selector_;
            ImGui::AlignTextToFramePadding();
            ImGui::TextUnformatted(src.label.c_str());
            int picked = -1;
            for (int i = 0; i < static_cast<int>(src.options.size()); ++i) {
                ImGui::SameLine();
                ImGui::PushID(1500 + i);
                if (ImGui::RadioButton(src.options[i].c_str(), src.selected == i) && src.selected != i)
                    picked = i;
                ImGui::PopID();
            }
            if (picked >= 0) {
                src.selected = picked;
                auto on_select = src.on_select;   // the call may replace the selector
                if (on_select) on_select(picked);
            }
            ImGui::Separator();
        }
        for (int s = 0; s < static_cast<int>(impl_->device_selectors_.size()); ++s) {
            Impl::DeviceSelectorState& state = impl_->device_selectors_[s];
            if (!state.selector.list_devices) continue;
            if (state.selector.visible && !state.selector.visible()) continue;
            ImGui::PushID(s);
            if (ImGui::CollapsingHeader(state.selector.title.c_str(), ImGuiTreeNodeFlags_DefaultOpen)) {
                // Once a row is selected, stop re-probing: a device already
                // opened by the caller (e.g. actively streaming) shouldn't
                // keep getting reopened every second just to refresh this list.
                int selected_row = -1;
                for (int i = 0; i < static_cast<int>(state.cache.size()); ++i) {
                    if (state.cache[i].selected) { selected_row = i; break; }
                }
                const bool refresh = selected_row < 0 || state.selector.refresh_while_selected;
                const double now = ImGui::GetTime();
                if (refresh && now >= state.refresh_at) {
                    state.cache = state.selector.list_devices();
                    state.refresh_at = now + 1.0;
                    if (selected_row >= 0 && selected_row < static_cast<int>(state.cache.size()))
                        state.cache[selected_row].selected = true;
                }
                if (state.cache.empty()) {
                    ImGui::TextDisabled("No devices found");
                } else {
                    for (int i = 0; i < static_cast<int>(state.cache.size()); ++i) {
                        DeviceEntry& entry = state.cache[i];
                        ImGui::PushID(i);
                        if (ImGui::Selectable(entry.label.c_str(), entry.selected)) {
                            for (auto& other : state.cache) other.selected = false;
                            entry.selected = true;
                            if (state.selector.on_select) state.selector.on_select(i);
                        }
                        ImGui::PopID();
                    }
                }
            }
            ImGui::PopID();
        }
        // A drop-down or a text field whose before_action names a button sits
        // directly above that button. The other drop-downs are drawn between
        // the device lists and the first button -- they qualify the devices
        // picked above, and Apply commits the whole set at once -- and the
        // other text fields just above the first button.
        const auto anchoredTo = [&](const std::string& anchor) {
            return !anchor.empty() &&
                std::any_of(impl_->actions_.begin(), impl_->actions_.end(),
                            [&](const ActionControl& a) { return a.label == anchor; });
        };
        // A callback is allowed to call setOptions(), which replaces the list
        // being walked. Once one has fired no more drop-downs are drawn this
        // frame; the new list shows on the next.
        bool options_replaced = false;
        const auto drawOption = [&](size_t o) {
            if (options_replaced || o >= impl_->options_.size()) return;
            OptionControl& option = impl_->options_[o];
            if (option.options.empty()) return;
            if (option.visible && !option.visible()) return;
            std::vector<const char*> items;
            items.reserve(option.options.size());
            for (const auto& text : option.options) items.push_back(text.c_str());
            int selected = std::max(0, std::min(option.selected,
                                                static_cast<int>(option.options.size()) - 1));
            ImGui::PushID(2000 + static_cast<int>(o));
            const bool changed = ImGui::Combo(option.label.c_str(), &selected,
                                              items.data(), static_cast<int>(items.size()));
            ImGui::PopID();
            option.selected = selected;
            if (changed) {
                // Copied first: the call may leave `option` dangling.
                auto on_select = option.on_select;
                options_replaced = true;
                if (on_select) on_select(selected);
            }
        };
        for (size_t o = 0; o < impl_->options_.size() && !options_replaced; ++o) {
            if (!anchoredTo(impl_->options_[o].before_action)) drawOption(o);
        }
        std::vector<char> field_drawn(impl_->text_fields_.size(), 0);
        const auto drawField = [&](size_t t) {
            if (t >= impl_->text_fields_.size() || field_drawn[t]) return;
            field_drawn[t] = 1;
            TextControl& field = impl_->text_fields_[t];
            if (field.visible && !field.visible()) return;
            // ImGui keeps the edit in progress itself and writes it back into
            // this buffer every frame, so a buffer rebuilt from `text` each
            // frame is enough -- as long as every change is copied back.
            char buf[1024];
            std::snprintf(buf, sizeof buf, "%s", field.text.c_str());
            ImGui::PushID(4000 + static_cast<int>(t));
            bool changed = false;
            if (field.browse) {
                // [path........][Browse] Label
                const ImGuiStyle& st = ImGui::GetStyle();
                const float browse_w = ImGui::CalcTextSize("Browse").x + 2.0f * st.FramePadding.x;
                const float label_w = ImGui::CalcTextSize(field.label.c_str(), nullptr, true).x;
                ImGui::SetNextItemWidth(std::max(80.0f, ImGui::GetContentRegionAvail().x - browse_w -
                                                            label_w - 2.0f * st.ItemInnerSpacing.x));
                changed = ImGui::InputTextWithHint("##text", field.hint.c_str(), buf, sizeof buf);
                ImGui::SameLine(0.0f, st.ItemInnerSpacing.x);
                if (ImGui::Button("Browse")) {
                    impl_->browse_target_ = field.label;
                    impl_->file_browser_.open(field.text, field.browse_extensions);
                }
                ImGui::SameLine(0.0f, st.ItemInnerSpacing.x);
                const std::string shown = field.label.substr(0, field.label.find("##"));
                ImGui::TextUnformatted(shown.c_str());
            } else {
                changed = ImGui::InputTextWithHint(field.label.c_str(), field.hint.c_str(),
                                                   buf, sizeof buf);
            }
            ImGui::PopID();
            if (changed) {
                const std::string text = buf;
                field.text = text;
                auto on_change = field.on_change;
                if (on_change) on_change(text);
            }
        };
        for (size_t t = 0; t < impl_->text_fields_.size(); ++t) {
            if (!anchoredTo(impl_->text_fields_[t].before_action)) drawField(t);
        }
        // A control can say it has nothing to offer in the current view. Asked
        // once per use rather than cached: the answer changes with the view and
        // the caller is the one that knows.
        const auto actionVisible = [&](const ActionControl& action) {
            return !action.visible || action.visible();
        };
        // Drop-downs first, then text fields, then the button itself.
        const auto drawAction = [&](int a) {
            ActionControl& action = impl_->actions_[a];
            for (size_t o = 0; o < impl_->options_.size() && !options_replaced; ++o) {
                if (impl_->options_[o].before_action == action.label) drawOption(o);
            }
            for (size_t t = 0; t < impl_->text_fields_.size(); ++t) {
                if (impl_->text_fields_[t].before_action == action.label) drawField(t);
            }
            ImGui::PushID(3000 + a);
            const bool pressed = ImGui::Button(action.label.c_str());
            if (action.on_click_count) {
                ImGui::SameLine();
                ImGui::SetNextItemWidth(ImGui::GetFontSize() * 6.0f);
                ImGui::InputInt("##count", &action.count);
                action.count = std::max(1, std::min(action.count, std::max(1, action.max_count)));
            }
            ImGui::PopID();
            if (pressed) {
                if (action.on_click_count) action.on_click_count(action.count);
                else if (action.on_click) action.on_click();
            }
        };
        // A grouped button is held back for the bottom of the panel; see
        // ActionControl::group.
        for (int a = 0; a < static_cast<int>(impl_->actions_.size()); ++a) {
            if (impl_->actions_[a].group.empty() && actionVisible(impl_->actions_[a]))
                drawAction(a);
        }
        if (!impl_->device_selectors_.empty() || !impl_->options_.empty() ||
            !impl_->text_fields_.empty() || !impl_->actions_.empty())
            ImGui::Separator();
        // One settings panel instead of parallel 2D/3D tabs. The hardware
        // controls address the same camera either way, so they are drawn once;
        // only the post-processing state is per-view, so the panel binds to the
        // set belonging to whichever view is currently rendered. Preview shows
        // the raw capture, which no filter touches, so the section is hidden.
        const bool show_post = impl_->view_mode_ != Impl::ViewMode::Preview;

        bool*  c_decimation = is_3d ? &impl_->filt_3d_color_decimation_ : &impl_->filt_color_decimation_;
        int*   c_dec_mag    = is_3d ? &impl_->filt_3d_color_decimation_magnitude_ : &impl_->filt_color_decimation_magnitude_;

        detail::DispFilterSettings& dset = is_3d ? impl_->filt3d_ : impl_->filt2d_;

        // Visible text names the view the sliders act on; the ## id stays fixed
        // so the tree keeps its open/closed state across view switches.
        if (is_3d && impl_->stereo_cloud_ && ImGui::CollapsingHeader("Point Cloud Filters")) {
            if (ImGui::Checkbox("Surface triangles", &impl_->surface_mesh_)) impl_->view_dirty_ = true;
            if (impl_->surface_mesh_ && ImGui::SliderFloat("Max depth edge (m)",
                    &impl_->surface_depth_edge_m_, 0.005f, 0.3f, "%.3f")) impl_->view_dirty_ = true;
            int neighbors = impl_->stereo_outlier_neighbors_.load();
            if (ImGui::SliderInt("Neighbors within 6 cm", &neighbors, 0, 16))
                impl_->stereo_outlier_neighbors_.store(neighbors);
            float leaf = impl_->stereo_voxel_leaf_m_.load();
            if (ImGui::SliderFloat("Voxel size (m)", &leaf, 0.f, 0.2f, "%.3f"))
                impl_->stereo_voxel_leaf_m_.store(leaf < 0.001f ? 0.f : leaf);
        }
        const char* c_post_label = is_3d ? "Post-Processing (3D)##color" : "Post-Processing (2D)##color";
        const char* d_post_label = is_3d ? "Post-Processing (3D)##depth" : "Post-Processing (2D)##depth";

        if (impl_->opts.show_color &&
            ImGui::CollapsingHeader("Color", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Indent();
            impl_->drawColorHardwareControls("cam");
            if (show_post && ImGui::TreeNode(c_post_label)) {
                ImGui::Checkbox("Decimation##c", c_decimation);
                if (*c_decimation)
                    ImGui::SliderInt("  Magnitude##c", c_dec_mag, 2, 4);
                ImGui::TreePop();
            }
            ImGui::Unindent();
        }

        if (impl_->opts.show_depth &&
            ImGui::CollapsingHeader("Depth", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::Indent();
            if (show_post && ImGui::TreeNode(d_post_label)) {
                impl_->drawDepthFilterPanel(dset);
                ImGui::TreePop();
            }
            ImGui::Unindent();
        }
        // Grouped buttons, last in the panel. Walked in the order the caller
        // gave them so a group's header appears where its first button does,
        // and each header is opened once however many buttons share it.
        std::vector<std::string> drawn_groups;
        for (int a = 0; a < static_cast<int>(impl_->actions_.size()); ++a) {
            const std::string& group = impl_->actions_[a].group;
            if (group.empty()) continue;
            if (std::find(drawn_groups.begin(), drawn_groups.end(), group) != drawn_groups.end())
                continue;
            drawn_groups.push_back(group);
            // Check before drawing anything: a header with no buttons under it
            // is worse than no header, and the separator above it would stay
            // behind as a stray line.
            bool any = false;
            for (int b = a; b < static_cast<int>(impl_->actions_.size()); ++b) {
                if (impl_->actions_[b].group == group && actionVisible(impl_->actions_[b])) {
                    any = true;
                    break;
                }
            }
            if (!any) continue;
            ImGui::Separator();
            if (!ImGui::CollapsingHeader(group.c_str(), ImGuiTreeNodeFlags_DefaultOpen)) continue;
            ImGui::Indent();
            const std::string* section = nullptr;
            for (int b = a; b < static_cast<int>(impl_->actions_.size()); ++b) {
                const ActionControl& action = impl_->actions_[b];
                if (action.group != group || !actionVisible(action)) continue;
                if (!action.section.empty() && (!section || *section != action.section))
                    ImGui::SeparatorText(action.section.c_str());
                section = &action.section;
                drawAction(b);
            }
            ImGui::Unindent();
        }
        ImGui::EndDisabled();
        // A Browse button's picker. Drawn from this window, which opened it;
        // the file picked goes to the field it was opened for, if that field
        // is still there.
        {
            std::string picked;
            if (impl_->file_browser_.draw(picked)) {
                for (TextControl& field : impl_->text_fields_) {
                    if (field.label != impl_->browse_target_) continue;
                    field.text = picked;
                    auto on_change = field.on_change;
                    if (on_change) on_change(picked);
                    break;
                }
                impl_->browse_target_.clear();
            }
        }
        ImGui::End();

        if (impl_->view_mode_ == Impl::ViewMode::Preview) {
            // Raw left/right side by side, straight from the capture source.
            const float half_w = view_w * 0.5f;
            ImGui::SetNextWindowPos(ImVec2(view_x, view_y), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(half_w, view_h), ImGuiCond_Always);
            impl_->drawImagePanel("Preview Left", impl_->left_tex, impl_->left_w,
                                  impl_->left_h, impl_->have_left, nullptr, 0.001, true);
            ImGui::SetNextWindowPos(ImVec2(view_x + half_w, view_y), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(view_w - half_w, view_h), ImGuiCond_Always);
            impl_->drawImagePanel("Preview Right", impl_->right_tex, impl_->right_w,
                                  impl_->right_h, impl_->have_right, nullptr, 0.001, true);
            impl_->drawInfoOverlay(impl_->preview_info_, view_x, view_y, view_w, view_h);
        } else if (impl_->view_mode_ == Impl::ViewMode::View2D) {
            const bool show_color = impl_->opts.show_color;
            const bool show_depth = impl_->opts.show_depth && impl_->depth_supplied_;
            const float color_panel_h = (show_color && show_depth) ? view_h * 0.5f : view_h;
            if (impl_->opts.show_color) {
                ImGui::SetNextWindowPos(ImVec2(view_x, view_y), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(view_w, color_panel_h), ImGuiCond_Always);
                impl_->drawImagePanel("2D Color", impl_->color_tex, impl_->color_w, impl_->color_h,
                                      impl_->have_color, nullptr, 0.001, true,
                                      impl_->color_pair_split_.load());
            }
            if (show_depth) {
                const float depth_y = show_color ? view_y + color_panel_h : view_y;
                const float depth_h = show_color ? view_h - color_panel_h : view_h;
                ImGui::SetNextWindowPos(ImVec2(view_x, depth_y), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(view_w, depth_h), ImGuiCond_Always);
                impl_->drawImagePanel("2D Depth", impl_->depth_tex, impl_->depth_w, impl_->depth_h,
                                      impl_->have_depth, &impl_->depth_hover_z16_,
                                      impl_->depth_hover_scale_);
            }
            impl_->drawInfoOverlay(impl_->view2d_info_, view_x, view_y, view_w, view_h);
        } else if (impl_->view_mode_ == Impl::ViewMode::Calibration) {
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
            impl_->calib_view_->draw(view_x, view_y, view_w, view_h);
#endif
        } else if (impl_->view_mode_ == Impl::ViewMode::Validation) {
            const float panel_h = impl_->drawValidationPanel(view_x, view_y, view_w);
            if (view_h - panel_h > 40.0f) {
                const detail::LiveValidationResult r = impl_->validation_.result();
                // The box from the current setting rather than the last
                // result, which is empty for a frame after every move. Sized
                // against the measured frame, or the picture until one is in.
                float roi[4] = {0, 0, 0, 0};
                const int fw = r.valid ? r.frame_w : impl_->depth_w;
                const int fh = r.valid ? r.frame_h : impl_->depth_h;
                int bx = 0, by = 0, bw = 0, bh = 0;
                const bool have_roi = impl_->validation_.roiRect(fw, fh, bx, by, bw, bh);
                if (have_roi) {
                    roi[0] = static_cast<float>(bx) / fw;
                    roi[1] = static_cast<float>(by) / fh;
                    roi[2] = static_cast<float>(bx + bw) / fw;
                    roi[3] = static_cast<float>(by + bh) / fh;
                }
                ImGui::SetNextWindowPos(ImVec2(view_x, view_y + panel_h), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(view_w, view_h - panel_h), ImGuiCond_Always);
                if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) impl_->roi_dragging_ = false;
                detail::LiveValidation& lv = impl_->validation_;
                impl_->drawImagePanel("Validation Depth", impl_->depth_tex, impl_->depth_w,
                                      impl_->depth_h, impl_->have_depth,
                                      &impl_->depth_hover_z16_, impl_->depth_hover_scale_,
                                      false, 0.0f, have_roi ? roi : nullptr,
                                      [&lv](float fx, float fy) { lv.setRoiCenter(fx, fy); });
            }
        } else if (impl_->view_mode_ == Impl::ViewMode::Sparse &&
                   !impl_->sparse_.sliders.empty()) {
            // The sparse-mode panel, and the depth it shapes under it.
            const float panel_h = impl_->drawSparsePanel(view_x, view_y, view_w, view_h * 0.7f);
            const bool show_depth = impl_->opts.show_depth && impl_->depth_supplied_;
            if (show_depth && view_h - panel_h > 40.0f) {
                ImGui::SetNextWindowPos(ImVec2(view_x, view_y + panel_h), ImGuiCond_Always);
                ImGui::SetNextWindowSize(ImVec2(view_w, view_h - panel_h), ImGuiCond_Always);
                impl_->drawImagePanel("Sparse Depth", impl_->depth_tex, impl_->depth_w,
                                      impl_->depth_h, impl_->have_depth,
                                      &impl_->depth_hover_z16_, impl_->depth_hover_scale_);
            }
        } else if (impl_->view_mode_ == Impl::ViewMode::Sparse) {
            // No camera with a sparse mode: say so.
            ImGui::SetNextWindowPos(ImVec2(view_x, view_y), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(view_w, view_h), ImGuiCond_Always);
            ImGui::Begin("Sparse", nullptr,
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoCollapse);
            const char* kNotice = "Preparing Feature:Currently not supported on this Version.";
            const ImVec2 avail = ImGui::GetContentRegionAvail();
            const ImVec2 text = ImGui::CalcTextSize(kNotice);
            ImGui::SetCursorPos(ImVec2(
                ImGui::GetCursorPosX() + std::max(0.0f, (avail.x - text.x) * 0.5f),
                ImGui::GetCursorPosY() + std::max(0.0f, (avail.y - text.y) * 0.5f)));
            ImGui::TextUnformatted(kNotice);
            ImGui::End();
        } else if (impl_->view_mode_ == Impl::ViewMode::View3D && impl_->opts.show_3d) {
            ImGui::SetNextWindowPos(ImVec2(view_x, view_y), ImGuiCond_Always);
            ImGui::SetNextWindowSize(ImVec2(view_w, view_h), ImGuiCond_Always);
            ImGui::Begin("3D Point Cloud", nullptr,
                         ImGuiWindowFlags_NoMove | ImGuiWindowFlags_NoResize |
                         ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoScrollWithMouse);
        // Rerasterize only for a new cloud or changed view to avoid stutter, and
        // only while the 3D view is showing: this is a software rasteriser on
        // the render thread, and the 2D and Preview views never display it.
        if (impl_->view_dirty_ && impl_->view_mode_ == Impl::ViewMode::View3D &&
            impl_->opts.show_3d) {
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
            if (impl_->cloud_on_device_) {
                impl_->rasterDeviceCloud();
            } else
#endif
            {
                impl_->rasterCloud();
                cv::Mat rgba = cudaCvtColor(impl_->canvas_, cv::COLOR_BGR2RGBA);
                if (rgba.empty()) cv::cvtColor(impl_->canvas_, rgba, cv::COLOR_BGR2RGBA);
                impl_->uploadRGBA(impl_->cloud_tex, impl_->cloud_w, impl_->cloud_h, rgba);
            }
            impl_->view_dirty_ = false;
        }

        if (impl_->view_mode_ == Impl::ViewMode::View3D && impl_->opts.show_3d) {
            ImVec2 avail = ImGui::GetContentRegionAvail();
            const float kInfoH = ImGui::GetTextLineHeightWithSpacing();
            const int canvas_w = impl_->canvasWidth(), canvas_h = impl_->canvasHeight();
            float scale = canvas_w > 0 && canvas_h > 0
                ? std::min(avail.x / (float)canvas_w, (avail.y - kInfoH) / (float)canvas_h)
                : 0.0f;
            if (scale <= 0.0f) scale = 1.0f;
            const ImVec2 image_size(canvas_w * scale, canvas_h * scale);
            const float offset_x = std::max(0.0f, (avail.x - image_size.x) * 0.5f);
            const float offset_y = std::max(0.0f, (avail.y - kInfoH - image_size.y) * 0.5f);
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + offset_x);
            ImGui::SetCursorPosY(ImGui::GetCursorPosY() + offset_y);
            if (impl_->cloud_tex != 0) {
                ImGui::Image((ImTextureID)(intptr_t)impl_->cloud_tex, image_size);
                impl_->drawMeasureOverlay(ImGui::GetItemRectMin(), scale);
            }

            if (ImGui::IsItemHovered()) {
                ImGuiIO& io = ImGui::GetIO();
                const ImVec2 mp = ImGui::GetMousePos();
                const ImVec2 p0 = ImGui::GetItemRectMin();
                const int cxp = static_cast<int>((mp.x - p0.x) / scale);
                const int cyp = static_cast<int>((mp.y - p0.y) / scale);
                std::vector<float> wd, wx, wy;
                int wx0 = 0, wy0 = 0, ww = 0, wh = 0;
                if (impl_->readCloudWindow(cxp, cyp, 1, 1, wx0, wy0, ww, wh, wd, wx, wy) &&
                    wd[0] > 0.0f)
                    ImGui::SetTooltip("%.2f m", wd[0]);
                if (impl_->measure_mode_) {
                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                        // The nearest drawn point within R pixels of the click.
                        const int R = 8;
                        int pick = -1;
                        if (impl_->readCloudWindow(cxp - R, cyp - R, 2 * R + 1, 2 * R + 1,
                                                   wx0, wy0, ww, wh, wd, wx, wy)) {
                            float best = 1e30f;
                            for (int r = 0; r < wh; ++r)
                                for (int c = 0; c < ww; ++c) {
                                    const int i = r * ww + c;
                                    if (wd[i] <= 0.0f) continue;
                                    const float dx = float(wx0 + c - cxp), dy = float(wy0 + r - cyp);
                                    const float d = dx*dx + dy*dy;
                                    if (d < best) { best = d; pick = i; }
                                }
                        }
                        if (pick >= 0) {
                            const float px3 = wx[pick];
                            const float py3 = wy[pick];
                            const float dz = wd[pick];
                            if (impl_->mpt_a_valid_ && impl_->mpt_b_valid_) {
                                impl_->mpt_a_valid_ = impl_->mpt_b_valid_ = false;
                            }
                            if (!impl_->mpt_a_valid_) {
                                impl_->mpt_a_x_ = px3; impl_->mpt_a_y_ = py3; impl_->mpt_a_z_ = dz;
                                impl_->mpt_a_valid_ = true;
                            } else {
                                impl_->mpt_b_x_ = px3; impl_->mpt_b_y_ = py3; impl_->mpt_b_z_ = dz;
                                impl_->mpt_b_valid_ = true;
                            }
                            impl_->view_dirty_ = true;
                        }
                    }
                    if (ImGui::IsMouseClicked(ImGuiMouseButton_Right)) {
                        impl_->mpt_a_valid_ = impl_->mpt_b_valid_ = false;
                        impl_->view_dirty_ = true;
                    }
                } else {
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Left)) {
                        // Drag direction matches the RealSense viewer, which is
                        // what users coming from rs-pointcloud expect: there
                        // (examples/example.hpp) the accumulation is
                        // `yaw -= dx; pitch += dy`, applied as glRotated(yaw, 0,1,0)
                        // and glRotated(pitch, 1,0,0). The rotation below is the
                        // same R_y/R_x on the same axes, so only the horizontal
                        // sign had to change -- dragging left now turns the cloud
                        // left rather than right.
                        if (impl_->stereo_cloud_) {
                            constexpr float radians_per_pixel = 0.00523598776f;
                            constexpr float pitch_limit = 1.55334303f;
                            impl_->yaw_ = std::remainder(impl_->yaw_ + io.MouseDelta.x * radians_per_pixel,
                                                         6.28318531f);
                            impl_->pitch_ = std::clamp(impl_->pitch_ + io.MouseDelta.y * radians_per_pixel,
                                                       -pitch_limit, pitch_limit);
                        } else {
                            impl_->yaw_ -= io.MouseDelta.x * 0.01f;
                            impl_->pitch_ += io.MouseDelta.y * 0.01f;
                        }
                        impl_->view_dirty_ = true;
                    }
                    if (ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
                        if (impl_->stereo_cloud_) {
                            impl_->pan_offset_x_ = std::clamp(
                                impl_->pan_offset_x_ + io.MouseDelta.x * canvas_w / 960.f,
                                -4.f * canvas_w, 4.f * canvas_w);
                            impl_->pan_offset_y_ = std::clamp(
                                impl_->pan_offset_y_ + io.MouseDelta.y * canvas_h / 960.f,
                                -4.f * canvas_h, 4.f * canvas_h);
                        } else {
                            impl_->pan_offset_x_ += io.MouseDelta.x / scale;
                            impl_->pan_offset_y_ += io.MouseDelta.y / scale;
                        }
                        impl_->view_dirty_ = true;
                    }
                }
                if (std::isfinite(io.MouseWheel) && io.MouseWheel != 0.0f) {
                    // One ImGui wheel step is about ten Wayland axis units.
                    impl_->zoom_ = std::clamp(impl_->zoom_ * std::exp(io.MouseWheel * 0.2f),
                                              0.1f, 10.0f);
                    impl_->view_dirty_ = true;
                }
            }

            if (impl_->pause_3d_)
                ImGui::TextDisabled("(paused)  |  points=%zu", impl_->cloudPointCount());
            else if (impl_->measure_mode_)
                ImGui::TextDisabled("L-click: pick point  R-click: clear  wheel: zoom  |  points=%zu",
                                    impl_->cloudPointCount());
            else
                ImGui::TextDisabled("L-drag: rotate  R-drag: pan  wheel: zoom  |  points=%zu",
                                    impl_->cloudPointCount());
        }
        ImGui::End();
    }
        if (log_h > 0.0f)
            Impl::drawLogStrip(log_lines, view_x, view_y + view_h, view_w, log_h);

        // setOverlayText(): one line in a dark box at the views' centre, over
        // whatever they still show.
        std::string overlay;
        {
            std::lock_guard<std::mutex> lk(impl_->overlay_mtx_);
            overlay = impl_->overlay_text_;
        }
        if (!overlay.empty()) {
            ImDrawList* dl = ImGui::GetForegroundDrawList();
            const ImVec2 ts = ImGui::CalcTextSize(overlay.c_str());
            const ImVec2 c(view_x + view_w * 0.5f, view_y + view_h * 0.5f);
            const ImVec2 pad(24.0f, 14.0f);
            dl->AddRectFilled(ImVec2(c.x - ts.x * 0.5f - pad.x, c.y - ts.y * 0.5f - pad.y),
                              ImVec2(c.x + ts.x * 0.5f + pad.x, c.y + ts.y * 0.5f + pad.y),
                              IM_COL32(20, 20, 24, 220), 6.0f);
            dl->AddText(ImVec2(c.x - ts.x * 0.5f, c.y - ts.y * 0.5f), IM_COL32(235, 235, 235, 255),
                        overlay.c_str());
        }
    }

    ImGui::Render();
    int fb_w, fb_h; glfwGetFramebufferSize(impl_->window, &fb_w, &fb_h);
    glViewport(0, 0, fb_w, fb_h);
    glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
    glClear(GL_COLOR_BUFFER_BIT);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());
    glfwSwapBuffers(impl_->window);
    return true;
}

void ImageViewer::setHardwareControls(HardwareControls controls) {
    impl_->hw_controls_ = std::move(controls);
    impl_->syncHardwareControlValues();
}

void ImageViewer::setDeviceSelector(DeviceSelector selector) {
    std::vector<DeviceSelector> selectors;
    selectors.push_back(std::move(selector));
    setDeviceSelectors(std::move(selectors));
}

void ImageViewer::setDeviceSelectors(std::vector<DeviceSelector> selectors) {
    impl_->device_selectors_.clear();
    for (auto& selector : selectors) {
        impl_->device_selectors_.push_back({std::move(selector), {}, 0.0});
    }
}

void ImageViewer::setOptions(std::vector<OptionControl> options) {
    impl_->options_ = std::move(options);
}

void ImageViewer::setActions(std::vector<ActionControl> actions) {
    impl_->actions_ = std::move(actions);
}

void ImageViewer::setTextFields(std::vector<TextControl> fields) {
    impl_->text_fields_ = std::move(fields);
}

void ImageViewer::setSourceSelector(OptionControl selector) {
    impl_->source_selector_ = std::move(selector);
}

void ImageViewer::shutdown() {
    if (!impl_->initialized) return;
    {
        std::lock_guard<std::mutex> lk(impl_->wake_mtx_);
        impl_->wake_ok_ = false;
    }

    // Stop and join the worker before cleaning up GL.
    impl_->worker_run_ = false;
    impl_->in_cv_.notify_all();
    if (impl_->worker_.joinable()) impl_->worker_.join();
#if defined(CNDCAM_IMAGEVIEWER_CUDA_GL)
    detail::destroyCudaGlTexture(impl_->color_cuda_gl_);
    detail::destroyCudaGlTexture(impl_->depth_cuda_gl_);
    impl_->color_cuda_gl_ = nullptr;
    impl_->depth_cuda_gl_ = nullptr;
    {
        std::lock_guard<std::mutex> lk(impl_->stereo_mtx_);
        detail::destroyCudaGlTexture(impl_->left_cuda_gl_);
        detail::destroyCudaGlTexture(impl_->right_cuda_gl_);
        impl_->left_cuda_gl_ = nullptr;
        impl_->right_cuda_gl_ = nullptr;
    }
    detail::destroyCudaFilters(impl_->cuda_filters_);
    impl_->cuda_filters_ = nullptr;
    detail::destroyCudaFilters(impl_->cuda_filters_3d_);
    impl_->cuda_filters_3d_ = nullptr;
    detail::destroyCudaCloud(impl_->cuda_cloud_);
    impl_->cuda_cloud_ = nullptr;
    detail::destroyCudaGlTexture(impl_->cloud_cuda_gl_);
    impl_->cloud_cuda_gl_ = nullptr;
#endif

    glfwMakeContextCurrent(impl_->window);
#if defined(CNDCAM_IMAGEVIEWER_CALIBRATION)
    if (impl_->calib_view_) impl_->calib_view_->releaseGl();
    impl_->calib_view_.reset();
#endif
    if (impl_->left_tex) glDeleteTextures(1, &impl_->left_tex);
    if (impl_->right_tex) glDeleteTextures(1, &impl_->right_tex);
    if (impl_->color_tex) glDeleteTextures(1, &impl_->color_tex);
    if (impl_->depth_tex) glDeleteTextures(1, &impl_->depth_tex);
    if (impl_->cloud_tex) glDeleteTextures(1, &impl_->cloud_tex);
    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
    if (impl_->window) glfwDestroyWindow(impl_->window);
    glfwTerminate();
    impl_->initialized = false;
}

} // namespace viewer
} // namespace cndcam
