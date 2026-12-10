// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Camera/Bayer replay: GPU ISP -> GPU rectify -> GPU NSDNet.
#include <cndcam/factory.hpp>
#include <cndcam/calc_depth_factory.hpp>
#include <cndcam/icalc_depth.hpp>
#include <cndcam/stereo_pipeline.hpp>
#include <cndcam/rectify.hpp>
#include <cndcam/rectify_params.hpp>
#include <cndcam/calib_store.hpp>
#include <cndcam/stereo_capabilities.hpp>
#include <opencv2/opencv.hpp>
#include "cndcam_isp.hpp"
#include "gpu_runtime.hpp"

#include <csignal>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <utility>
#include <vector>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
// Signal handlers only set a flag. Normal control flow performs SDK cleanup
// after the current capture/GPU call returns; no driver calls run in a handler.
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

// A failed SDK call carries its reason (DeviceNotFound, PermissionDenied, ...).
void require(const cndcam::Status& status, const std::string& what) {
    if (!status.ok()) throw std::runtime_error(what + ": " + status.toString());
}

template<class T>
T setting(const cv::FileStorage& json, const char* key, T fallback) {
    T value = fallback;
    if (!json[key].empty()) json[key] >> value;
    return value;
}

// Borrow the Mat's storage, including its actual row stride. The caller must
// retain the owning Mat while the SDK consumes this non-owning host view.
cndcam::ImageBuffer image(const cv::Mat& mat, cndcam::PixelFormat format) {
    return {mat.data, mat.cols, mat.rows, static_cast<int>(mat.step), format};
}

// Build a display-only host view without copying pixels. A CUDA pointer must
// first be downloaded explicitly; it cannot be wrapped as a normal cv::Mat.
cv::Mat bgrView(const cndcam::ImageBuffer& buffer) {
    require(!buffer.empty() && buffer.format == cndcam::PixelFormat::BGR8,
            "Expected a host BGR8 image from capture/rectification");
    return cv::Mat(buffer.height, buffer.width, CV_8UC3,
                   const_cast<uint8_t*>(buffer.data), buffer.stride);
}

// Headerless, tightly packed little-endian uint16 Bayer samples, one per pixel.
// RAW10/RAW12 packed files and padded camera dumps require a different loader.
cv::Mat loadBayer16(const std::string& path, int width, int height) {
    const auto expected = static_cast<uintmax_t>(width) * height * sizeof(uint16_t);
    require(std::filesystem::is_regular_file(path), "Raw image not found: " + path);
    require(std::filesystem::file_size(path) == expected,
            "Bayer16 file size must equal width * height * 2: " + path);
    cv::Mat raw(height, width, CV_16UC1);
    std::ifstream file(path, std::ios::binary);
    require(bool(file.read(reinterpret_cast<char*>(raw.data),
                           static_cast<std::streamsize>(expected))),
            "Cannot read Bayer16 image: " + path);
    // Jetson is little-endian, but keep file interpretation independent of the
    // host byte order. This byte swap does not change Bayer R/G/B positions.
    const uint16_t endian = 1;
    if (*reinterpret_cast<const uint8_t*>(&endian) != 1) {
        for (int y = 0; y < raw.rows; ++y) {
            auto* row = raw.ptr<uint16_t>(y);
            for (int x = 0; x < raw.cols; ++x)
                row[x] = static_cast<uint16_t>((row[x] >> 8) | (row[x] << 8));
        }
    }
    return raw;
}

// Four-letter names describe the top-left 2x2 sensor cell, not the byte order
// of the demosaiced BGR8 output. Choosing the wrong pattern can swap red/blue.
nexell::swisp::BayerPattern bayerPattern(const std::string& name) {
    if (name == "RGGB") return nexell::swisp::BayerPattern::Rggb;
    if (name == "GRBG") return nexell::swisp::BayerPattern::Grbg;
    if (name == "GBRG") return nexell::swisp::BayerPattern::Gbrg;
    if (name == "BGGR") return nexell::swisp::BayerPattern::Bggr;
    throw std::runtime_error("raw_bayer_pattern must be RGGB, GRBG, GBRG or BGGR");
}

cndcam::Intrinsics intrinsics(const cndcam::CameraIntrinsics& src) {
    cndcam::Intrinsics dst;
    dst.width = src.width; dst.height = src.height;
    dst.fx = src.fx; dst.fy = src.fy; dst.cx = src.cx; dst.cy = src.cy;
    return dst;
}
} // namespace

int main(int argc, char** argv) {
    try {
        require(argc == 2, "Usage: tutorial_stereo /path/to/config.json");
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        // Keep OpenCV CPU work single-threaded for repeatable tutorial timings.
        // SDK capture threads and CUDA/TensorRT execution are independent.
        cv::setNumThreads(1);
        const auto config = std::filesystem::absolute(argv[1]);
        cv::FileStorage json(config.string(), cv::FileStorage::READ |
                                              cv::FileStorage::FORMAT_JSON);
        require(json.isOpened(), "Cannot read config: " + config.string());
        // Resolve relative assets beside the JSON file, regardless of cwd.
        // An absolute asset path remains absolute under filesystem path joining.
        const auto path = [&](const char* key) {
            const auto value = setting<std::string>(json, key, "");
            if (value.empty()) return std::string();
            return (config.parent_path() / value).lexically_normal().string();
        };
        // The SW ISP's module profile, relative to config.json like every
        // path here. Empty: the one installed with the library. A colour
        // calibration named here replaces the one the module names.
        nexell::swisp::ProfileParams isp_profile;
        isp_profile.module_profile = path("module_profile");
        isp_profile.awb_calibration = path("white_balance_calibration");
        const int width = setting(json, "width", 1920);
        const int height = setting(json, "height", 1080);
        const int mode = setting(json, "sensor_mode", 3);
        const int info_duration = setting(json, "info_duration", 0);
        require(info_duration >= 0, "info_duration must be non-negative");
        const auto output_mode = setting<std::string>(json, "output_mode", "disparity");
        require(output_mode.empty() || output_mode == "disparity" || output_mode == "depth" ||
                output_mode == "depth_color",
                "output_mode must be empty, disparity, depth or depth_color");
        const bool show_depth_color = output_mode == "depth_color";
        const bool show_depth = output_mode == "depth" || show_depth_color;
        const char* output_window = show_depth_color ? "Depth (color)" :
                                    show_depth ? "Depth (mm)" : "Disparity";
        require(width > 0 && height > 0,
                "width and height must be positive");
        require(std::filesystem::is_regular_file(path("engine")), "engine file not found");

        // 1. Load the calibration for the actual camera resolution, before resize.
        cndcam::StereoCalibration calibration;
        cndcam::StereoRectifyParams rectify_params;
        cndcam::CalibrationModeQuery query;
        query.out_w = width; query.out_h = height; query.sensor_mode = mode;
        std::string why;
        const auto calibration_path = path("calibration");
        if (calibration_path.empty()) {
            cndcam::GmslEepromStore store;
            require(store.open(cndcam::CameraSide::Left, why),
                    "Calibration EEPROM open failed: " + why);
            std::string document;
            require(store.readDocument(document, calibration, why),
                    "Calibration EEPROM read failed: " + why);
            std::cout << "[tutorial] Calibration from EEPROM: " << store.location() << '\n';
        } else {
            require(cndcam::loadStereoCalibrationYaml(calibration_path, calibration, &why),
                    "Calibration load failed: " + why);
        }
        const bool selected = cndcam::selectStereoRectifyParams(
            calibration, query, rectify_params, &why);
        require(selected, "Calibration mode selection failed: " + why);
        // Camera/Bayer replay requires CUDA below; BGR files may still use
        // CPU rectification when CUDA is unavailable.
        cndcam::Rectifier rectifier(rectify_params, cndcam::RectifyDevice::Auto);
        require(rectifier.ready(), "Rectifier initialization failed");
        // A fixed display range for short and long baseline modules.
        const bool short_range = rectify_params.baseline_m < 0.04;
        const double depth_color_min_mm = short_range ? 70.0 : 190.0;
        const double depth_color_max_mm = short_range ? 940.0 : 2830.0;
        if (show_depth_color)
            std::cout << "[tutorial] Depth color display range: " << depth_color_min_mm
                      << " .. " << depth_color_max_mm << " mm\n";
        const bool cuda_rectification = rectifier.hasCudaOutput();
        std::cout << "[tutorial] Rectification backend: "
                  << (cuda_rectification ? "CUDA" : "CPU") << '\n';

        // File insertion points:
        // before_isp     : Bayer16 -> GPU ISP -> GPU rectify -> calcCuda
        // before_rectify : BGR file -> host-input rectify -> calc
        // after_rectify  : BGR file -> calc (no additional rectification)
        // Without file paths, grab GPU BGR frames from the real GMSL source.
        const auto left_path = path("left_image"), right_path = path("right_image");
        const bool offline = !left_path.empty() || !right_path.empty();
        const auto insert_at = setting<std::string>(json, "force_to_insert", "before_rectify");
        require(insert_at == "before_isp" || insert_at == "before_rectify" ||
                insert_at == "after_rectify",
                "force_to_insert must be before_isp, before_rectify or after_rectify");
        const bool insert_before_isp = offline && insert_at == "before_isp";
        const bool insert_after_rectify = offline && insert_at == "after_rectify";
        const bool gpu_input = !offline || insert_before_isp;
        const int cndcam_isp_en = insert_before_isp ? setting(json, "cndcam_isp_en", 0) : 0;
        require(cndcam_isp_en == 0 || cndcam_isp_en == 1, "cndcam_isp_en must be 0 or 1");
        // Display is controlled by output_mode for every input path.
        const bool show_windows = !output_mode.empty();
        if (gpu_input) {
            require(cudaRuntimeLinked(), "Camera/before_isp requires CUDA Toolkit at tutorial configure time");
            require(cuda_rectification, "Camera/before_isp requires a CUDA rectifier (CNDCAM_WITH_CUDA=ON)");
        }

        // 2. Camera/Bayer replay stays on the device; BGR files use host calc().
        auto depth = cndcam::createCalcDepth("nsdnet");
        require(bool(depth), "SDK was built without the nsdnet backend");
        cndcam::StereoParams params;
        params.width = width; params.height = height;
        // Optional result sampling only: calibration and model input sizes stay
        // unchanged. A zero pair preserves the original input-sized results.
        params.output_width = setting(json, "output_width", 0);
        params.output_height = setting(json, "output_height", 0);
        params.model_path = path("engine");
        // Request float disparity readback only when the viewer uses it.
        // Headless/depth-display runs keep that model output on the device.
        params.model_disparity_output = show_windows && !show_depth;
        // ISP/files supply BGR8. The packer writes model channels in RGB order
        // directly, avoiding a separate BGR -> RGB image conversion.
        params.model_input_rgb = true;
        params.model_letterbox = true;
        params.model_mean_std_en = setting(json, "mean_std_en", 1) != 0;
        const double mean[] = {0.485, 0.456, 0.406};
        const double stddev[] = {0.229, 0.224, 0.225};
        for (int c = 0; c < 3; ++c) {
            params.model_mean[c] = mean[c]; params.model_std[c] = stddev[c];
        }
        // Metric depth uses the rectified camera model and baseline. The SDK
        // scales fx to the model input width before evaluating Z = fx * B / d.
        params.left_intrinsics = intrinsics(rectifier.leftRectifiedIntrinsics());
        params.right_intrinsics = intrinsics(rectifier.rightRectifiedIntrinsics());
        params.baseline_m = rectifier.baseline();
        require(depth->open(params), "NSDNet engine initialization failed");
        const auto output_intrinsics = depth->intrinsics();
        std::cout << "[tutorial] Depth output: " << output_intrinsics.width
                  << 'x' << output_intrinsics.height << '\n';
        if (gpu_input)
            require(depth->supportsCudaInput(), "Camera/before_isp requires NSDNet CUDA input support");

        // 3. Optional still pair makes the same loop usable without cameras.
        cv::Mat left, right, raw_left, raw_right;
        // Load each file once and replay its pixels from memory. Record startup
        // I/O/decode cost separately; it is never added to per-pair compute time.
        double left_load_ms = 0, right_load_ms = 0;
        const auto load_file = [&](const std::string& filename, double& load_ms) {
            const auto start = std::chrono::steady_clock::now();
            cv::Mat loaded_image = insert_before_isp ? loadBayer16(filename, width, height)
                                                    : cv::imread(filename);
            load_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - start).count();
            return loaded_image;
        };
        std::unique_ptr<CndCamIsp> raw_isp;
        std::unique_ptr<DirectIsp> direct_isp;
        nexell::swisp::BayerPattern raw_pattern = nexell::swisp::BayerPattern::Gbrg;
        std::shared_ptr<cndcam::IStereoRawSource> camera;
        if (offline) {
            /*
             * ================================================================================
             * Step 1. Prepare Image
             */
            require(!left_path.empty() && !right_path.empty(), "Provide both image paths");
            if (insert_before_isp) {
                raw_left = load_file(left_path, left_load_ms);
                raw_right = load_file(right_path, right_load_ms);
                const auto pattern_name = setting<std::string>(json, "raw_bayer_pattern", "GBRG");
                raw_pattern = bayerPattern(pattern_name);
                // Both choices return GPU BGR8 views. CndCamIsp adds camera-like
                // statistics, filters and control arithmetic, not sensor I/O.
                if (cndcam_isp_en == 1) {
                    raw_isp = std::make_unique<CndCamIsp>(json, width, height, mode, raw_pattern,
                                                          isp_profile);
                } else {
                    direct_isp = std::make_unique<DirectIsp>(json, width, height, raw_pattern,
                                                             isp_profile);
                }
                std::cout << "[tutorial] Bayer16 LE input: " << pattern_name << '\n';
            } else {
                left = load_file(left_path, left_load_ms);
                right = load_file(right_path, right_load_ms);
            }
            if (!insert_before_isp) {
                require(!left.empty() && !right.empty(), "Cannot load stereo image pair");
                require(left.size() == cv::Size(width, height) && right.size() == left.size(),
                        "Image pair dimensions must match calibration width/height");
            }
        } else {
            /*
             * ================================================================================
             * Step 1. Prepare Camera
             */
            // The SDK owns capture/ISP threads and DMA-BUF imports. Request
            // only its device views, avoiding an ISP BGR download per eye.
            camera = cndcam::createStereoRawSource("cns_gmsl");
            require(bool(camera), "SDK was built without cns_gmsl capture");
            auto* host_frames = camera->as<cndcam::IStereoHostFrames>();
            require(host_frames != nullptr, "Camera does not support GPU-only capture");
            host_frames->setHostFrames(false);
            auto capture = camera->defaultOpenParamsFor(isp_profile.module_profile);
            capture.white_balance_calibration = isp_profile.awb_calibration;
            capture.width = width; capture.height = height;
            capture.fps = setting(json, "fps", 30);
            // Calibration mode IDs need not match the camera driver's IDs.
            // Preserve the previous behavior when no override is provided.
            capture.sensor_mode = setting(json, "capture_sensor_mode", mode);
            require(capture.sensor_mode >= -1, "capture_sensor_mode must be -1 or non-negative");
            capture.left_serial = setting<std::string>(json, "left_device", "101");
            capture.right_serial = setting<std::string>(json, "right_device", "100");
            capture.preferred_format = cndcam::PixelFormat::BGR8;
            require(camera->openDevice(capture), "Cannot open stereo cameras");
        }

        // 4. One pair at a time, with no tutorial worker threads or buffer pools.
        if (show_windows) {
            cv::Mat waiting(540, 960, CV_8UC3, cv::Scalar(32, 32, 32));
            cv::putText(waiting, "Waiting for stereo frames...", cv::Point(40, 270),
                        cv::FONT_HERSHEY_SIMPLEX, 1.0, cv::Scalar(255, 255, 255), 2);
            for (const char* name : {"Left", "Right", output_window}) {
                cv::namedWindow(name, cv::WINDOW_NORMAL);
                cv::resizeWindow(name, 640, 360);
                cv::imshow(name, waiting);
            }
            // Pump GUI events before the first potentially blocking camera grab.
            cv::waitKey(30);
            const char* display_env = std::getenv("DISPLAY");
            std::cerr << "[tutorial] OpenCV window initialized; DISPLAY="
                      << (display_env ? display_env : "(unset)") << std::endl;
            std::cout << "Left / Right model input images / NSDNet " << output_mode
                      << ". Esc/q/Ctrl+C exits.\n";
        }

        // Reuse the one-byte depth display buffer; SDK metric depth is unchanged.
        cv::Mat depth_gray;
        unsigned long frame_number = 0;
        while (!stopped) {
            // Zero preserves the single measurement after three warm-up pairs.
            // Positive intervals report frames N, 2N, 3N, ... (one-based).
            const bool trace = info_duration == 0 ? frame_number == 3 :
                (frame_number + 1) % static_cast<unsigned long>(info_duration) == 0;
            const auto compute_start = std::chrono::steady_clock::now();
            auto stage_time = compute_start;
            std::vector<std::pair<const char*, double>> block_times;
            // Store checkpoints without logging between blocks. Printing while
            // measuring would charge terminal/SSH latency to the next block.
            const auto stage = [&](const char* name) {
                if (!trace) return;
                const auto now = std::chrono::steady_clock::now();
                block_times.emplace_back(name,
                    std::chrono::duration<double, std::milli>(now - stage_time).count());
                stage_time = now;
            };
            cndcam::StereoFrame pair;
            double camera_grab_ms = -1;
            const auto print_timing = [&](double compute_ms) {
                if (!trace) return;
                if (info_duration == 0)
                    std::fprintf(stderr, "[timing] frame 4: one measurement after 3 warm-up pairs\n");
                else
                    std::fprintf(stderr, "[timing] frame %lu: measurement every %d frames\n",
                                 frame_number + 1, info_duration);
                for (const auto& block : block_times)
                    std::fprintf(stderr, "[timing] %-52s %.3f ms\n", block.first, block.second);
                if (camera_grab_ms >= 0) {
                    std::fprintf(stderr, "[capture timing] grab wait / delivery %.3f ms\n", camera_grab_ms);
                    std::fprintf(stderr, "[capture timing] delivered frame in SDK threads; overlaps grab/compute, do not sum\n");
                }
                std::fprintf(stderr, "[timing] compute total (excludes file IO / display / GUI) %.3f ms\n", compute_ms);
                if (offline)
                    std::fprintf(stderr, "[timing] file load total (startup once; NOT in compute)  %.3f ms (L %.3f / R %.3f)\n",
                                 left_load_ms + right_load_ms, left_load_ms, right_load_ms);
                if (raw_isp) raw_isp->reportFrame(compute_ms);
            };

            // ISP views borrow rotating output slots. Consume camera views
            // immediately in rectifyCuda(), which waits for remap completion.
            // Rectifier outputs then survive inference and display here.
            cndcam::ImageBuffer model_left, model_right;
            cndcam::CudaImageBuffer model_left_gpu, model_right_gpu;
            cndcam::Frame result;
            if (gpu_input) {
                /*
                 * ================================================================================
                 * Step 2. ISP
                 */
                cndcam::CudaImageBuffer isp_left, isp_right;
                if (offline) {
                    if (raw_isp) raw_isp->process(raw_left, raw_right, isp_left, isp_right);
                    else direct_isp->process(raw_left, raw_right, isp_left, isp_right);
                    stage("GPU ISP + raw upload / statistics / AE/AWB");
                } else {
                    const auto grab_start = std::chrono::steady_clock::now();
                    require(camera->grabFrame(pair), "Stereo capture failed");
                    if (trace) {
                        const auto grab_end = std::chrono::steady_clock::now();
                        camera_grab_ms = std::chrono::duration<double, std::milli>(
                            grab_end - grab_start).count();
                    }
                    isp_left = pair.cuda_left;
                    isp_right = pair.cuda_right;
                    require(!isp_left.empty() && !isp_right.empty(),
                            "Camera did not provide GPU ISP frames; requires CUDA Bayer capture");
                    require(isp_left.format == cndcam::PixelFormat::BGR8 &&
                            isp_right.format == cndcam::PixelFormat::BGR8,
                            "Camera GPU ISP frames must be BGR8");
                    require(isp_left.width == width && isp_left.height == height &&
                            isp_right.width == width && isp_right.height == height,
                            "Captured dimensions differ from calibration configuration");
                    stage("GMSL capture + GPU ISP (device buffers)");
                }

                /*
                 * ================================================================================
                 * Step 3. Rectification
                 */
                // Pass device pointers and pitch directly: no ISP BGR download
                // or rectifier input upload is needed between these stages.
                require(rectifier.rectifyCuda(isp_left, isp_right), "GPU rectification failed");
                model_left_gpu = rectifier.leftRectCuda();
                model_right_gpu = rectifier.rightRectCuda();
                stage("GPU rectification (device buffers)");

                /*
                 * ================================================================================
                 * Step 4. Model Inference
                 */
                require(depth->calcCuda(model_left_gpu, model_right_gpu, result),
                        "GPU NSDNet inference failed");
                // Finish non-default-stream work before measuring completion or
                // allowing the next iteration to recycle ISP/rectifier slots.
                require(synchronizeCudaDevice(), "GPU completion synchronization failed");
                stage("NSDNet calcCuda: GPU packing + TensorRT + depth");
            } else {
                pair.left = image(left, cndcam::PixelFormat::BGR8);
                pair.right = image(right, cndcam::PixelFormat::BGR8);
                stage("host buffer setup (no file IO)");
                require(pair.left.width == width && pair.left.height == height &&
                        pair.right.width == width && pair.right.height == height,
                        "Captured dimensions differ from calibration configuration");
                model_left = pair.left; model_right = pair.right;
                // A supplied after_rectify pair is treated as already rectified;
                // applying the calibration again would warp it a second time.
                if (!insert_after_rectify) {
                    require(rectifier.rectify(pair.left, pair.right), "Rectification failed");
                    model_left = rectifier.leftRect();
                    model_right = rectifier.rightRect();
                }
                stage(insert_after_rectify ? "rectification (skipped)" :
                      cuda_rectification ? "GPU rectification + upload/download" : "CPU rectification");
                require(depth->calc(model_left, model_right, result), "NSDNet inference failed");
                stage("NSDNet calc: CPU packing + TensorRT + depth");
            }

            // End compute timing before any display copies or colorization.
            // Optional disparity readback inside calcCuda remains in its block.
            const double compute_ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - compute_start).count();
            if (!show_windows) {
                print_timing(compute_ms);
                ++frame_number;
                continue;
            }

            /*
             * ================================================================================
             * Step 5. Get Depth Result
             */
            // Only the viewer needs host BGR/depth images. Keep these copies
            // outside compute timing and never download the ISP output itself.
            cv::Mat left_display, right_display, depth_mm;
            if (gpu_input) {
                cndcam::Frame display_frame;
                display_frame.cuda_color = model_left_gpu;
                require(cndcam::StereoPipeline::copyColorToHost(display_frame, left_display),
                        "Left display download failed");
                display_frame.cuda_color = model_right_gpu;
                require(cndcam::StereoPipeline::copyColorToHost(display_frame, right_display),
                        "Right display download failed");
            } else {
                left_display = bgrView(model_left);
                right_display = bgrView(model_right);
            }
            if (show_depth) {
                // Accept host Z16 or GPU Z16 through the SDK helper. Z16 is in
                // millimeters, with zero indicating an invalid depth sample.
                require(cndcam::StereoPipeline::copyDepthToHost(result, depth_mm),
                        "Depth display readback failed");
            }
            stage("display image / depth readback");

            /*
             * ================================================================================
             * Step 6. UI Display
             */
            cv::Mat output_display;
            if (show_depth) {
                if (show_depth_color) {
                    const double scale = 255.0 / (depth_color_max_mm - depth_color_min_mm);
                    depth_mm.convertTo(depth_gray, CV_8U, scale, -depth_color_min_mm * scale);
                    cv::applyColorMap(depth_gray, output_display, cv::COLORMAP_JET);
                    output_display.setTo(cv::Scalar(0, 0, 0), depth_mm == 0);
                    stage("visualization: Z16 to JET (cndcam-viewer range)");
                } else {
                    // Zero stays black; values >= 5000 mm saturate to white.
                    depth_mm.convertTo(depth_gray, CV_8U, 255.0 / 5000.0);
                    output_display = depth_gray;
                    stage("visualization: Z16 to GRAY8 (0-5000 mm)");
                }
            } else {
                require(!result.disparity.empty() &&
                        result.disparity.format == cndcam::PixelFormat::DISPARITY_F32,
                        "SDK did not return host float disparity");
                cv::Mat display_values(result.disparity.height, result.disparity.width, CV_32F,
                    const_cast<uint8_t*>(result.disparity.data), result.disparity.stride);
                // Preserve disparity rendering: finite-value min/max per pair + JET.
                cv::Mat valid(display_values.size(), CV_8U, cv::Scalar(0));
                for (int y = 0; y < display_values.rows; ++y) {
                    const float* src = display_values.ptr<float>(y);
                    uint8_t* mask = valid.ptr<uint8_t>(y);
                    for (int x = 0; x < display_values.cols; ++x)
                        mask[x] = std::isfinite(src[x]) ? 255 : 0;
                }
                cv::Mat gray(display_values.size(), CV_8U, cv::Scalar(0));
                cv::normalize(display_values, gray, 0, 255, cv::NORM_MINMAX, CV_8U, valid);
                cv::applyColorMap(gray, output_display, cv::COLORMAP_JET);
                stage("visualization: normalization + JET");
            }
            cv::imshow("Left", left_display);
            cv::imshow("Right", right_display);
            cv::imshow(output_window, output_display);
            const int key = cv::waitKey(1) & 0xff;
            stage("imshow / waitKey");
            print_timing(compute_ms);
            ++frame_number;
            // Window visibility queries vary by HighGUI backend/remote display.
            // Use explicit exit keys rather than interpreting visibility as exit.
            if (key == 27 || key == 'q')
                break;
        }
        // No GPU consumers remain here: each iteration waits before proceeding.
        // Stop acquisition before closing inference and viewer resources.
        std::cerr << "[tutorial] stopping capture" << std::endl;
        if (camera) camera->close();
        std::cerr << "[tutorial] capture stopped; closing inference/display" << std::endl;
        depth->close();
        if (show_windows) cv::destroyAllWindows();
        std::cerr << "[tutorial] stopped" << std::endl;
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "stereodepth: " << error.what() << '\n';
        return 1;
    }
}
