// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Open a USB depth camera and display its colour and depth frames with OpenCV.
#include <cndcam/factory.hpp>
#include <cndcam/depth_capabilities.hpp>
#include <opencv2/opencv.hpp>

#include <algorithm>
#include <chrono>
#include <csignal>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>

namespace {
volatile std::sig_atomic_t stopped = 0;
void stop(int) { stopped = 1; }

void require(bool ok, const std::string& message) {
    if (!ok) throw std::runtime_error(message);
}

// A failed SDK call carries its reason (DeviceNotFound, PermissionDenied, ...).
void require(const cndcam::Status& status, const std::string& what) {
    if (!status.ok()) throw std::runtime_error(what + ": " + status.toString());
}

cv::Mat colorView(const cndcam::ImageBuffer& image) {
    require(!image.empty(), "Camera returned an empty colour image");
    require(image.format == cndcam::PixelFormat::BGR8,
            "Camera did not return BGR8; configure the backend for BGR8 output");
    return cv::Mat(image.height, image.width, CV_8UC3,
                   const_cast<uint8_t*>(image.data), image.stride);
}

cv::Mat depthView(const cndcam::ImageBuffer& image) {
    require(!image.empty(), "Camera returned an empty depth image");
    require(image.format == cndcam::PixelFormat::Z16,
            "Expected raw 16-bit depth in Z16 format");
    return cv::Mat(image.height, image.width, CV_16UC1,
                   const_cast<uint8_t*>(image.data), image.stride);
}
} // namespace

int main(int argc, char** argv) {
    try {
        require(argc <= 3, "Usage: tutorial_depth [backend] [serial]");
        std::signal(SIGINT, stop);
        std::signal(SIGTERM, stop);
        cv::setNumThreads(1);

        // Accept a backend and optional serial on the command line.
        const std::string backend = argc >= 2 ? argv[1] : "cnd_usb";
        auto camera = cndcam::createDepthCamera(backend);
        require(bool(camera), "Depth camera backend is unavailable: " + backend);

        cndcam::OpenParams params;
        if (argc == 3) params.serial = argv[2];
        // USB enumeration and V4L2 node registration can lag behind power-on.
        using Clock = std::chrono::steady_clock;
        constexpr auto retry_interval = std::chrono::seconds(1);
        const auto retry_deadline = Clock::now() + std::chrono::seconds(10);
        auto status = camera->openDevice(params);
        if (status.code() == cndcam::StatusCode::DeviceNotFound && !stopped) {
            std::cerr << "Waiting for USB depth camera (up to 10 seconds)...\n";
            while (!stopped && status.code() == cndcam::StatusCode::DeviceNotFound &&
                   Clock::now() < retry_deadline) {
                std::this_thread::sleep_until(std::min(Clock::now() + retry_interval,
                                                      retry_deadline));
                if (!stopped) status = camera->openDevice(params);
            }
        }
        if (stopped) return 0;
        require(status, "Cannot open USB depth camera");

        // Keep the backend's open-time mode. Selecting the
        // first matching mode here can silently switch geometry (for example
        // from the default 1280x720 to 1280x960).
        if (auto* modes = camera->as<cndcam::ICaptureModeControl>()) {
            int running = -1;
            if (modes->getCaptureMode(running)) {
                std::vector<cndcam::CaptureModeInfo> available;
                if (modes->listCaptureModes(available)) {
                    for (const auto& mode : available) {
                        if (mode.id == running) {
                            std::cout << "Capture mode: " << mode.description << '\n';
                            break;
                        }
                    }
                }
            }
        }

        cv::namedWindow("Color", cv::WINDOW_NORMAL);
        cv::namedWindow("Depth", cv::WINDOW_NORMAL);
        std::cout << "Displaying camera colour and depth. Press q or Esc to exit.\n";
        unsigned long frame_number = 0;
        while (!stopped) {
            cndcam::Frame frame;
            if (const cndcam::Status st = camera->grabFrame(frame); !st.ok()) {
                std::cerr << "Camera grab failed: " << st.toString() << "\n";
                break;
            }
            if (frame_number++ == 0)
                std::cout << "Frame size: " << frame.color.width << 'x'
                          << frame.color.height << '\n';
            cv::imshow("Color", colorView(frame.color));

            const cv::Mat depth = depthView(frame.depth);
            cv::Mat depth8, colored;
            // A fixed depth range and colormap. Keeping a
            // different range can make the image look clipped/cropped even
            // though the captured depth frame has the same geometry.
            const double scale = camera->intrinsics().depth_scale > 0.0
                                     ? camera->intrinsics().depth_scale : 0.001;
            const double min_raw = 0.2 / scale;
            const double max_raw = 2.9 / scale;
            const double span = std::max(max_raw - min_raw, 1.0);
            depth.convertTo(depth8, CV_8U, 255.0 / span, -min_raw * 255.0 / span);
            cv::applyColorMap(depth8, colored, cv::COLORMAP_JET);
            colored.setTo(cv::Scalar(), depth == 0);
            cv::imshow("Depth", colored);
            const int key = cv::waitKey(1) & 0xff;
            if (key == 27 || key == 'q') break;
        }
        camera->close();
        cv::destroyAllWindows();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "tutorial_depth: " << error.what() << '\n';
        return 1;
    }
}
