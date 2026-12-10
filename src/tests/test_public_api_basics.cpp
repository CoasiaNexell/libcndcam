// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "check.hpp"
#include "cndcam/status.hpp"
#include "cndcam/logging.hpp"
#include "cndcam/stream_profile.hpp"
#include "cndcam/frame.hpp"
#include "cndcam/pipeline.hpp"
#include <iostream>
#include <string>
#include <vector>

namespace {

void testStatusAndResult() {
    std::cout << "[Test] Status and Result..." << std::endl;

    // 1. Status Ok
    cndcam::Status ok_status = cndcam::Status::Ok();
    CHECK(ok_status.ok());
    CHECK(ok_status.code() == cndcam::StatusCode::Ok);

    // 2. Status Error with message and system code
    cndcam::Status err_status = cndcam::Status::Error(
        cndcam::StatusCode::DeviceBusy, "Device /dev/video0 is locked by another process", 16);
    CHECK(!err_status.ok());
    CHECK(err_status.code() == cndcam::StatusCode::DeviceBusy);
    CHECK(err_status.systemCode() == 16);
    CHECK(err_status.toString().find("DeviceBusy") != std::string::npos);

    // 3. Result<T> Success
    cndcam::Result<int> res_val(42);
    CHECK(res_val.ok());
    CHECK(*res_val == 42);

    // 4. Result<T> Failure
    cndcam::Result<int> res_err(err_status);
    CHECK(!res_err.ok());
    CHECK(res_err.code() == cndcam::StatusCode::DeviceBusy);
    CHECK(res_err.message() == err_status.message());

    std::cout << " -> Status and Result tests passed." << std::endl;
}

void testLoggingAndLastStatus() {
    std::cout << "[Test] Logging and LastStatus..." << std::endl;

    std::vector<std::string> log_records;
    cndcam::setLogCallback([&](cndcam::LogLevel level, const char* tag, const char* message) {
        log_records.push_back(std::string("[") + tag + "] " + message);
    });

    cndcam::setLogLevel(cndcam::LogLevel::Debug);

    CNDCAM_LOG_INFO("TestTag", "Hello Info Log");
    CHECK(log_records.size() == 1);
    CHECK(log_records[0].find("Hello Info Log") != std::string::npos);

    // Test CNDCAM_MAKE_ERROR
    cndcam::clearLastStatus();
    CHECK(cndcam::getLastStatus().ok());

    cndcam::Status s = CNDCAM_MAKE_ERROR(cndcam::StatusCode::Timeout, "TestTag", "Frame grab timed out after 5000ms");
    CHECK(!s.ok());
    CHECK(s.code() == cndcam::StatusCode::Timeout);

    // Thread-local last status must be recorded
    cndcam::Status last = cndcam::getLastStatus();
    CHECK(!last.ok());
    CHECK(last.code() == cndcam::StatusCode::Timeout);
    CHECK(last.message().find("5000ms") != std::string::npos);

    // Reset callback to default
    cndcam::setLogCallback(nullptr);

    std::cout << " -> Logging and LastStatus tests passed." << std::endl;
}

void testStreamProfileAndFrames() {
    std::cout << "[Test] StreamProfile and FrameSet..." << std::endl;

    cndcam::StreamProfile p1{cndcam::StreamType::Color, cndcam::StreamFormat::RGB8, 1280, 720, 30};
    cndcam::StreamProfile p2{cndcam::StreamType::Color, cndcam::StreamFormat::RGB8, 1280, 720, 0};
    CHECK(p1.matches(p2));

    cndcam::StreamProfile p_depth{cndcam::StreamType::Depth, cndcam::StreamFormat::Z16, 1280, 720, 30};
    CHECK(!p1.matches(p_depth));

    // Frame buffer dummy test
    std::vector<uint8_t> color_mem(1280 * 720 * 3, 128);
    std::vector<uint8_t> depth_mem(1280 * 720 * 2, 0);

    // Fill dummy depth at (100, 100) = 1500 mm (1.5m)
    uint16_t* depth_ptr = reinterpret_cast<uint16_t*>(depth_mem.data());
    depth_ptr[100 * 1280 + 100] = 1500;

    cndcam::ImageBuffer color_buf{color_mem.data(), 1280, 720, 1280 * 3, cndcam::PixelFormat::BGR8};
    cndcam::ImageBuffer depth_buf{depth_mem.data(), 1280, 720, 1280 * 2, cndcam::PixelFormat::Z16};

    cndcam::StreamFrame color_frame(p1, color_buf, 1, 1000000);
    cndcam::StreamFrame depth_frame(p_depth, depth_buf, 1, 1000000);

    cndcam::FrameSet frameset;
    frameset.addFrame(color_frame);
    frameset.addFrame(depth_frame);

    CHECK(frameset.hasColor());
    CHECK(frameset.hasDepth());

    cndcam::DepthFrame df = frameset.getDepthFrame();
    CHECK(df.isValid());
    float dist = df.getDistance(100, 100);
    CHECK(dist >= 1.499f && dist <= 1.501f);

    std::cout << " -> StreamProfile and FrameSet tests passed." << std::endl;
}

void testPipelineConfig() {
    std::cout << "[Test] Pipeline Config..." << std::endl;

    cndcam::Config cfg;
    cfg.enableStream(cndcam::StreamType::Color, 1280, 720, cndcam::StreamFormat::RGB8, 30);
    cfg.enableStream(cndcam::StreamType::Depth, 1280, 720, cndcam::StreamFormat::Z16, 30);
    cfg.enableDevice("CND100-SN-001");

    CHECK(cfg.requestedProfiles().size() == 2);
    CHECK(cfg.requestedSerial() == "CND100-SN-001");
    CHECK(!cfg.isAllStreamsRequested());

    cfg.disableStream(cndcam::StreamType::Color);
    CHECK(cfg.requestedProfiles().size() == 1);
    CHECK(cfg.requestedProfiles()[0].type == cndcam::StreamType::Depth);

    std::cout << " -> Pipeline Config tests passed." << std::endl;
}

}  // namespace

NXTEST_CASE(public_api_basics) {
    testStatusAndResult();
    testLoggingAndLastStatus();
    testStreamProfileAndFrames();
    testPipelineConfig();

    return nxtest::report("public_api_basics");
}
