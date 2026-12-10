// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#undef NDEBUG
// The C ABI must report why a call failed, using only C types.
#include "check.hpp"
#include "cndcam/cndcam_c.h"
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>

namespace {
std::string g_last_log;
int         g_log_count = 0;
void onLog(int level, const char* tag, const char* message, void* user) {
    assert(user == &g_log_count);
    (void)level; (void)tag;
    g_last_log = message;
    ++g_log_count;
}
}  // namespace

NXTEST_CASE(c_api_errors) {
    cndcam_set_log_callback(onLog, &g_log_count);

    // Handle-less failures are reported per thread.
    assert(cndcam_create(nullptr) == nullptr);
    assert(cndcam_last_status(nullptr) == CNDCAM_ERR_INVALID_PARAM);
    assert(std::strlen(cndcam_last_message(nullptr)) > 0);

    assert(cndcam_create("no_such_backend") == nullptr);
    assert(cndcam_last_status(nullptr) == CNDCAM_ERR_NOT_SUPPORTED);
    assert(std::string(cndcam_last_message(nullptr)).find("no_such_backend") != std::string::npos);

    // Argument errors name the argument and keep the sign convention.
    cndcam_frame_t frame{};
    assert(cndcam_grab(nullptr, &frame) == -CNDCAM_ERR_INVALID_PARAM);
    assert(cndcam_open(nullptr, CNDCAM_MODEL_CND100, 0, 0, 0, nullptr) == -CNDCAM_ERR_INVALID_PARAM);

    // A handle that was never opened: no device is looked for or opened.
    cndcam_camera_t cam = cndcam_create("cnd_usb");
    assert(cam != nullptr);
    assert(cndcam_last_status(cam) == CNDCAM_OK);
    // A null frame is an argument error, and closing twice is harmless.
    assert(cndcam_grab(cam, nullptr) == -CNDCAM_ERR_INVALID_PARAM);
    assert(cndcam_last_status(cam) == CNDCAM_ERR_INVALID_PARAM);
    cndcam_close(cam);
    cndcam_close(cam);
    cndcam_destroy(cam);
    cndcam_destroy(nullptr);   // Like free(NULL): nothing happens.
    cndcam_close(nullptr);

    assert(std::string(cndcam_status_name(CNDCAM_ERR_TIMEOUT)) == "Timeout");
    assert(std::string(cndcam_status_name(-CNDCAM_ERR_DISCONNECTED)) == "Disconnected");
    assert(std::string(cndcam_status_name(999)) == "Unknown");

    cndcam_set_log_callback(nullptr, nullptr);
    std::printf("test_c_api_errors: OK\n");
    return 0;
}
