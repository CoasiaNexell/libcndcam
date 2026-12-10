// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#include "cndcam/cndcam_c.h"
#include "cndcam/factory.hpp"
#include "cndcam/logging.hpp"
#include "cndcam/status.hpp"

#include <exception>
#include <memory>
#include <string>

// Opaque handle wrapping the C++ implementation.
// Retains the last grabbed frame to preserve C-side buffer-pointer lifetime.
struct cndcam_camera {
    std::shared_ptr<cndcam::IDepthCamera> cam;
    cndcam::Frame last;
    cndcam::Status status;   // Result of the last open/grab on this handle.
};

namespace {
// Failure of a call that has no handle (cndcam_create), per calling thread.
cndcam::Status& threadStatus() {
    thread_local cndcam::Status s;
    return s;
}

// Record `s` on the handle (or the thread when there is none); return the C result.
int finish(cndcam_camera_t cam, cndcam::Status s) {
    const int rc = s.ok() ? 0 : -static_cast<int>(s.code());
    if (cam) cam->status = std::move(s);
    else     threadStatus() = std::move(s);
    return rc;
}

cndcam::Status fromException(const char* where) {
    try { throw; }
    catch (const std::exception& e) {
        return cndcam::Status::Error(cndcam::StatusCode::InternalError, std::string(where) + ": " + e.what());
    } catch (...) {
        return cndcam::Status::Error(cndcam::StatusCode::InternalError, std::string(where) + ": unknown exception");
    }
}

int toCFormat(cndcam::PixelFormat f) { return static_cast<int>(f); }

cndcam::DeviceModel toCppModel(cndcam_model_t model) {
    switch (model) {
    case CNDCAM_MODEL_CND100: return cndcam::DeviceModel::CND100;
    case CNDCAM_MODEL_CND110: return cndcam::DeviceModel::CND110;
    case CNDCAM_MODEL_CNS100: return cndcam::DeviceModel::CNS100;
    case CNDCAM_MODEL_CNS101: return cndcam::DeviceModel::CNS101;
    }
    return cndcam::DeviceModel::CND100;
}
} // namespace

extern "C" {

const char* cndcam_status_name(int status) {
    if (status < 0) status = -status;
    if (status > static_cast<int>(cndcam::StatusCode::InternalError)) return "Unknown";
    // toString() returns a view over a string literal, so it is NUL-terminated.
    return cndcam::toString(static_cast<cndcam::StatusCode>(status)).data();
}

int cndcam_last_status(cndcam_camera_t cam) {
    return static_cast<int>((cam ? cam->status : threadStatus()).code());
}

int cndcam_last_system_code(cndcam_camera_t cam) {
    return (cam ? cam->status : threadStatus()).systemCode();
}

const char* cndcam_last_message(cndcam_camera_t cam) {
    return (cam ? cam->status : threadStatus()).message().c_str();
}

void cndcam_set_log_callback(cndcam_log_fn fn, void* user) {
    if (!fn) {
        cndcam::setLogCallback(nullptr);
        return;
    }
    cndcam::setLogCallback([fn, user](cndcam::LogLevel level, const char* tag, const char* message) {
        fn(static_cast<int>(level), tag, message, user);
    });
}

void cndcam_set_log_level(int level) {
    if (level < 0) level = 0;
    if (level > static_cast<int>(cndcam::LogLevel::Off)) level = static_cast<int>(cndcam::LogLevel::Off);
    cndcam::setLogLevel(static_cast<cndcam::LogLevel>(level));
}

cndcam_camera_t cndcam_create(const char* backend) {
    if (!backend) {
        finish(nullptr, cndcam::Status::Error(cndcam::StatusCode::InvalidParam, "backend is NULL"));
        return nullptr;
    }
    try {
        auto cam = cndcam::createDepthCamera(backend);
        if (!cam) {
            finish(nullptr, cndcam::Status::Error(cndcam::StatusCode::NotSupported,
                                                  std::string("unknown or unavailable backend '") + backend + "'"));
            return nullptr;
        }
        auto* h = new cndcam_camera();
        h->cam = std::move(cam);
        finish(nullptr, cndcam::Status::Ok());
        return h;
    } catch (...) {
        finish(nullptr, fromException("cndcam_create"));
        return nullptr;
    }
}

void cndcam_destroy(cndcam_camera_t cam) {
    try { delete cam; } catch (...) {}
}

int cndcam_open(cndcam_camera_t cam, cndcam_model_t model,
                int width, int height, int fps, const char* serial) {
    if (!cam || !cam->cam)
        return finish(cam, cndcam::Status::Error(cndcam::StatusCode::InvalidParam, "camera handle is NULL"));
    try {
        cndcam::OpenParams p;
        p.model  = toCppModel(model);
        p.width  = width;
        p.height = height;
        p.fps    = fps;
        if (serial) p.serial = serial;
        return finish(cam, cam->cam->openDevice(p));
    } catch (...) {
        return finish(cam, fromException("cndcam_open"));
    }
}

void cndcam_close(cndcam_camera_t cam) {
    if (cam && cam->cam) cam->cam->close();
}

int cndcam_is_open(cndcam_camera_t cam) {
    return (cam && cam->cam && cam->cam->isOpen()) ? 1 : 0;
}

int cndcam_grab(cndcam_camera_t cam, cndcam_frame_t* out) {
    if (!cam || !cam->cam || !out)
        return finish(cam, cndcam::Status::Error(cndcam::StatusCode::InvalidParam,
                                                 cam ? "output frame is NULL" : "camera handle is NULL"));
    try {
        const cndcam::Status st = cam->cam->grabFrame(cam->last);
        if (!st.ok()) return finish(cam, st);
    } catch (...) {
        return finish(cam, fromException("cndcam_grab"));
    }
    cam->status = cndcam::Status::Ok();

    const cndcam::Frame& f = cam->last;
    out->color_data   = f.color.data;
    out->color_width  = f.color.width;
    out->color_height = f.color.height;
    out->color_stride = f.color.stride;
    out->color_format = toCFormat(f.color.format);

    out->depth_data   = f.depth.data;
    out->depth_width  = f.depth.width;
    out->depth_height = f.depth.height;
    out->depth_stride = f.depth.stride;
    out->depth_format = toCFormat(f.depth.format);

    out->fx = f.intrinsics.fx; out->fy = f.intrinsics.fy;
    out->cx = f.intrinsics.cx; out->cy = f.intrinsics.cy;
    out->depth_scale  = f.intrinsics.depth_scale;
    out->timestamp_ns = f.timestamp_ns;
    out->seq          = f.seq;
    return 0;
}

} // extern "C"
