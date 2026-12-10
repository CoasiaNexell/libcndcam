// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#ifndef CNDCAM_C_H
#define CNDCAM_C_H

/*
 * CNDCAM SDK - C ABI shim.
 *
 * Stable C boundary for distribution and interoperability with other languages
 * (future Python bindings may use pybind11 or ctypes).
 * Exposed pixel data is represented only as plain buffers
 * (pointer + size + stride), without leaking C++ or OpenCV types.
 */

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(_WIN32)
#  if defined(CNDCAM_BUILD_SHARED)
#    define CNDCAM_C_API __declspec(dllexport)
#  elif defined(CNDCAM_USE_SHARED)
#    define CNDCAM_C_API __declspec(dllimport)
#  else
#    define CNDCAM_C_API
#  endif
#else
#  define CNDCAM_C_API __attribute__((visibility("default")))
#endif

/* Values match PixelFormat in cndcam/image_buffer.hpp. */
typedef enum {
    CNDCAM_FMT_UNKNOWN = 0,
    CNDCAM_FMT_BGR8,
    CNDCAM_FMT_RGB8,
    CNDCAM_FMT_YUYV,
    CNDCAM_FMT_NV12,
    CNDCAM_FMT_GRAY8,
    CNDCAM_FMT_Z16,
    CNDCAM_FMT_F32
} cndcam_format_t;

typedef enum {
    CNDCAM_MODEL_CND100 = 0,
    CNDCAM_MODEL_CND110 = 1,
    CNDCAM_MODEL_CNS100 = 2,
    CNDCAM_MODEL_CNS101 = 3
} cndcam_model_t;

/* Result of grab(). Buffer pointers are non-owning and remain valid until the next grab/close/destroy. */
typedef struct {
    const uint8_t* color_data;
    int            color_width;
    int            color_height;
    int            color_stride;
    int            color_format;   /* cndcam_format_t */

    const uint8_t* depth_data;
    int            depth_width;
    int            depth_height;
    int            depth_stride;
    int            depth_format;   /* cndcam_format_t */

    double         fx, fy, cx, cy;
    double         depth_scale;
    uint64_t       timestamp_ns;
    uint64_t       seq;
} cndcam_frame_t;

typedef struct cndcam_camera* cndcam_camera_t;

/*
 * Status codes. Values match cndcam::StatusCode in cndcam/status.hpp.
 * Functions that return int return 0 on success and -(status) on failure, so
 * every failure is still "<0" for callers that only test the sign.
 */
typedef enum {
    CNDCAM_OK                = 0,
    CNDCAM_ERR_INVALID_PARAM = 1,
    CNDCAM_ERR_DEVICE_NOT_FOUND = 2,
    CNDCAM_ERR_DEVICE_BUSY   = 3,
    CNDCAM_ERR_PERMISSION    = 4,
    CNDCAM_ERR_TIMEOUT       = 5,
    CNDCAM_ERR_BACKEND       = 6,
    CNDCAM_ERR_NOT_SUPPORTED = 7,
    CNDCAM_ERR_DISCONNECTED  = 8,
    CNDCAM_ERR_IO            = 9,
    CNDCAM_ERR_CALIB         = 10,
    CNDCAM_ERR_INTERNAL      = 11
} cndcam_status_t;

/* Short name of a status code ("Timeout"), or "Unknown". Accepts a code or its negative. Static string. */
CNDCAM_C_API const char* cndcam_status_name(int status);

/*
 * Why the last call failed. With a handle: the last open/grab on it. With NULL: the last
 * failure on the calling thread, which is how cndcam_create() failures are reported.
 * cndcam_last_status() is 0 after a success. The message is a human-readable reason (often
 * naming the device or the errno) and stays valid until the next call on that handle
 * (or on that thread, for NULL). Never NULL.
 */
CNDCAM_C_API int         cndcam_last_status(cndcam_camera_t cam);
CNDCAM_C_API int         cndcam_last_system_code(cndcam_camera_t cam);   /* errno / GetLastError, or 0 */
CNDCAM_C_API const char* cndcam_last_message(cndcam_camera_t cam);

/*
 * Diagnostics. Without a callback the SDK writes to stderr/stdout. The callback may run on any
 * thread and must be thread-safe. It can be set or replaced at any time, even while
 * a camera is streaming; a message already being delivered finishes on the old one.
 * Level is 0 trace, 1 debug, 2 info, 3 warn, 4 error, 5 fatal. Pass NULL to restore the default.
 */
typedef void (*cndcam_log_fn)(int level, const char* tag, const char* message, void* user);
CNDCAM_C_API void cndcam_set_log_callback(cndcam_log_fn fn, void* user);
CNDCAM_C_API void cndcam_set_log_level(int level);

/* Construction and destruction */
CNDCAM_C_API cndcam_camera_t cndcam_create(const char* backend); /* Preferred: "cnd100"/"cnd110"; legacy: "cnd_usb" */
CNDCAM_C_API void            cndcam_destroy(cndcam_camera_t cam);

/* Control operations. Return 0 on success and -(cndcam_status_t) on failure; see cndcam_last_message(). */
CNDCAM_C_API int  cndcam_open(cndcam_camera_t cam, cndcam_model_t model,
                              int width, int height, int fps, const char* serial);
CNDCAM_C_API void cndcam_close(cndcam_camera_t cam);
CNDCAM_C_API int  cndcam_is_open(cndcam_camera_t cam);

/* Acquire one frame. On success, fills out and returns 0; on failure returns -(cndcam_status_t)
 * (e.g. -CNDCAM_ERR_TIMEOUT for a dropped frame, -CNDCAM_ERR_DISCONNECTED for a lost device). */
CNDCAM_C_API int  cndcam_grab(cndcam_camera_t cam, cndcam_frame_t* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* CNDCAM_C_H */
