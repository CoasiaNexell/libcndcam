// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_depthcam: the pipeline-style API (cndcam/pipeline.hpp, context.hpp, device.hpp, frame.hpp,
// stream_profile.hpp), shaped like librealsense's rs2::context / rs2::pipeline. Not to be confused
// with StereoPipeline (cndcam_calcdepth.cpp).
//
// Callbacks (hot-plug, sensor frames, streaming errors, reconnect) run on SDK threads. They take
// the GIL to call Python, and an exception they raise is reported as unraisable instead of
// unwinding into the SDK thread. Objects whose destructor joins such a thread (Context, Pipeline,
// Device, Sensor) are released without the GIL, so a callback waiting for it cannot deadlock them.
#include "cndcam_common.hpp"

#include <cndcam/context.hpp>
#include <cndcam/device.hpp>
#include <cndcam/frame.hpp>
#include <cndcam/idepth_camera.hpp>
#include <cndcam/pipeline.hpp>
#include <cndcam/stream_profile.hpp>

#include <pybind11/stl.h>

#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace py = pybind11;

namespace {

using cndcam_py::raiseStatus;

void check(const cndcam::Status& s) {
    if (!s.ok()) raiseStatus(s);
}

template <class T>
T unwrap(cndcam::Result<T> r) {
    if (!r.ok()) raiseStatus(r.status());
    return std::move(r.value());
}

// Run an SDK call without the GIL and hand its result back (the GIL is held again on return).
template <class F>
auto withoutGil(F&& f) {
    py::gil_scoped_release release;
    return f();
}

// The same object, but its last Python reference drops it without the GIL (see the top of the file).
template <class T>
std::shared_ptr<T> releasedWithoutGil(std::shared_ptr<T> p) {
    if (!p) return p;
    T* raw = p.get();
    return std::shared_ptr<T>(raw, [owner = std::move(p)](T*) mutable {
        if (PyGILState_Check()) {
            py::gil_scoped_release release;
            owner.reset();
        } else {
            owner.reset();
        }
    });
}

// A Python callable as a std::function the SDK calls from its own thread. None gives an empty
// function, which the SDK takes as "no callback".
template <class... Args>
std::function<void(Args...)> pyCallback(const py::object& fn) {
    if (fn.is_none()) return nullptr;
    std::shared_ptr<py::object> held(new py::object(fn), [](py::object* o) {
        py::gil_scoped_acquire gil;
        delete o;
    });
    return [held](Args... args) {
        py::gil_scoped_acquire gil;
        try {
            (*held)(args...);
        } catch (py::error_already_set& e) {
            e.discard_as_unraisable("cndcam callback");
        }
    };
}

} // namespace

namespace cndcam_py {

void bindPipeline(py::module_& m) {
    using namespace cndcam;

    // --- stream_profile.hpp ---
    py::enum_<StreamType>(m, "StreamType")
        .value("Any", StreamType::Any)
        .value("Color", StreamType::Color)
        .value("Depth", StreamType::Depth)
        .value("Left", StreamType::Left)
        .value("Right", StreamType::Right)
        .value("Infrared", StreamType::Infrared);
    py::enum_<StreamFormat>(m, "StreamFormat")
        .value("Any", StreamFormat::Any)
        .value("Z16", StreamFormat::Z16)
        .value("RGB8", StreamFormat::RGB8)
        .value("BGR8", StreamFormat::BGR8)
        .value("YUYV", StreamFormat::YUYV)
        .value("GRAY8", StreamFormat::GRAY8)
        .value("DISP32F", StreamFormat::DISP32F);

    py::class_<StreamProfile>(m, "StreamProfile", "One stream configuration. 0 and Any match anything.")
        .def(py::init<>())
        .def_readwrite("type", &StreamProfile::type)
        .def_readwrite("format", &StreamProfile::format)
        .def_readwrite("width", &StreamProfile::width)
        .def_readwrite("height", &StreamProfile::height)
        .def_readwrite("fps", &StreamProfile::fps)
        .def_readwrite("index", &StreamProfile::index)
        .def("matches", &StreamProfile::matches, py::arg("other"),
             "Whether this profile satisfies `other` (its 0 and Any fields match anything).");

    // --- frame.hpp ---
    py::class_<StreamFrame>(m, "StreamFrame", "One stream's image and its metadata.")
        .def(py::init<>())
        .def("is_valid", &StreamFrame::isValid)
        .def("__bool__", &StreamFrame::isValid)
        .def("type", &StreamFrame::type)
        .def("format", &StreamFrame::format)
        .def("width", &StreamFrame::width)
        .def("height", &StreamFrame::height)
        .def("stride_bytes", &StreamFrame::strideBytes)
        .def("size_bytes", &StreamFrame::sizeBytes)
        .def("data", [](const StreamFrame& f) { return copyImage(f.buffer()); },
             "The image as a numpy array (a copy), or None for an empty frame.")
        .def("frame_number", &StreamFrame::frameNumber)
        .def("timestamp_us", &StreamFrame::timestampUs)
        .def("profile", &StreamFrame::profile);
    py::class_<DepthFrame, StreamFrame>(m, "DepthFrame")
        .def(py::init<>())
        .def(py::init<StreamFrame>(), py::arg("frame"))
        .def("get_distance", &DepthFrame::getDistance, py::arg("x"), py::arg("y"),
             "Distance at (x, y) in meters; 0 outside the image or for a non-Z16 frame.");
    py::class_<VideoFrame, StreamFrame>(m, "VideoFrame")
        .def(py::init<>())
        .def(py::init<StreamFrame>(), py::arg("frame"))
        .def("bytes_per_pixel", &VideoFrame::bytesPerPixel);
    py::class_<FrameSet>(m, "FrameSet", "Frames of several streams that belong together (color + depth).")
        .def(py::init<>())
        .def("add_frame", &FrameSet::addFrame, py::arg("frame"))
        .def("empty", &FrameSet::empty)
        .def("size", &FrameSet::size)
        .def("get_frame", &FrameSet::getFrame, py::arg("type"), "The frame of that stream; an empty one if absent.")
        .def("get_depth_frame", &FrameSet::getDepthFrame)
        .def("get_color_frame", &FrameSet::getColorFrame)
        .def("has_depth", &FrameSet::hasDepth)
        .def("has_color", &FrameSet::hasColor)
        .def("frames", &FrameSet::frames);

    // --- device.hpp ---
    py::enum_<Option>(m, "Option")
        .value("Exposure", Option::Exposure)
        .value("Gain", Option::Gain)
        .value("AutoExposure", Option::AutoExposure)
        .value("WhiteBalance", Option::WhiteBalance)
        .value("AutoWhiteBalance", Option::AutoWhiteBalance)
        .value("LaserPower", Option::LaserPower)
        .value("DepthUnits", Option::DepthUnits)
        .value("VisualPreset", Option::VisualPreset)
        .value("EmitterEnabled", Option::EmitterEnabled);
    py::class_<OptionRange>(m, "OptionRange")
        .def_readonly("min", &OptionRange::min)
        .def_readonly("max", &OptionRange::max)
        .def_readonly("step", &OptionRange::step)
        .def_readonly("def_", &OptionRange::def, "The default (`def` is a Python keyword).");
    py::enum_<SensorType>(m, "SensorType")
        .value("Any", SensorType::Any)
        .value("Color", SensorType::Color)
        .value("Depth", SensorType::Depth)
        .value("RawStereo", SensorType::RawStereo);

    py::class_<DeviceInfo>(m, "DeviceInfo", "A connected camera, as Context.query_devices() lists it.")
        .def(py::init<>())
        .def_readwrite("name", &DeviceInfo::name)
        .def_readwrite("serial_number", &DeviceInfo::serial_number)
        .def_readwrite("firmware_version", &DeviceInfo::firmware_version)
        .def_readwrite("connection_type", &DeviceInfo::connection_type, "For example \"USB 3.0\" or \"GMSL2\".")
        .def_readwrite("vid", &DeviceInfo::vid)
        .def_readwrite("pid", &DeviceInfo::pid)
        .def_readwrite("physical_port", &DeviceInfo::physical_port);

    py::class_<Sensor, std::shared_ptr<Sensor>>(m, "Sensor", "One streaming unit of a device (color, depth, raw stereo).")
        .def("get_type", &Sensor::getType)
        .def("get_name", &Sensor::getName)
        .def("get_stream_profiles", &Sensor::getStreamProfiles)
        .def("open",
             [](Sensor& s, const StreamProfile& profile) {
                 check(withoutGil([&] { return s.open(profile); }));
             },
             py::arg("profile"))
        .def("start",
             [](Sensor& s, const py::function& callback) {
                 auto cb = pyCallback<StreamFrame>(callback);
                 check(withoutGil([&] { return s.start(std::move(cb)); }));
             },
             py::arg("callback"), "Start streaming. callback(frame: StreamFrame) runs on the sensor's thread.")
        .def("set_error_callback",
             [](Sensor& s, const py::object& callback) { s.setErrorCallback(pyCallback<const Status&>(callback)); },
             py::arg("callback"),
             "callback(status: Status) on a streaming failure, from the sensor's thread. None removes it.")
        .def("get_last_status", &Sensor::getLastStatus, "The most recent streaming failure; Ok once frames flow again.")
        .def("stop",
             [](Sensor& s) {
                 check(withoutGil([&] { return s.stop(); }));
             })
        .def("close", &Sensor::close, py::call_guard<py::gil_scoped_release>())
        .def("is_open", &Sensor::isOpen)
        .def("is_streaming", &Sensor::isStreaming)
        .def("supports_option", &Sensor::supportsOption, py::arg("option"))
        .def("get_option", [](const Sensor& s, Option o) { return unwrap(s.getOption(o)); }, py::arg("option"))
        .def("set_option", [](Sensor& s, Option o, float v) { check(s.setOption(o, v)); }, py::arg("option"),
             py::arg("value"))
        .def("get_option_range", [](const Sensor& s, Option o) { return unwrap(s.getOptionRange(o)); },
             py::arg("option"));

    py::class_<Device, std::shared_ptr<Device>>(m, "Device", "A physical camera and its sensors.")
        .def("get_info", &Device::getInfo)
        .def("get_sensors",
             [](const Device& d) {
                 auto sensors = d.getSensors();
                 for (auto& s : sensors) s = releasedWithoutGil(std::move(s));
                 return sensors;
             })
        .def("get_sensor", [](const Device& d, SensorType type) { return releasedWithoutGil(d.getSensor(type)); },
             py::arg("type"), "The sensor of that type, or None.")
        .def("hardware_reset",
             [](Device& d) {
                 check(withoutGil([&] { return d.hardwareReset(); }));
             });

    m.def("create_device_from_camera",
          [](const DeviceInfo& info, std::shared_ptr<IDepthCamera> camera) {
              return releasedWithoutGil(createDeviceFromCamera(info, std::move(camera)));
          },
          py::arg("info"), py::arg("camera"),
          "Wrap a camera made with create_depth_camera() in a Device with a Color and a Depth sensor.");

    // --- context.hpp ---
    py::class_<DeviceEvent> event(m, "DeviceEvent", "A camera was plugged in or unplugged.");
    py::enum_<DeviceEvent::Type>(event, "Type")
        .value("Connected", DeviceEvent::Type::Connected)
        .value("Disconnected", DeviceEvent::Type::Disconnected);
    event.def_readonly("type", &DeviceEvent::type).def_readonly("device_info", &DeviceEvent::device_info);

    py::class_<Context, std::shared_ptr<Context>>(m, "Context", "Device enumeration and hot-plug notifications.")
        .def(py::init([] { return releasedWithoutGil(std::make_shared<Context>()); }))
        .def("query_devices", &Context::queryDevices, py::call_guard<py::gil_scoped_release>(),
             "Every connected camera (USB and GMSL).")
        .def("create_device",
             [](Context& c, const DeviceInfo& info) {
                 return releasedWithoutGil(unwrap(withoutGil([&] { return c.createDevice(info); })));
             },
             py::arg("info"))
        .def("get_device",
             [](Context& c, size_t index) {
                 return releasedWithoutGil(unwrap(withoutGil([&] { return c.getDevice(index); })));
             },
             py::arg("index") = 0)
        .def("get_device_by_serial",
             [](Context& c, const std::string& serial) {
                 return releasedWithoutGil(unwrap(withoutGil([&] { return c.getDeviceBySerial(serial); })));
             },
             py::arg("serial"))
        .def("set_devices_changed_callback",
             [](Context& c, const py::object& callback) {
                 check(c.setDevicesChangedCallback(pyCallback<const DeviceEvent&>(callback)));
             },
             py::arg("callback"),
             "callback(event: DeviceEvent) on plug and unplug, from the context's thread. None removes it.");

    // --- pipeline.hpp ---
    py::class_<Config>(m, "Config", "What a Pipeline streams, and from which camera.")
        .def(py::init<>())
        .def("enable_stream", &Config::enableStream, py::arg("type"), py::arg("width") = 0, py::arg("height") = 0,
             py::arg("format") = StreamFormat::Any, py::arg("fps") = 0)
        .def("enable_all_streams", &Config::enableAllStreams)
        .def("enable_device", &Config::enableDevice, py::arg("serial_number"))
        .def("disable_stream", &Config::disableStream, py::arg("type"))
        .def("enable_auto_reconnect", &Config::enableAutoReconnect, py::arg("on") = true,
             py::arg("retry_interval_ms") = 1000,
             "Keep streaming across an unplug: the pipeline retries until the camera is back.")
        .def("requested_profiles", &Config::requestedProfiles)
        .def("requested_serial", &Config::requestedSerial)
        .def("is_all_streams_requested", &Config::isAllStreamsRequested)
        .def("auto_reconnect", &Config::autoReconnect)
        .def("retry_interval_ms", &Config::retryIntervalMs);

    py::class_<PipelineProfile>(m, "PipelineProfile", "What a started Pipeline runs.")
        .def("get_device", [](const PipelineProfile& p) { return releasedWithoutGil(p.getDevice()); })
        .def("get_streams", &PipelineProfile::getStreams);

    py::class_<Pipeline, std::shared_ptr<Pipeline>>(m, "Pipeline",
                                                    "Streams a camera and hands out frame sets (like rs2::pipeline).")
        .def(py::init([] { return releasedWithoutGil(std::make_shared<Pipeline>()); }))
        .def(py::init([](std::shared_ptr<Context> ctx) { return releasedWithoutGil(std::make_shared<Pipeline>(ctx)); }),
             py::arg("ctx"))
        .def("start",
             [](Pipeline& p, const Config& config) {
                 check(withoutGil([&] { return p.start(config); }));
             },
             py::arg("config") = Config{})
        .def("stop",
             [](Pipeline& p) {
                 check(withoutGil([&] { return p.stop(); }));
             })
        .def("is_streaming", &Pipeline::isStreaming)
        .def("wait_for_frames",
             [](Pipeline& p, unsigned int timeout_ms) {
                 return unwrap(withoutGil([&] { return p.waitForFrames(timeout_ms); }));
             },
             py::arg("timeout_ms") = 5000,
             "Wait for the next frame set. Raises cndcam.Error (Timeout). The first wait after start() allows\n"
             "at least 10 s, however short timeout_ms is.")
        .def("poll_for_frames",
             [](Pipeline& p) -> py::object {
                 FrameSet frames;
                 if (!withoutGil([&] { return p.pollForFrames(&frames); })) return py::none();
                 return py::cast(std::move(frames));
             },
             "The next frame set if one has arrived, otherwise None. Does not wait.")
        .def("set_reconnect_callback",
             [](Pipeline& p, const py::object& callback) { p.setReconnectCallback(pyCallback<const Status&>(callback)); },
             py::arg("callback"),
             "With Config.enable_auto_reconnect(): callback(status: Status), Disconnected when the camera is lost\n"
             "and Ok once streaming resumes. Runs on the pipeline's thread; it must not call stop() or start().\n"
             "None removes it.")
        .def("get_active_profile", [](const Pipeline& p) { return unwrap(p.getActiveProfile()); })
        .def("get_device", [](const Pipeline& p) { return releasedWithoutGil(p.getDevice()); })
        .def("__enter__", [](std::shared_ptr<Pipeline> p) { return p; })
        .def("__exit__", [](Pipeline& p, py::args) {
            py::gil_scoped_release release;
            if (p.isStreaming()) p.stop();
        });
}

} // namespace cndcam_py
