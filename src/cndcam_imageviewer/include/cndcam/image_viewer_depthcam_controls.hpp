// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
#pragma once
#include "cndcam/depth_capabilities.hpp"
#include "cndcam/istereo_raw_source.hpp"
#include "cndcam/idepth_camera.hpp"
#include "cndcam/image_viewer.hpp"

#include <string>
#include <utility>
#include <vector>

namespace cndcam {
namespace viewer {

inline HardwareControlRange toHardwareControlRange(const ControlRange& range) {
    return HardwareControlRange{range.min, range.max, range.step, range.def};
}

template <class Control>
inline bool readHardwareControlRange(Control* control,
                                     bool (Control::*getter)(ControlRange&),
                                     HardwareControlRange& range) {
    ControlRange src;
    if (!(control->*getter)(src)) return false;
    range = toHardwareControlRange(src);
    return true;
}

template <class Control, class Value>
inline bool supportsHardwareValue(Control* control, bool (Control::*getter)(Value&)) {
    Value value{};
    return (control->*getter)(value);
}

template <class Control>
inline bool supportsHardwareRange(Control* control, bool (Control::*getter)(ControlRange&)) {
    ControlRange range;
    return (control->*getter)(range);
}

template <class Control, class Value>
inline bool supportsHardwareControl(Control* control,
                                    bool (Control::*value_getter)(Value&),
                                    bool (Control::*range_getter)(ControlRange&)) {
    return supportsHardwareValue(control, value_getter) ||
           supportsHardwareRange(control, range_getter);
}

// Wire the three capture-mode callbacks from whichever mode capability a
// backend offers. Templated on the interface so the same body serves an
// IDepthCamera and an IStereoRawSource: HardwareControls holds std::functions
// and the viewer never learns which one it is talking to, which is what lets a
// single mode list span a device that presents more than one face.
template <class Source>
inline void fillCaptureModes(HardwareControls& hw, Source& src) {
    if (auto* modes = src.template as<ICaptureModeControl>()) {
        std::vector<CaptureModeInfo> probe;
        if (modes->listCaptureModes(probe) && !probe.empty()) {
            hw.get_capture_modes = [modes](std::vector<std::pair<int, std::string>>& out) {
                std::vector<CaptureModeInfo> list;
                if (!modes->listCaptureModes(list)) return false;
                out.clear();
                out.reserve(list.size());
                for (const auto& m : list) out.emplace_back(m.id, std::string(m.description));
                return true;
            };
            hw.get_capture_mode = [modes](int& id) { return modes->getCaptureMode(id); };
            hw.set_capture_mode = [modes](int id) { return modes->setCaptureMode(id); };
            return;
        }
    }
    if (auto* modes = src.template as<IDepthModeControl>()) {
        std::vector<DepthModeInfo> probe;
        if (modes->listDepthModes(probe) && !probe.empty()) {
            hw.get_capture_modes = [modes](std::vector<std::pair<int, std::string>>& out) {
                std::vector<DepthModeInfo> list;
                if (!modes->listDepthModes(list)) return false;
                out.clear();
                out.reserve(list.size());
                for (const auto& m : list) out.emplace_back(m.id, std::string(m.description));
                return true;
            };
            hw.get_capture_mode = [modes](int& id) { return modes->getDepthMode(id); };
            hw.set_capture_mode = [modes](int id) { return modes->setDepthMode(id); };
        }
    }
}

// Exposure and white balance, from whichever face of a device offers them; a
// source without them leaves the callbacks empty and the panel omits the rows.
template <class Source>
inline void fillImageControls(HardwareControls& hw, Source& src) {
    if (auto* exposure = src.template as<IExposureControl>()) {
        if (supportsHardwareValue(exposure, &IExposureControl::getAutoExposure)) {
            hw.get_auto_exposure = [exposure](bool& enabled) { return exposure->getAutoExposure(enabled); };
            hw.set_auto_exposure = [exposure](bool enabled) { exposure->setAutoExposure(enabled); };
        }
        hw.exposure_tracks_auto = exposure->exposureTracksAuto();
        if (supportsHardwareControl(exposure, &IExposureControl::getExposure, &IExposureControl::getExposureRange)) {
            hw.get_exposure_us = [exposure](int& us) { return exposure->getExposure(us); };
            hw.get_exposure_us_range = [exposure](HardwareControlRange& range) {
                return readHardwareControlRange(exposure, &IExposureControl::getExposureRange, range);
            };
            hw.set_exposure_us = [exposure](int us) { exposure->setExposure(us); };
        }
    }

    if (auto* white_balance = src.template as<IWhiteBalanceControl>()) {
        hw.white_balance_tracks_auto = white_balance->whiteBalanceTracksAuto();
        if (supportsHardwareValue(white_balance, &IWhiteBalanceControl::getAutoWhiteBalance)) {
            hw.get_auto_white_balance = [white_balance](bool& enabled) {
                return white_balance->getAutoWhiteBalance(enabled);
            };
            hw.set_auto_white_balance = [white_balance](bool enabled) {
                white_balance->setAutoWhiteBalance(enabled);
            };
        }
        if (supportsHardwareControl(white_balance,
                                    &IWhiteBalanceControl::getWhiteBalance,
                                    &IWhiteBalanceControl::getWhiteBalanceRange)) {
            hw.get_white_balance_kelvin = [white_balance](int& kelvin) {
                return white_balance->getWhiteBalance(kelvin);
            };
            hw.get_white_balance_kelvin_range = [white_balance](HardwareControlRange& range) {
                return readHardwareControlRange(white_balance, &IWhiteBalanceControl::getWhiteBalanceRange, range);
            };
            hw.set_white_balance_kelvin = [white_balance](int kelvin) {
                white_balance->setWhiteBalance(kelvin);
            };
        }
    }
}

// A raw stereo source: its capture modes, and exposure and white balance where
// the device answers them on this face too.
inline HardwareControls makeHardwareControls(IStereoRawSource& src) {
    HardwareControls hw;
    fillCaptureModes(hw, src);
    fillImageControls(hw, src);
    return hw;
}

inline HardwareControls makeHardwareControls(IDepthCamera& cam) {
    HardwareControls hw;

    // Capture modes. Probed the same way as every other capability, so a camera
    // that does not offer them simply leaves these callbacks empty and the
    // panel omits the control.
    // ICaptureModeControl first, because it can describe modes the older
    // capability cannot express -- depth with no colour, a stereo pair, a
    // colour/depth size mismatch -- and a device offering those would otherwise
    // show a truncated list. IDepthModeControl is the fallback for backends not
    // yet migrated.
    fillCaptureModes(hw, cam);
    fillImageControls(hw, cam);

    if (auto* depth_device = cam.as<IDepthDeviceControl>()) {
        if (supportsHardwareValue(depth_device, &IDepthDeviceControl::getPowerLineFrequency)) {
            hw.get_power_line_frequency = [depth_device](int& mode) {
                return depth_device->getPowerLineFrequency(mode);
            };
            hw.set_power_line_frequency = [depth_device](int mode) {
                depth_device->setPowerLineFrequency(mode);
            };
        }
    }

    return hw;
}

} // namespace viewer
} // namespace cndcam
