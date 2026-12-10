# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
"""RAW-file replay through the Nexell SW ISP: Python version of cndcam_isp.cpp.

Both classes run a recorded left/right Bayer pair through a RAW-mode cndcam.swisp.IspSession.
process() returns (left, right) as cndcam.CudaImage views into the session's output ring: use
both before the next process() call. No host BGR allocation or download occurs.
"""
import math
import time

import numpy as np

import cndcam
from cndcam import swisp


def _require(ok, message):
    if not ok:
        raise RuntimeError("cndcam_isp: " + message)


def _warn_retired(settings):
    """Keys the earlier direct-ISP replay read. The SW ISP takes the black level, gains and
    white level from the camera profile now, never from the caller."""
    for key in ("raw_black_level", "raw_white_level", "raw_gamma", "raw_gain_r", "raw_gain_g", "raw_gain_b"):
        if key in settings:
            print(f"[tutorial] {key} is ignored: the SW ISP takes it from the camera profile")


def _check_raw(raw, width, height):
    _require(raw.dtype == np.uint16 and raw.shape == (height, width), "Bayer16 dimensions/type mismatch")


class DirectIsp:
    """Minimal ISP path: demosaic, the profile's black level and the tone curve; denoise,
    sharpen, shading, colour matrix and the 3A loops off."""

    def __init__(self, settings, width, height, pattern, profile):
        _warn_retired(settings)
        self._width, self._height = width, height
        params = swisp.RawParams()
        params.width, params.height = width, height
        params.pattern = pattern
        params.profile = profile
        params.isp = swisp.IspSession.default_config(params.profile)
        params.isp.ae.enabled = False
        params.isp.awb.enabled = False
        params.isp.ccm.mode = swisp.CcmMode.Off
        params.isp.chroma_nr.enabled = False
        params.isp.luma_nr.enabled = False
        params.isp.sharpen.profile = swisp.SharpenProfile.Off
        # sensor_mode -1 with no corner field: no shading.
        self._isp = swisp.IspSession.open_raw(params)
        print("[tutorial] direct SW ISP: demosaic, profile black level, tone curve")

    def process(self, left_raw, right_raw):
        _check_raw(left_raw, self._width, self._height)
        _check_raw(right_raw, self._width, self._height)
        frame = self._isp.process(left_raw, right_raw)
        return frame.image[0], frame.image[1]


class CndCamIsp:
    """Fixed raw replay: the camera's full ISP at the sensor state the snapshot was shot at. The
    exposure and white balance loops do not run -- there is no sensor for them to move -- and the
    colour matrix is the calibration's for the recorded balance."""

    def __init__(self, settings, width, height, sensor_mode, pattern, profile):
        _warn_retired(settings)
        self._width, self._height = width, height
        self._reported = False
        self._isp_ms = 0.0
        # Capture-time metadata for a fixed snapshot, not commands sent to a sensor.
        cfg = settings.get("cndcam_isp", {})
        _require(isinstance(cfg, dict), "cndcam_isp must be an object")
        exposure = cfg.get("exposure_us", 16667)
        # S5K3LU driver units, not a multiplier: 100 = x1, 1600 = x16.
        gain_units = cfg.get("sensor_gain", 100)
        _require(0 < exposure <= 1000000, "exposure_us must be 1..1000000")
        _require(100 <= gain_units <= 6400, "sensor_gain must be 100..6400 (100 = x1)")
        # WB is per eye in sensor register units (256 = unity); exposure and gain are shared by the
        # stereo pair, as in the paired exposure controller.
        balance = cfg.get("white_balance", {})
        _require(isinstance(balance, dict), "white_balance must be an object")
        self._sensor = []
        for eye_name in ("left", "right"):
            eye = balance.get(eye_name, {})
            _require(isinstance(eye, dict), "white_balance eyes must be objects")
            state = swisp.SensorState()
            state.exposure_us = exposure
            state.gain = gain_units
            state.red_balance = eye.get("red", 256)
            state.blue_balance = eye.get("blue", 256)
            _require(0 < state.red_balance <= 65535 and 0 < state.blue_balance <= 65535,
                     "white balance must be 1..65535 (256 = x1)")
            self._sensor.append(state)

        # The CNS module's shipped settings, then the replay's overrides.
        params = swisp.RawParams()
        params.width, params.height = width, height
        params.pattern = pattern
        params.sensor_mode = sensor_mode
        params.profile = profile
        params.isp = swisp.IspSession.default_config(params.profile)
        isp = params.isp
        # No sensor, so no loop: a recording cannot be re-exposed.
        if "auto_exposure" in cfg or "auto_white_balance" in cfg:
            print("[cndcam_isp] auto_exposure/auto_white_balance ignored: the loops run only on a live camera")
        if not bool(cfg.get("ccm", isp.ccm.mode != swisp.CcmMode.Off)):
            isp.ccm.mode = swisp.CcmMode.Off
        denoise_on = bool(cfg.get("denoise", isp.chroma_nr.enabled))
        isp.chroma_nr.enabled = denoise_on
        isp.luma_nr.enabled = bool(cfg.get("luma_denoise", denoise_on and isp.luma_nr.enabled))
        curve = cfg.get("tone_curve", "srgb" if isp.tone.curve == swisp.ToneCurve.Srgb else "gamma")
        _require(curve in ("srgb", "gamma"), "tone_curve must be srgb or gamma")
        isp.tone.curve = swisp.ToneCurve.Srgb if curve == "srgb" else swisp.ToneCurve.Gamma
        # Shading follows the sensor mode's readout window; a recording made in a mode the profile
        # does not describe gives the window directly.
        if bool(cfg.get("shading", True)):
            params.shading_corner_field = float(cfg.get("shading_corner_field", 0.0))
            _require(math.isfinite(params.shading_corner_field) and 0 <= params.shading_corner_field <= 1,
                     "invalid shading_corner_field")
        else:
            params.sensor_mode = -1
            params.shading_corner_field = 0.0
        self._isp = swisp.IspSession.open_raw(params)
        print(f"[cndcam_isp] fixed snapshot: exposure={exposure}us gain={gain_units} "
              f"WB L={self._sensor[0].red_balance}/{self._sensor[0].blue_balance} "
              f"R={self._sensor[1].red_balance}/{self._sensor[1].blue_balance}")
        print(f"[cndcam_isp] CCM={int(isp.ccm.mode != swisp.CcmMode.Off)} denoise={int(denoise_on)}; "
              "Nexell SW ISP, no 3A loops (no sensor)")

    def process(self, left_raw, right_raw):
        _check_raw(left_raw, self._width, self._height)
        _check_raw(right_raw, self._width, self._height)
        start = time.perf_counter()
        frame = self._isp.process(left_raw, right_raw, self._sensor[0], self._sensor[1])
        self._isp_ms = (time.perf_counter() - start) * 1000
        return frame.image[0], frame.image[1]

    def report_frame(self, compute_ms):
        """Print the most recently processed pair once; return False on later calls."""
        # main calls this after the measured fourth pair. Guard against accidental duplicate
        # reports; printing is outside the timed processing blocks.
        if self._reported:
            return False
        self._reported = True
        print(f"[cndcam_isp timing] measured pair: ISP (raw upload, both eyes) {self._isp_ms:.3f} ms, "
              f"compute {compute_ms:.3f} ms; excludes file IO, GUI")
        return True
