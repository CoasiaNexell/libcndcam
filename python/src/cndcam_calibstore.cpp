// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// cndcam_calibstore: reading the calibration stored in a CNS module's EEPROM
// (cndcam/calib_store.hpp). Only reading is bound; writing a calibration is a factory/tool job.
#include "cndcam_common.hpp"

#include <cndcam/calib_store.hpp>

#include <pybind11/stl.h>

#include <string>
#include <tuple>

namespace py = pybind11;

namespace cndcam_py {

void bindCalibstore(py::module_& m) {
    py::enum_<cndcam::CameraSide>(m, "CameraSide")
        .value("Left", cndcam::CameraSide::Left)
        .value("Right", cndcam::CameraSide::Right);

    py::class_<cndcam::GmslEepromStore>(m, "GmslEepromStore", "The calibration EEPROM of a CNS (GMSL) module.")
        .def(py::init<>())
        .def("open_store",
             [](cndcam::GmslEepromStore& store, cndcam::CameraSide side, const std::string& path) {
                 const cndcam::Status s = store.openStore(side, path);
                 if (!s.ok()) raiseStatus(s);
             },
             py::arg("side") = cndcam::CameraSide::Left, py::arg("path") = "",
             "Open the part (Left opens the module's one calibration EEPROM). `path` names a bench file standing\n"
             "in for the part. Raises cndcam.Error.")
        .def("load_document",
             [](cndcam::GmslEepromStore& store) {
                 std::string text;
                 cndcam::StereoCalibration calibration;
                 const cndcam::Status s = store.loadDocument(text, calibration);
                 if (!s.ok()) raiseStatus(s);
                 return std::make_tuple(text, calibration);
             },
             "The stored document as (text, StereoCalibration). Raises cndcam.Error.")
        .def("location", [](const cndcam::GmslEepromStore& store) { return store.location(); },
                               "Where the part was opened, for messages.");
}

} // namespace cndcam_py
