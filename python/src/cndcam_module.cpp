// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2026 CoAsia Nexell Co., Ltd.
// Python module "cndcam". One binding file per SDK library, named after it; this file only
// puts them together (nexell_swisp.cpp is the Nexell SW ISP, a library of its own). Add
// cndcam_depthfilter.cpp the same way.
//
// A library the SDK build does not have is left out: CMake defines CNDCAM_PY_<LIBRARY> for each one
// it linked, so the module still builds, with fewer classes, on a machine without that library.
#include <pybind11/pybind11.h>

namespace cndcam_py {
void bindCommon(pybind11::module_& m);
void bindCore(pybind11::module_& m);
void bindSwisp(pybind11::module_& m);   // nexell_swisp.cpp: the ISP settings everywhere, the session on a Jetson
void bindDepthcam(pybind11::module_& m);
void bindCapabilities(pybind11::module_& m);   // the as_*() entry points of the two cameras, so after them
void bindPipeline(pybind11::module_& m);       // Context, Device, Sensor, Pipeline (pipeline.hpp and its headers)
#ifdef CNDCAM_PY_CALCDEPTH
void bindCalcdepth(pybind11::module_& m);
#endif
#ifdef CNDCAM_PY_RECTIFY
void bindRectify(pybind11::module_& m);
#endif
#ifdef CNDCAM_PY_CALIBSTORE
void bindCalibstore(pybind11::module_& m);
#endif
} // namespace cndcam_py

PYBIND11_MODULE(cndcam, m) {
    m.doc() = "CNDCAM SDK";
    cndcam_py::bindCommon(m);
    cndcam_py::bindCore(m);       // types the others use, so first
    cndcam_py::bindSwisp(m);      // IspConfig, which StereoOpenParams carries (SW ISP builds only)
    cndcam_py::bindDepthcam(m);
    cndcam_py::bindCapabilities(m);
    cndcam_py::bindPipeline(m);
#ifdef CNDCAM_PY_RECTIFY
    cndcam_py::bindRectify(m);
#endif
#ifdef CNDCAM_PY_CALCDEPTH
    cndcam_py::bindCalcdepth(m);
#endif
#ifdef CNDCAM_PY_CALIBSTORE
    cndcam_py::bindCalibstore(m);
#endif
}
