# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.21)

# The Python module "cndcam", built with pybind11 over the C++ API.
# It needs Python's development files (python3-dev on Linux; Python from python.org has them on
# Windows) and is skipped quietly without them, so the SDK builds the same on a machine that has none.
# pybind11 needs no install: like librealsense, the build fetches it when it is not found (the pinned
# tag below, a header-only library cloned into the build folder, as glfw and imgui are).
find_package(Python3 COMPONENTS Interpreter Development.Module QUIET)
if(NOT Python3_FOUND)
    message(STATUS "Python module not built: Python development files not found (Linux: sudo apt install python3-dev)")
    return()
endif()
# A pybind11 that is already installed (apt, or pip, which CMake's search path does not cover: ask
# Python where it put it) is used as it is.
execute_process(COMMAND "${Python3_EXECUTABLE}" -m pybind11 --cmakedir
    OUTPUT_VARIABLE _pybind11_hint OUTPUT_STRIP_TRAILING_WHITESPACE
    RESULT_VARIABLE _pybind11_hint_result ERROR_QUIET)
if(_pybind11_hint_result EQUAL 0)
    file(TO_CMAKE_PATH "${_pybind11_hint}" _pybind11_hint)   # Windows prints backslashes
else()
    set(_pybind11_hint "")
endif()
find_package(pybind11 CONFIG QUIET HINTS "${_pybind11_hint}")
if(NOT pybind11_FOUND)
    message(STATUS "pybind11 not installed: fetching it")
    include(FetchContent)
    set(PYBIND11_FINDPYTHON ON CACHE BOOL "" FORCE)   # use the Python3 found above
    set(PYBIND11_TEST OFF CACHE BOOL "" FORCE)
    set(PYBIND11_INSTALL OFF CACHE BOOL "" FORCE)
    FetchContent_Declare(pybind11 GIT_REPOSITORY https://github.com/pybind/pybind11.git
                                  GIT_TAG v2.13.6 GIT_SHALLOW ON)
    FetchContent_MakeAvailable(pybind11)
endif()

# One binding file per SDK library (cndcam_<library>.cpp), plus the entry point and shared helpers.
pybind11_add_module(cndcam_python
    src/cndcam_module.cpp
    src/cndcam_common.cpp
    src/cndcam_core.cpp
    src/nexell_swisp.cpp
    src/cndcam_depthcam.cpp
    src/cndcam_capabilities.cpp
    src/cndcam_pipeline.cpp)
set_target_properties(cndcam_python PROPERTIES
    OUTPUT_NAME cndcam
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/python")
target_link_libraries(cndcam_python PRIVATE depthcam)
# The Nexell SW ISP needs libnexell_swisp, which only a Jetson has (src/standalone finds it); its
# settings (cndcam.swisp, StereoOpenParams.isp) are bound only then too (CNDCAM_WITH_SWISP).
if(TARGET nexell::swisp)
    target_link_libraries(cndcam_python PRIVATE nexell::swisp)
    target_compile_definitions(cndcam_python PRIVATE CNDCAM_PY_SWISP)
endif()

# The stereo libraries, each only when this SDK build has it. Not on Windows yet: the module sits
# beside depthcam's DLLs there, and these libraries' DLLs are in their own folders.
if(NOT WIN32)
    # rectify.hpp includes OpenCV headers, which the rectify target does not export.
    find_package(OpenCV QUIET COMPONENTS core)
    if(TARGET rectify AND OpenCV_FOUND)
        target_sources(cndcam_python PRIVATE src/cndcam_rectify.cpp)
        target_include_directories(cndcam_python PRIVATE ${OpenCV_INCLUDE_DIRS})
        target_link_libraries(cndcam_python PRIVATE rectify)
        target_compile_definitions(cndcam_python PRIVATE CNDCAM_PY_RECTIFY)
        if(TARGET calcdepth)
            target_sources(cndcam_python PRIVATE src/cndcam_calcdepth.cpp)
            target_link_libraries(cndcam_python PRIVATE calcdepth)
            target_compile_definitions(cndcam_python PRIVATE CNDCAM_PY_CALCDEPTH)
            # cuda_synchronize() needs the CUDA runtime, in a build whose SDK has CUDA.
            if(CNDCAM_WITH_CUDA)
                find_package(CUDAToolkit QUIET)
                if(CUDAToolkit_FOUND)
                    target_link_libraries(cndcam_python PRIVATE CUDA::cudart)
                    target_compile_definitions(cndcam_python PRIVATE CNDCAM_PY_CUDA)
                endif()
            endif()
        endif()
        if(TARGET calibstore)
            target_sources(cndcam_python PRIVATE src/cndcam_calibstore.cpp)
            target_link_libraries(cndcam_python PRIVATE calibstore)
            target_compile_definitions(cndcam_python PRIVATE CNDCAM_PY_CALIBSTORE)
        endif()
    endif()
endif()
if(WIN32)
    # Windows has no RPATH: Python loads a module's DLLs from the module's own folder. Build the
    # module beside cndcam_depthcam.dll, where its dependencies (OpenCV, ...) already are.
    set_target_properties(cndcam_python PROPERTIES
        LIBRARY_OUTPUT_DIRECTORY "$<TARGET_FILE_DIR:depthcam>")
endif()
