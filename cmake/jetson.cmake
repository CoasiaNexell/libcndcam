# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
# Jetson (JetPack, CUDA required): the CNS GMSL cameras through the GPU ISP,
# CUDA rectification and viewer, and the NSDNet depth backend, as the release
# is built.
#
#   cmake -S src/standalone -B build -C cmake/jetson.cmake
#   cmake --build build -j"$(nproc)"
#
# Add -D<option>=<value> after it to change one, e.g. -DCMAKE_BUILD_TYPE=Debug
# for a debug build (Release is the default).

set(CNDCAM_WITH_CUDA ON CACHE BOOL "")
set(CNDCAM_WITH_JETSON_CAPTURE ON CACHE BOOL "")
set(CNDCAM_WITH_NSDNET ON CACHE BOOL "")
set(CNDCAM_TENSORRT_ROOT /usr CACHE PATH "")   # where JetPack installs TensorRT
set(CNDCAM_BUILD_TESTS OFF CACHE BOOL "")

# JetPack installs nvcc under /usr/local/cuda but does not put it on PATH.
# /usr/local/cuda is the link to the toolkit in use; without it, the newest
# versioned directory.
if(NOT CMAKE_CUDA_COMPILER)
    if(EXISTS /usr/local/cuda/bin/nvcc)
        set(_cndcam_nvcc /usr/local/cuda/bin/nvcc)
    else()
        file(GLOB _cndcam_nvcc /usr/local/cuda-*/bin/nvcc)
        if(NOT _cndcam_nvcc)
            message(FATAL_ERROR "jetson.cmake: nvcc not found under /usr/local/cuda*. "
                                "Install the CUDA toolkit (JetPack) or pass -DCMAKE_CUDA_COMPILER=<nvcc> before -C.")
        endif()
        list(SORT _cndcam_nvcc COMPARE NATURAL)   # cuda-12.6 after cuda-11.4
        list(GET _cndcam_nvcc -1 _cndcam_nvcc)
    endif()
    set(CMAKE_CUDA_COMPILER "${_cndcam_nvcc}" CACHE FILEPATH "")
endif()

# The CUDA modules and opencv_contrib come from a source build of OpenCV, which
# installs under /usr/local by default. JetPack's own OpenCV in /usr has neither.
if(NOT OpenCV_DIR AND NOT EXISTS /usr/local/lib/cmake/opencv4/OpenCVConfig.cmake)
    message(FATAL_ERROR "jetson.cmake: OpenCV not found under /usr/local. "
                        "Pass -DOpenCV_DIR=<OpenCV built with CUDA>/lib/cmake/opencv4 before -C.")
endif()
