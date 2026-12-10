# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_calcdepth LANGUAGES CXX)

option(CNDCAM_WITH_CUDA "Build CUDA-accelerated pipeline stages" OFF)
option(CNDCAM_WITH_NSDNET "Enable the NSDNet TensorRT AI depth backend" OFF)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Default optimization level is Release because the hand-written SGBM disparity-to-depth loop
# and disparity median/temporal filters lose real-time performance without optimization.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# cndcam_core: the target already exists in a superbuild via add_subdirectory();
# for standalone builds, look for an installed package instead.
if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()
if(NOT TARGET cndcam::depthcam)
    find_package(cndcam_depthcam REQUIRED)
endif()
if(NOT TARGET cndcam::rectify)
    find_package(cndcam_rectify REQUIRED)
endif()
# calib3d is needed for the SGBM backend (cv::StereoSGBM).
find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)

# ximgproc provides the WLS post-processing filter from opencv_contrib.
find_package(OpenCV QUIET COMPONENTS ximgproc)
if(NOT OpenCV_ximgproc_FOUND)
    message(FATAL_ERROR
        "cndcam_calcdepth requires OpenCV ximgproc because the SGBM pipeline "
        "uses the WLS post-processing filter from opencv_contrib. "
        "Install or rebuild OpenCV with opencv_contrib/ximgproc enabled, then "
        "re-run CMake with OpenCV_DIR set to the correct OpenCVConfig.cmake path "
        "(for example /usr/local/lib/cmake/opencv4).")
endif()

set(CALCDEPTH_SOURCES
    src/factory.cpp
    src/stereo_pipeline.cpp
    src/backends/sgbm_stereo_backend.cpp
    src/backends/sgbm_cuda.cpp)

# The CUDA frame path: GpuMat inputs, wrapCudaFrame, the NSDNet kernels.
if(CNDCAM_WITH_CUDA)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d ximgproc
                                            cudawarping cudaimgproc)
    # The SGBM backend's CUDA path (cv::cuda::StereoSGM) needs cudastereo from
    # opencv_contrib. Without it the backend is CPU only, as before.
    find_package(OpenCV QUIET COMPONENTS cudastereo)
    if(OpenCV_cudastereo_FOUND)
        set(CNDCAM_SGBM_CUDA ON)
        list(APPEND CALCDEPTH_SOURCES src/backends/sgbm_cuda.cu)
        message(STATUS "cndcam_calcdepth: SGBM CUDA path on (OpenCV cudastereo)")
    else()
        set(CNDCAM_SGBM_CUDA OFF)
        message(STATUS "cndcam_calcdepth: SGBM CUDA path off (OpenCV has no cudastereo)")
    endif()
    # Restore the full component list; the QUIET probe above replaced OpenCV_LIBS.
    if(CNDCAM_SGBM_CUDA)
        find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d ximgproc
                                                cudawarping cudaimgproc cudastereo)
    else()
        find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d ximgproc
                                                cudawarping cudaimgproc)
    endif()
endif()

if(CNDCAM_WITH_NSDNET)
    find_package(CUDAToolkit REQUIRED)
    # TensorRT (headers + libs). Allow a hint via CNDCAM_TENSORRT_ROOT.
    find_path(TENSORRT_INCLUDE_DIR NvInfer.h
        HINTS ${CNDCAM_TENSORRT_ROOT} ENV CNDCAM_TENSORRT_ROOT
        PATH_SUFFIXES include)
    find_library(TENSORRT_NVINFER nvinfer
        HINTS ${CNDCAM_TENSORRT_ROOT} ENV CNDCAM_TENSORRT_ROOT
        PATH_SUFFIXES lib lib64)
    find_library(TENSORRT_NVINFER_PLUGIN nvinfer_plugin
        HINTS ${CNDCAM_TENSORRT_ROOT} ENV CNDCAM_TENSORRT_ROOT
        PATH_SUFFIXES lib lib64)
    if(NOT TENSORRT_INCLUDE_DIR OR NOT TENSORRT_NVINFER OR NOT TENSORRT_NVINFER_PLUGIN)
        message(FATAL_ERROR
            "cndcam_calcdepth: CNDCAM_WITH_NSDNET=ON but TensorRT was not found. "
            "Set -DCNDCAM_TENSORRT_ROOT=<tensorrt install> so NvInfer.h and "
            "libnvinfer/libnvinfer_plugin can be located.")
    endif()
    # TensorRTInference.{h,cpp} are vendored under src/backends/trt, so no other
    # source tree is required on the target.
    list(APPEND CALCDEPTH_SOURCES
        src/backends/nsdnet_stereo_backend.cpp
        src/backends/trt/TensorRTInference.cpp)
    # The zero-copy kernels only make sense once the CUDA frame path exists.
    if(CNDCAM_WITH_CUDA)
        list(APPEND CALCDEPTH_SOURCES src/backends/nsdnet_cuda.cu)
    endif()
endif()

add_library(calcdepth SHARED ${CALCDEPTH_SOURCES})
add_library(cndcam::calcdepth ALIAS calcdepth)
set_target_properties(calcdepth PROPERTIES EXPORT_NAME calcdepth OUTPUT_NAME cndcam_calcdepth
    VISIBILITY_INLINES_HIDDEN ON)

target_compile_features(calcdepth PUBLIC cxx_std_17)
if(MSVC)
    target_compile_options(calcdepth PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/utf-8>)
endif()
target_include_directories(calcdepth
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(calcdepth
    PUBLIC
        cndcam::core
        cndcam::depthcam
        cndcam::rectify
        opencv_core     # stereo_pipeline.hpp exposes cv::Mat
    PRIVATE
        ${OpenCV_LIBS})
if(CNDCAM_WITH_CUDA)
    target_link_libraries(calcdepth PRIVATE CUDA::cudart)
    set_target_properties(calcdepth PROPERTIES CUDA_STANDARD 17)
endif()
if(CNDCAM_WITH_NSDNET)
    # nsdnet_shim provides a lightweight core/util/Log.h so the vendored
    # TensorRTInference.cpp resolves #include "core/util/Log.h" to it instead of
    # the heavy Nexell platform logger. The vendored TensorRTInference.{h,cpp}
    # live under src/backends/trt and are found via relative includes.
    target_include_directories(calcdepth PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src/backends/nsdnet_shim
        ${CMAKE_CURRENT_SOURCE_DIR}/src/backends/trt
        ${TENSORRT_INCLUDE_DIR})
    target_link_libraries(calcdepth PRIVATE
        ${TENSORRT_NVINFER} ${TENSORRT_NVINFER_PLUGIN} CUDA::cudart)
endif()
target_compile_definitions(calcdepth PRIVATE
    $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>
    $<$<BOOL:${CNDCAM_WITH_CUDA}>:CNDCAM_HAS_CUDA=1>
    $<$<BOOL:${CNDCAM_WITH_CUDA}>:CNDCAM_CALCDEPTH_USE_CUDA=1>
    $<$<BOOL:${CNDCAM_WITH_NSDNET}>:CNDCAM_HAS_NSDNET=1>
    $<$<BOOL:${CNDCAM_SGBM_CUDA}>:CNDCAM_SGBM_CUDA=1>)

install(TARGETS calcdepth EXPORT cndcam_calcdepthTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT cndcam_calcdepthTargets
    FILE cndcam_calcdepthTargets.cmake
    NAMESPACE cndcam::
    DESTINATION lib/cmake/cndcam_calcdepth)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_calcdepthConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calcdepthConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_calcdepth)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calcdepthConfigVersion.cmake
    VERSION 0.1.0
    COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calcdepthConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calcdepthConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_calcdepth)
