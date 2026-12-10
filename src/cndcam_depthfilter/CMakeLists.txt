# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_depthfilter LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Default optimization level is Release.
# The hand-written filter loops (median/spatial/temporal/holeFill) lose real-time performance without optimization.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# Allow package discovery from the local workspace install tree for Yocto SDK toolchains.
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE BOTH)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY BOTH)

# The disparity filters use OpenCV core (cv::Mat; cv::cuda::GpuMat on the CUDA path).
find_package(OpenCV REQUIRED COMPONENTS core)
# cndcam::core is header-only and supplies Status for the disparity filters.
if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()

option(CNDCAM_WITH_CUDA "Build CUDA-accelerated pipeline stages" OFF)

set(DEPTHFILTER_SOURCES
    src/disparity_convert.cpp
    src/disparity_spatial.cpp
    src/disparity_guided.cpp
    src/disparity_temporal.cpp)
# The device filters (cndcam/disparity_filter_cuda.hpp) always exist; without
# CUDA they report NotSupported.
if(CNDCAM_WITH_CUDA)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)
    list(APPEND DEPTHFILTER_SOURCES src/disparity_filter_cuda.cu)
else()
    list(APPEND DEPTHFILTER_SOURCES src/disparity_filter_cuda_stub.cpp)
endif()
add_library(depthfilter SHARED ${DEPTHFILTER_SOURCES})
add_library(cndcam::depthfilter ALIAS depthfilter)
set_target_properties(depthfilter PROPERTIES EXPORT_NAME depthfilter OUTPUT_NAME cndcam_depthfilter)
if(WIN32)
    set_target_properties(depthfilter PROPERTIES WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

target_compile_features(depthfilter PUBLIC cxx_std_17)
# The source is UTF-8, independent of the Windows machine's active code page.
if(MSVC)
    target_compile_options(depthfilter PRIVATE $<$<COMPILE_LANGUAGE:CXX>:/utf-8>)
endif()
target_include_directories(depthfilter
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
# Public headers expose cv::Mat, so OpenCV must propagate as PUBLIC
# and be resolved through find_dependency() in the package config.
target_link_libraries(depthfilter PUBLIC cndcam::core ${OpenCV_LIBS})
if(CNDCAM_WITH_CUDA)
    target_link_libraries(depthfilter PRIVATE CUDA::cudart)
    # No fused multiply-add, so float arithmetic follows the host code's
    # rounding as closely as possible (parity with the host filters).
    target_compile_options(depthfilter PRIVATE
        $<$<COMPILE_LANGUAGE:CUDA>:--fmad=false --extended-lambda>)
endif()
target_compile_definitions(depthfilter PRIVATE $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>)

install(TARGETS depthfilter EXPORT cndcam_depthfilterTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT cndcam_depthfilterTargets
    FILE cndcam_depthfilterTargets.cmake
    NAMESPACE cndcam::
    DESTINATION lib/cmake/cndcam_depthfilter)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_depthfilterConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthfilterConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_depthfilter)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthfilterConfigVersion.cmake
    VERSION 0.1.0
    COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthfilterConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthfilterConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_depthfilter)
