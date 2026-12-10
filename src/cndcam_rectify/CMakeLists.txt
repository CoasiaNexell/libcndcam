# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_rectify LANGUAGES CXX)

option(CNDCAM_WITH_CUDA "Build CUDA-accelerated pipeline stages" OFF)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()

# Runtime needs core + imgproc + calib3d for initUndistortRectifyMap() and remap().
# The aruco module is not required.
if(CNDCAM_WITH_CUDA)
    find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d cudawarping)
    find_package(CUDAToolkit REQUIRED)
else()
    find_package(OpenCV REQUIRED COMPONENTS core imgproc calib3d)
endif()

# The calibration format lives here; the GMSL EEPROM container that stores it
# moved to cndcam_calibstore, with the rest of module calibration storage.
set(RECTIFY_SOURCES src/rectify_params.cpp src/rectify.cpp src/rectify_correction.cpp
    src/recalibration_session.cpp src/live_rectification.cpp)
if(CNDCAM_WITH_CUDA)
    list(APPEND RECTIFY_SOURCES src/rectify_cuda_backend.cpp)
endif()
add_library(rectify SHARED ${RECTIFY_SOURCES})
add_library(cndcam::rectify ALIAS rectify)
set_target_properties(rectify PROPERTIES EXPORT_NAME rectify OUTPUT_NAME cndcam_rectify)

target_compile_features(rectify PUBLIC cxx_std_17)
target_include_directories(rectify
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
# RecalibrationSession measures on a thread of its own.
find_package(Threads REQUIRED)
target_link_libraries(rectify PUBLIC cndcam::core PRIVATE ${OpenCV_LIBS} Threads::Threads)
if(CNDCAM_WITH_CUDA)
    target_link_libraries(rectify PRIVATE CUDA::cudart)
endif()
target_compile_definitions(rectify PRIVATE
    $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>
    $<$<BOOL:${CNDCAM_WITH_CUDA}>:CNDCAM_HAS_CUDA=1>)

install(TARGETS rectify EXPORT cndcam_rectifyTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT cndcam_rectifyTargets
    FILE cndcam_rectifyTargets.cmake NAMESPACE cndcam:: DESTINATION lib/cmake/cndcam_rectify)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_rectifyConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_rectifyConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_rectify)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_rectifyConfigVersion.cmake
    VERSION 0.1.0 COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_rectifyConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_rectifyConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_rectify)
