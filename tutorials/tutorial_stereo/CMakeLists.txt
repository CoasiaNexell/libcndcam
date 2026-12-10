# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.18)
project(cndcam_tutorial LANGUAGES CXX)

# Use the enclosing SDK checkout and its staged installation by default.
set(CNDCAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.."
    CACHE PATH "libcndcam source checkout with a staged install/ directory")
list(PREPEND CMAKE_PREFIX_PATH "${CNDCAM_ROOT}/install")
find_package(cndcam_calcdepth REQUIRED CONFIG)
find_package(cndcam_rectify REQUIRED CONFIG)
find_package(cndcam_calibstore REQUIRED CONFIG)
find_package(cndcam_depthcam REQUIRED CONFIG)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui)

add_executable(tutorial_stereo main.cpp cndcam_isp.cpp gpu_runtime.cpp)
find_package(CUDAToolkit QUIET)
if(CUDAToolkit_FOUND)
    target_compile_definitions(tutorial_stereo PRIVATE CNDCAM_TUTORIAL_CUDA_RUNTIME=1)
    target_link_libraries(tutorial_stereo PRIVATE CUDA::cudart)
endif()
target_compile_features(tutorial_stereo PRIVATE cxx_std_17)
target_include_directories(tutorial_stereo PRIVATE ${OpenCV_INCLUDE_DIRS})
# RAW replay runs on the Nexell SW ISP's public API (nexell::swisp::IspSession).
find_package(nexell_swisp 0.10 REQUIRED CONFIG)
target_link_libraries(tutorial_stereo PRIVATE cndcam::calcdepth cndcam::rectify cndcam::calibstore
    cndcam::depthcam nexell::swisp ${OpenCV_LIBS})
if(MSVC)
    target_compile_options(tutorial_stereo PRIVATE /W4)
else()
    target_compile_options(tutorial_stereo PRIVATE -Wall -Wextra)
endif()

# The prebuilt SDK libraries load further SDK libraries of their own.
# DT_RUNPATH only covers direct dependencies; use transitive DT_RPATH on Linux
# so those SDK libraries are found without modifying the external libraries.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set_target_properties(tutorial_stereo PROPERTIES
        BUILD_RPATH "$<TARGET_FILE_DIR:cndcam::calcdepth>;$<TARGET_FILE_DIR:cndcam::depthcam>;$<TARGET_FILE_DIR:cndcam::rectify>;$<TARGET_FILE_DIR:cndcam::calibstore>;$<TARGET_FILE_DIR:nexell::swisp>")
    target_link_options(tutorial_stereo PRIVATE "LINKER:--disable-new-dtags")
endif()
