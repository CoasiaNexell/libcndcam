# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(stereo_recal LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Recalibration on saved frames: cndcam::rectify and OpenCV, no camera and no
# CUDA, so it runs on a dev host against pairs captured anywhere.
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc)

add_executable(stereo_recal main.cpp)
set_target_properties(stereo_recal PROPERTIES OUTPUT_NAME cndcam_stereo_recal)
target_link_libraries(stereo_recal PRIVATE cndcam::rectify ${OpenCV_LIBS})

if(COMMAND cndcam_copy_runtime_dlls)
    cndcam_copy_runtime_dlls(stereo_recal)
endif()
install(TARGETS stereo_recal RUNTIME DESTINATION bin)
