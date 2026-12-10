# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.18)
project(cndcam_tutorial LANGUAGES CXX)

# Use the enclosing SDK checkout and its staged installation by default.
set(CNDCAM_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.."
    CACHE PATH "libcndcam source checkout with a staged install/ directory")
list(PREPEND CMAKE_PREFIX_PATH "${CNDCAM_ROOT}/install")
find_package(cndcam_depthcam REQUIRED CONFIG)
find_package(OpenCV REQUIRED COMPONENTS core imgproc highgui)

add_executable(tutorial_depth main.cpp)
target_compile_features(tutorial_depth PRIVATE cxx_std_17)
target_include_directories(tutorial_depth PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(tutorial_depth PRIVATE cndcam::depthcam ${OpenCV_LIBS})
if(MSVC)
    target_compile_options(tutorial_depth PRIVATE /W4)
else()
    target_compile_options(tutorial_depth PRIVATE -Wall -Wextra)
endif()

# The prebuilt SDK libraries load further SDK libraries of their own.
# DT_RUNPATH only covers direct dependencies; use transitive DT_RPATH on Linux
# so those SDK libraries are found without modifying the external libraries.
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    set_target_properties(tutorial_depth PROPERTIES
        BUILD_RPATH "$<TARGET_FILE_DIR:cndcam::depthcam>")
    target_link_options(tutorial_depth PRIVATE "LINKER:--disable-new-dtags")
endif()
