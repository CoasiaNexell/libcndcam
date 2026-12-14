# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(esp876_xu_probe LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Linux only: the whole point is the kernel's UVCIOC_CTRL_QUERY.
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(STATUS "esp876_xu_probe: skipped (Linux only)")
    return()
endif()

# esp876_xu is compiled directly rather than linked from cndcam_depthcam: it
# depends on nothing but the kernel headers, and keeping the probe standalone
# means it can be dropped onto a target with no libcndcam build present.
set(_XU_PROBE_ESP876 ${CMAKE_CURRENT_SOURCE_DIR}/../../cndcam_depthcam/src/backends/esp876)

# The register addresses live in a layout module outside this repository, so the
# probe needs one too. Same resolution order as cndcam_depthcam: an
# architecture-matched archive under prebuilt/, then an explicit lib, then
# source, then the stub -- which leaves the probe able to enumerate selectors
# and lengths but not to touch a register.
if(NOT CNDCAM_ESP876_LAYOUT_LIB AND NOT CNDCAM_ESP876_LAYOUT_SRC)
    set(_XU_PROBE_LAYOUT_GUESS
        "${CMAKE_CURRENT_SOURCE_DIR}/../../../prebuilt/esp876_layout/libcndcam_esp876_layout_${CMAKE_SYSTEM_PROCESSOR}.a")
    if(EXISTS "${_XU_PROBE_LAYOUT_GUESS}")
        set(CNDCAM_ESP876_LAYOUT_LIB "${_XU_PROBE_LAYOUT_GUESS}")
    endif()
endif()

set(_XU_PROBE_SOURCES main.cpp
    ${_XU_PROBE_ESP876}/esp876_xu.cpp
    ${_XU_PROBE_ESP876}/esp876_flash.cpp)
if(NOT CNDCAM_ESP876_LAYOUT_LIB AND CNDCAM_ESP876_LAYOUT_SRC AND EXISTS "${CNDCAM_ESP876_LAYOUT_SRC}")
    list(APPEND _XU_PROBE_SOURCES "${CNDCAM_ESP876_LAYOUT_SRC}")
elseif(NOT CNDCAM_ESP876_LAYOUT_LIB)
    list(APPEND _XU_PROBE_SOURCES ${_XU_PROBE_ESP876}/esp876_layout_stub.cpp)
endif()

add_executable(esp876_xu_probe ${_XU_PROBE_SOURCES})
set_target_properties(esp876_xu_probe PROPERTIES OUTPUT_NAME cndcam_esp876_xu_probe)
target_include_directories(esp876_xu_probe PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cndcam_core/include
    ${CMAKE_BINARY_DIR}/cndcam_core/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cndcam_depthcam/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../../cndcam_depthcam/src
    ${_XU_PROBE_ESP876})
if(CNDCAM_ESP876_LAYOUT_LIB AND EXISTS "${CNDCAM_ESP876_LAYOUT_LIB}")
    target_link_libraries(esp876_xu_probe PRIVATE "${CNDCAM_ESP876_LAYOUT_LIB}")
endif()

if(COMMAND cndcam_copy_runtime_dlls)
    cndcam_copy_runtime_dlls(esp876_xu_probe)
endif()
install(TARGETS esp876_xu_probe RUNTIME DESTINATION bin)
