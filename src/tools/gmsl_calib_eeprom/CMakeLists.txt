# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(gmsl_calib_eeprom LANGUAGES CXX)

# Linux only: the EEPROM is reached through sysfs.
if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(STATUS "gmsl_calib_eeprom: skipped (Linux only)")
    return()
endif()

add_executable(gmsl_calib_eeprom main.cpp)
set_target_properties(gmsl_calib_eeprom PROPERTIES OUTPUT_NAME cndcam_gmsl_calib_eeprom)
target_link_libraries(gmsl_calib_eeprom PRIVATE cndcam::calibstore cndcam::rectify)
if(COMMAND cndcam_copy_runtime_dlls)
    cndcam_copy_runtime_dlls(gmsl_calib_eeprom)
endif()
install(TARGETS gmsl_calib_eeprom RUNTIME DESTINATION bin)
