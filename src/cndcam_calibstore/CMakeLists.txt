# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_calibstore LANGUAGES CXX)

# Where a camera module keeps its own calibration: an eSP876's flash (CND100,
# CND110) and a GMSL module's EEPROM (CNS100, CNS101), behind one interface.
# Linux only -- both are reached through Linux interfaces (uvcvideo, sysfs).

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()
if(NOT TARGET cndcam::depthcam)
    find_package(cndcam_depthcam REQUIRED)
endif()
if(NOT TARGET cndcam::rectify)
    find_package(cndcam_rectify REQUIRED)
endif()
# The EEPROM container's CRC and its compressed-payload case.
find_package(ZLIB REQUIRED)

# calib_eeprom.cpp depends on nothing but zlib and its own header, on purpose:
# a tool that will not link the SDK compiles it as it stands.
add_library(calibstore SHARED src/calib_store.cpp src/calib_eeprom.cpp)
add_library(cndcam::calibstore ALIAS calibstore)
set_target_properties(calibstore PROPERTIES EXPORT_NAME calibstore OUTPUT_NAME cndcam_calibstore)

target_compile_features(calibstore PUBLIC cxx_std_17)
target_include_directories(calibstore
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>)
# Public: calib_store.hpp names types from both (Esp876SlotFiles,
# StereoRectifyParams), and the rig comes from their decoders.
target_link_libraries(calibstore
    PUBLIC cndcam::core cndcam::depthcam cndcam::rectify
    PRIVATE ZLIB::ZLIB)
target_compile_definitions(calibstore PRIVATE
    $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>)

install(TARGETS calibstore EXPORT cndcam_calibstoreTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT cndcam_calibstoreTargets
    FILE cndcam_calibstoreTargets.cmake NAMESPACE cndcam:: DESTINATION lib/cmake/cndcam_calibstore)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_calibstoreConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calibstoreConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_calibstore)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calibstoreConfigVersion.cmake
    VERSION 0.1.0 COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calibstoreConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_calibstoreConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_calibstore)
