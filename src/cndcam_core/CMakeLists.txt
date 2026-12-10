# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_core LANGUAGES CXX)

# Header-only library for shared types such as Frame, Intrinsics, and ImageBuffer.
# No ROS dependency, and intended to stay cross-platform.

# The ISP's settings (cndcam/isp_config.hpp) are the Nexell SW ISP's
# (nexell/swisp/isp_config.hpp), so they exist only in a build that has the
# installed libnexell-swisp; build_config.hpp says which this is
# (CNDCAM_WITH_SWISP). src/standalone finds the package first; a build of this
# directory alone looks for it here.
if(NOT TARGET nexell::swisp AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(nexell_swisp 0.10 QUIET CONFIG)
endif()
if(TARGET nexell::swisp)
    set(CNDCAM_WITH_SWISP ON)
    get_target_property(_cndcam_swisp_include nexell::swisp INTERFACE_INCLUDE_DIRECTORIES)
else()
    set(CNDCAM_WITH_SWISP OFF)
    set(_cndcam_swisp_include "")
endif()
set(_cndcam_core_generated "${CMAKE_CURRENT_BINARY_DIR}/include")
configure_file(${CMAKE_CURRENT_SOURCE_DIR}/cmake/build_config.hpp.in
               ${_cndcam_core_generated}/cndcam/build_config.hpp @ONLY)

add_library(cndcam_core INTERFACE)
add_library(cndcam::core ALIAS cndcam_core)
# Keep the exported/imported target name aligned with the in-build alias (cndcam::core).
# Without this, applying NAMESPACE would export cndcam::cndcam_core instead,
# which breaks consumers such as cndcam_depthcam that link against cndcam::core through find_package().
set_target_properties(cndcam_core PROPERTIES EXPORT_NAME core)

target_compile_features(cndcam_core INTERFACE cxx_std_17)
target_include_directories(cndcam_core INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${_cndcam_core_generated}>
    $<INSTALL_INTERFACE:include>
)
if(_cndcam_swisp_include)
    # The installed libnexell-swisp's headers (/usr/include), for the build
    # tree; installed, they are already on the compiler's path.
    target_include_directories(cndcam_core INTERFACE
        $<BUILD_INTERFACE:${_cndcam_swisp_include}>)
endif()

install(TARGETS cndcam_core EXPORT cndcam_coreTargets)
if(CNDCAM_WITH_SWISP)
    install(DIRECTORY include/ DESTINATION include)
else()
    install(DIRECTORY include/ DESTINATION include PATTERN isp_config.hpp EXCLUDE)
endif()
install(FILES ${_cndcam_core_generated}/cndcam/build_config.hpp DESTINATION include/cndcam)
install(EXPORT cndcam_coreTargets
    FILE cndcam_coreTargets.cmake
    NAMESPACE cndcam::
    DESTINATION lib/cmake/cndcam_core
)

# ---- Package config for find_package(cndcam_core) ----
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_coreConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_coreConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_core
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_coreConfigVersion.cmake
    VERSION 0.1.0
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_coreConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_coreConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_core
)
