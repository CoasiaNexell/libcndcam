# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)

# Windows takes OpenCV and GLFW from vcpkg, through its toolchain file, as an
# application built on the SDK does.
if(CMAKE_HOST_WIN32 AND NOT CMAKE_TOOLCHAIN_FILE AND NOT DEFINED ENV{CMAKE_TOOLCHAIN_FILE})
    message(FATAL_ERROR "Windows needs vcpkg: pass "
                        "-DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake.")
endif()
# Windows has no RPATH: installing copies the vcpkg DLLs (OpenCV, ...) into
# <prefix>/bin beside the programs and libraries that load them.
if(CMAKE_HOST_WIN32)
    set(X_VCPKG_APPLOCAL_DEPS_INSTALL ON CACHE BOOL "")
endif()

project(cndcam_sdk LANGUAGES CXX)

# On Windows the SDK installs into install/ of this checkout by default: no
# administrator rights, and the tutorials look there first. --prefix or
# -DCMAKE_INSTALL_PREFIX still choose another place.
if(WIN32 AND CMAKE_INSTALL_PREFIX_INITIALIZED_TO_DEFAULT)
    get_filename_component(_cndcam_repo "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
    set(CMAKE_INSTALL_PREFIX "${_cndcam_repo}/install" CACHE PATH "Install prefix" FORCE)
endif()

# ───────────────────────────────────────────────────────────────
# CNDCAM SDK CMake superbuild (Windows/Linux).
#   cmake -S src/standalone -B build
#   cmake --build build -j
# ───────────────────────────────────────────────────────────────

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()
option(CNDCAM_BUILD_APPS       "Build the viewer applications in apps/" ON)
option(CNDCAM_BUILD_TOOLS      "Build diagnostic tools" ON)
option(CNDCAM_BUILD_TESTS      "Build the unit tests (ctest); for developers and CI" OFF)
option(CNDCAM_BUILD_VIEWER     "Build cndcam_imageviewer (ImGui+GLFW)" ON)
option(CNDCAM_BUILD_CALCDEPTH "Build cndcam_calcdepth (stereo→depth)" ON)
option(CNDCAM_WITH_CUDA "Build CUDA-accelerated pipeline stages" OFF)
option(CNDCAM_WITH_NSDNET "Build the NSDNet TensorRT AI depth backend" OFF)

# The VPI/OFA depth backend was removed. Say so to a build script or cache that
# still asks for it, rather than ignoring the flag.
if(CNDCAM_WITH_VPI_OFA)
    message(WARNING
        "CNDCAM_WITH_VPI_OFA is no longer used: the VPI/OFA depth backend was "
        "removed. Use --depth-backend sgbm or nsdnet.")
endif()

# CUDA architecture handling. Several targets (cndcam_imageviewer, and
# cndcam_calcdepth's NSDNet .cu) enable the CUDA language; without an explicit
# architecture CMake >=3.18 warns (CMP0104) and nvcc falls back to a default
# gencode, which can be wrong for the actual Jetson SoC. Set the policy NEW and
# provide a sensible default that the user can always override with
# -DCMAKE_CUDA_ARCHITECTURES=<value> (e.g. 87 Orin, 72 Xavier, or "native").
if(CNDCAM_WITH_CUDA)
    if(POLICY CMP0104)
        cmake_policy(SET CMP0104 NEW)
    endif()
    if(NOT DEFINED CMAKE_CUDA_ARCHITECTURES)
        if(CMAKE_VERSION VERSION_GREATER_EQUAL 3.24)
            # CMake >=3.24 detects the architectures of the GPUs on this machine.
            set(CMAKE_CUDA_ARCHITECTURES native CACHE STRING
                "CUDA architectures (auto-detected; override with -DCMAKE_CUDA_ARCHITECTURES)")
        else()
            # Fallback for older CMake: default to Jetson Orin (SM 8.7).
            set(CMAKE_CUDA_ARCHITECTURES 87 CACHE STRING
                "CUDA architectures (Jetson Orin default; override with -DCMAKE_CUDA_ARCHITECTURES)")
        endif()
        message(STATUS
            "CNDCAM: CMAKE_CUDA_ARCHITECTURES was not set; defaulting to "
            "'${CMAKE_CUDA_ARCHITECTURES}'. Override with -DCMAKE_CUDA_ARCHITECTURES=<value> "
            "(87=Orin, 72=Xavier, 62=TX2, 53=Nano).")
    endif()
endif()

set(_CNDCAM_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)

# A Jetson is a Linux system with an L4T release file (in the sysroot when
# cross-compiling). The file is a cache entry so that another one can stand in.
set(CNDCAM_L4T_RELEASE_FILE "${CMAKE_SYSROOT}/etc/nv_tegra_release" CACHE FILEPATH
    "Jetson Linux release file; a Linux build with this file is a Jetson build")
set(_CNDCAM_ON_JETSON OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND EXISTS "${CNDCAM_L4T_RELEASE_FILE}")
    set(_CNDCAM_ON_JETSON ON)
endif()

# The JetPack of this Jetson, read once here (cmake/jetpack.cmake):
# CNDCAM_JETPACK_MAJOR, CNDCAM_JETPACK_MODELS, CNDCAM_SWISP_DEB. A JetPack
# upgrade reconfigures on the next build. resource/models points at the
# engines for it: the source-tree config names its engines through that link.
include(GNUInstallDirs)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    include(${_CNDCAM_ROOT}/../cmake/jetpack.cmake)
    cndcam_link_jetpack_models("${_CNDCAM_ROOT}/../resource")
endif()
# The NSDNet engines of this JetPack, installed to <prefix>/lib/cndcam/models
# (the installed cndcam_config.yaml names them there). Straight from
# resource/models_jetpack<X>, not through the link.
if(CNDCAM_WITH_NSDNET AND _CNDCAM_ON_JETSON AND CNDCAM_JETPACK_MODELS STREQUAL "")
    message(FATAL_ERROR
        "NSDNet: no engines for this Jetson Linux release (${CNDCAM_L4T_RELEASE_FILE}: "
        "\"${CNDCAM_L4T_RELEASE}\"). Engines exist for JetPack 6 (R36) and JetPack 7 (R38, R39); "
        "-DCNDCAM_JETPACK_MAJOR=<6|7> picks one, -DCNDCAM_WITH_NSDNET=OFF builds without NSDNet.")
endif()
if(CNDCAM_WITH_NSDNET AND NOT CNDCAM_JETPACK_MODELS STREQUAL "")
    file(GLOB _cndcam_engines "${_CNDCAM_ROOT}/../resource/${CNDCAM_JETPACK_MODELS}/*.engine")
    install(FILES ${_cndcam_engines} DESTINATION ${CMAKE_INSTALL_LIBDIR}/cndcam/models)
endif()

# Installed programs and libraries load the SDK libraries from <prefix>/lib,
# wherever the SDK is installed.
set(CMAKE_INSTALL_RPATH "$ORIGIN/../lib")

function(cndcam_copy_runtime_dlls target)
    if(WIN32 AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.21)
        # Not a POST_BUILD step of ${target}: that runs only when ${target}
        # relinks, and an exe does not relink when a DLL it uses is rebuilt
        # with the same exports, so the copy beside it went stale and ran old
        # code. A target of its own runs every build; the script skips DLLs
        # that are already the same.
        add_custom_target(${target}_runtime_dlls ALL
            COMMAND ${CMAKE_COMMAND}
                -D "CNDCAM_RUNTIME_DLLS=$<JOIN:$<TARGET_RUNTIME_DLLS:${target}>,,>"
                -D "CNDCAM_EXTRA_RUNTIME_DLLS=${CNDCAM_EXTRA_RUNTIME_DLLS}"
                -D "CNDCAM_RUNTIME_DEST=$<TARGET_FILE_DIR:${target}>"
                -P ${_CNDCAM_COPY_RUNTIME_DLLS_SCRIPT})
        add_dependencies(${target}_runtime_dlls ${target})
    endif()
endfunction()

if(WIN32 AND CMAKE_VERSION VERSION_GREATER_EQUAL 3.21)
    set(_CNDCAM_COPY_RUNTIME_DLLS_SCRIPT
        ${CMAKE_CURRENT_BINARY_DIR}/cndcam_copy_runtime_dlls.cmake)
    file(WRITE ${_CNDCAM_COPY_RUNTIME_DLLS_SCRIPT} [=[
set(_dlls "")
if(DEFINED CNDCAM_RUNTIME_DLLS AND NOT CNDCAM_RUNTIME_DLLS STREQUAL "")
    string(REPLACE "," ";" _target_dlls "${CNDCAM_RUNTIME_DLLS}")
    list(APPEND _dlls ${_target_dlls})
endif()
if(DEFINED CNDCAM_EXTRA_RUNTIME_DLLS AND NOT CNDCAM_EXTRA_RUNTIME_DLLS STREQUAL "")
    list(APPEND _dlls ${CNDCAM_EXTRA_RUNTIME_DLLS})
endif()
list(REMOVE_DUPLICATES _dlls)
# Targets that share an output directory (the tests in tests/, for one) copy
# the same DLLs here, and a parallel build runs their post-build
# steps at once. A copy that loses that race is fine when the winner left the
# same file behind; anything else is still an error.
foreach(_dll IN LISTS _dlls)
    get_filename_component(_name "${_dll}" NAME)
    set(_dst "${CNDCAM_RUNTIME_DEST}/${_name}")
    file(COPY_FILE "${_dll}" "${_dst}" ONLY_IF_DIFFERENT RESULT _rc)
    if(NOT _rc EQUAL 0)
        execute_process(COMMAND "${CMAKE_COMMAND}" -E compare_files "${_dll}" "${_dst}"
                        RESULT_VARIABLE _same)
        if(NOT _same EQUAL 0)
            message(FATAL_ERROR "cannot copy ${_dll} to ${_dst}: ${_rc}")
        endif()
    endif()
endforeach()
]=])
endif()

# The Nexell SW ISP (libnexell_swisp) is a package of its own, binary only:
# prebuilt/nexell_swisp/libnexell-swisp_<version>+jp<6|7>_arm64.deb (see its
# README.md). On a Jetson that builds the CNS (GMSL) camera -- Jetson capture,
# CNDCAM_WITH_JETSON_CAPTURE -- it is required: the configure step takes the
# package for the installed JetPack (CNDCAM_SWISP_DEB, cmake/jetpack.cmake),
# and installs that package with sudo apt-get when the installed one is missing
# or another version (CNDCAM_SWISP_AUTO_INSTALL, default ON; OFF stops with the
# command instead). Nothing is built without it there. The SDK links the
# installed package and does not install it again. Elsewhere nothing of it is
# used: no GMSL source, and none of the ISP's settings (cndcam::IspConfig is
# nexell::swisp::IspConfig) -- cndcam/build_config.hpp says CNDCAM_WITH_SWISP 0.
#
# cndcam_depthcam declares CNDCAM_WITH_JETSON_CAPTURE with the same default (on
# a Jetson with a CUDA compiler); it is declared here first because the package
# is needed before cndcam_core.
if(_CNDCAM_ON_JETSON AND NOT DEFINED CNDCAM_WITH_JETSON_CAPTURE)
    include(CheckLanguage)
    check_language(CUDA)
    set(_cndcam_jetson_capture_default OFF)
    if(CMAKE_CUDA_COMPILER)
        set(_cndcam_jetson_capture_default ON)
    endif()
    option(CNDCAM_WITH_JETSON_CAPTURE "GPU software ISP for Jetson CSI capture (requires CUDA)"
           ${_cndcam_jetson_capture_default})
endif()
option(CNDCAM_SWISP_AUTO_INSTALL
       "Jetson: install the prebuilt Nexell SW ISP package at configure time when the installed one is missing or another version"
       ON)

# Sets <out_var> to the installed version of <package>, or "" when it is not
# installed (or only its configuration files are left).
function(_cndcam_installed_swisp_version package out_var)
    execute_process(COMMAND dpkg-query -W "-f=\${db:Status-Abbrev}|\${Version}" "${package}"
        RESULT_VARIABLE result OUTPUT_VARIABLE output ERROR_QUIET
        OUTPUT_STRIP_TRAILING_WHITESPACE)
    set(version "")
    if(result STREQUAL "0" AND output MATCHES "^ii *\\|(.+)$")
        set(version "${CMAKE_MATCH_1}")
    endif()
    set(${out_var} "${version}" PARENT_SCOPE)
endfunction()

# 1. Takes <package_dir>/${CNDCAM_SWISP_DEB}, the +jp6 or +jp7 package for this
#    JetPack (cmake/jetpack.cmake).
# 2. Compares the installed package (dpkg-query) with that one (dpkg-deb). The
#    same version passes.
# 3. Missing, or any other version (newer ones too): with
#    CNDCAM_SWISP_AUTO_INSTALL installs the package with sudo apt-get, asking
#    for the sudo password on the terminal; without it stops with the command.
# Every failure stops the configure step.
function(cndcam_ensure_nexell_swisp package_dir)
    if(CNDCAM_SWISP_DEB STREQUAL "")
        message(FATAL_ERROR
            "Nexell SW ISP: no package for this Jetson Linux release (${CNDCAM_L4T_RELEASE_FILE}: "
            "\"${CNDCAM_L4T_RELEASE}\"). Packages exist for JetPack 6 (R36) and JetPack 7 (R38, R39). "
            "To build without the CNS camera, configure with -DCNDCAM_WITH_JETSON_CAPTURE=OFF.")
    endif()
    set(jetpack_major "${CNDCAM_JETPACK_MAJOR_DETECTED}")
    get_filename_component(package_dir "${package_dir}" ABSOLUTE)
    # Earlier configure steps linked libnexell-swisp_<ver>_arm64.deb to the
    # package; the link is not used (nor ignored by git) any more.
    if(IS_SYMLINK "${package_dir}/libnexell-swisp_0.10.0_arm64.deb")
        file(REMOVE "${package_dir}/libnexell-swisp_0.10.0_arm64.deb")
    endif()
    set(target_name "${CNDCAM_SWISP_DEB}")
    set(deb "${package_dir}/${target_name}")
    if(NOT EXISTS "${deb}" OR IS_DIRECTORY "${deb}")
        message(FATAL_ERROR "Nexell SW ISP: missing package ${deb}")
    endif()

    execute_process(COMMAND dpkg-deb -f "${deb}" Package Version
        RESULT_VARIABLE result OUTPUT_VARIABLE fields ERROR_VARIABLE error)
    set(package "")
    set(prebuilt_version "")
    if(result STREQUAL "0" AND fields MATCHES "(^|\n)Package: *([^\n]+)")
        set(package "${CMAKE_MATCH_2}")
    endif()
    if(result STREQUAL "0" AND fields MATCHES "(^|\n)Version: *([^\n]+)")
        set(prebuilt_version "${CMAKE_MATCH_2}")
    endif()
    if(package STREQUAL "" OR prebuilt_version STREQUAL "")
        message(FATAL_ERROR "Nexell SW ISP: cannot read the package and version of ${deb}: ${error}")
    endif()

    _cndcam_installed_swisp_version("${package}" installed_version)
    if(installed_version STREQUAL prebuilt_version)
        message(STATUS "Nexell SW ISP: installed ${package} ${installed_version} matches ${target_name}")
        return()
    endif()

    if(installed_version STREQUAL "")
        set(state "${package} is not installed")
    else()
        set(state "${package} ${installed_version} is installed")
    endif()
    set(apt_args install -y --no-remove --allow-downgrades "${deb}")
    string(JOIN " " apt_command apt-get ${apt_args})
    if(NOT CNDCAM_SWISP_AUTO_INSTALL)
        message(FATAL_ERROR
            "Nexell SW ISP: ${state}; this JetPack ${jetpack_major} build needs ${prebuilt_version} "
            "(${target_name}). Install it and configure again:\n"
            "  sudo ${apt_command}\n"
            "or configure with -DCNDCAM_SWISP_AUTO_INSTALL=ON to install it here.")
    endif()

    execute_process(COMMAND id -u OUTPUT_VARIABLE uid OUTPUT_STRIP_TRAILING_WHITESPACE)
    set(sudo sudo)
    if(uid STREQUAL "0")
        set(sudo "")
    endif()
    message(STATUS "Nexell SW ISP: ${state}; installing ${prebuilt_version} (${target_name}) "
                   "for JetPack ${jetpack_major}"
                   " (-DCNDCAM_SWISP_AUTO_INSTALL=OFF to install it yourself):\n"
                   "  ${sudo} ${apt_command}")
    # No INPUT_FILE/OUTPUT_VARIABLE: sudo and apt-get share this terminal, so
    # sudo can ask for the password and apt's progress is shown.
    execute_process(COMMAND ${sudo} apt-get ${apt_args} RESULT_VARIABLE result)
    _cndcam_installed_swisp_version("${package}" installed_version)
    if(NOT result STREQUAL "0" OR NOT installed_version STREQUAL prebuilt_version)
        if(installed_version STREQUAL "")
            set(installed_version "none")
        endif()
        message(FATAL_ERROR
            "Nexell SW ISP: installing ${target_name} failed (exit ${result}; installed: "
            "${installed_version}). Install it yourself and configure again:\n"
            "  sudo ${apt_command}")
    endif()
    message(STATUS "Nexell SW ISP: installed ${package} ${installed_version}")
    # A find_package() of an earlier configure that failed left NOTFOUND.
    if(NOT nexell_swisp_DIR)
        unset(nexell_swisp_DIR CACHE)
    endif()
endfunction()

set(_CNDCAM_SWISP_REQUIRED OFF)
if(_CNDCAM_ON_JETSON AND CNDCAM_WITH_JETSON_CAPTURE
   AND NOT (DEFINED CNDCAM_WITH_GMSL_STEREO AND NOT CNDCAM_WITH_GMSL_STEREO))
    set(_CNDCAM_SWISP_REQUIRED ON)
    cndcam_ensure_nexell_swisp("${_CNDCAM_ROOT}/../prebuilt/nexell_swisp")
endif()
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    find_package(nexell_swisp 0.10 QUIET CONFIG)
endif()
if(TARGET nexell::swisp)
    message(STATUS "Nexell SW ISP: ${nexell_swisp_VERSION}, ${nexell_swisp_DIR}")
elseif(_CNDCAM_SWISP_REQUIRED)
    message(FATAL_ERROR "Nexell SW ISP: the package is installed, but find_package(nexell_swisp 0.10) "
                        "did not find it (nexell_swisp_DIR=${nexell_swisp_DIR}). Check "
                        "/usr/lib/cmake/nexell_swisp, or reinstall the package.")
else()
    if(_CNDCAM_ON_JETSON)
        set(_cndcam_swisp_why "CNDCAM_WITH_JETSON_CAPTURE or CNDCAM_WITH_GMSL_STEREO is OFF")
    else()
        set(_cndcam_swisp_why "none for ${CMAKE_SYSTEM_NAME}/${CMAKE_SYSTEM_PROCESSOR}")
    endif()
    message(STATUS "Nexell SW ISP: not used (${_cndcam_swisp_why}); "
                   "no GMSL stereo source, no ISP settings")
endif()

# The SW ISP conformance kit (prebuilt/nexell_swisp/test): its app, swisp_conform,
# built against the installed package. Not a ctest test -- the kit is the SW ISP
# release's own check; run it by hand (prebuilt/nexell_swisp/README.md, "test/").
option(CNDCAM_BUILD_SWISP_CONFORM "Build the SW ISP conformance app (prebuilt/nexell_swisp/test)" OFF)
if(CNDCAM_BUILD_SWISP_CONFORM)
    if(TARGET nexell::swisp)
        add_subdirectory(${_CNDCAM_ROOT}/../prebuilt/nexell_swisp/test/app swisp_conformance)
    else()
        message(WARNING "CNDCAM_BUILD_SWISP_CONFORM: nexell_swisp 0.10 not found; swisp_conform not built")
    endif()
endif()

add_subdirectory(${_CNDCAM_ROOT}/cndcam_core cndcam_core)
add_subdirectory(${_CNDCAM_ROOT}/cndcam_depthcam cndcam_depthcam)

# cndcam_calcdepth and cndcam_imageviewer both require cndcam::depthfilter,
# so build it in-tree first.
# Otherwise their find_package(cndcam_depthfilter) fallback fails in non-installed environments.
add_subdirectory(${_CNDCAM_ROOT}/cndcam_depthfilter cndcam_depthfilter)

option(CNDCAM_BUILD_RECTIFY "Build runtime undistortion/rectification library" ON)
if(CNDCAM_BUILD_RECTIFY)
    add_subdirectory(${_CNDCAM_ROOT}/cndcam_rectify cndcam_rectify)
endif()

# Module calibration storage. Needs rectify (the calibration format) and
# depthcam (the eSP876 flash), and Linux interfaces for both.
if(CNDCAM_BUILD_RECTIFY AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_subdirectory(${_CNDCAM_ROOT}/cndcam_calibstore cndcam_calibstore)
endif()

if(CNDCAM_BUILD_CALCDEPTH)
    add_subdirectory(${_CNDCAM_ROOT}/cndcam_calcdepth cndcam_calcdepth)
endif()

if(CNDCAM_BUILD_VIEWER)
    add_subdirectory(${_CNDCAM_ROOT}/cndcam_imageviewer cndcam_imageviewer)
endif()

if(CNDCAM_BUILD_APPS)
    # The applications sit at the repository top level, beside src/: they use the
    # libraries the way an SDK user does, through public headers and targets.
    add_subdirectory(${_CNDCAM_ROOT}/../apps apps)
endif()

if(CNDCAM_BUILD_TOOLS)
    # eSP876 Extension Unit probe. Needs no vendor SDK and no libcndcam target --
    # it talks to the kernel's uvcvideo directly.
    add_subdirectory(${_CNDCAM_ROOT}/tools/esp876_xu_probe esp876_xu_probe)
    # Calibration in a GMSL module's EEPROM: the container is cndcam::calibstore,
    # the schema cndcam::rectify.
    if(TARGET cndcam::calibstore)
        add_subdirectory(${_CNDCAM_ROOT}/tools/gmsl_calib_eeprom gmsl_calib_eeprom)
    endif()
    if(TARGET cndcam::rectify)
        # Recalibration of a stereo calibration against saved raw pairs.
        add_subdirectory(${_CNDCAM_ROOT}/tools/stereo_recal stereo_recal)
    endif()
endif()

if(CNDCAM_BUILD_TESTS)
    enable_testing()
    add_subdirectory(${_CNDCAM_ROOT}/tests tests)
endif()

option(CNDCAM_BUILD_PYTHON "Build the Python module (python/); skipped without Python development files, pybind11 is fetched if not installed" ON)
if(CNDCAM_BUILD_PYTHON)
    add_subdirectory(${_CNDCAM_ROOT}/../python python)
endif()
