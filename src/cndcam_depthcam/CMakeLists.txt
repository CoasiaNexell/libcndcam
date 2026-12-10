# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.10)
project(cndcam_depthcam LANGUAGES CXX)

option(CNDCAM_WITH_GMSL_STEREO "Build the GMSL stereo adapter slot" ON)
# The CNS cameras sit on a Jetson's CSI ports, and the adapter's exposure and
# white balance loops are built on the Tegra capture path, so there is nothing
# for it to open anywhere else.
if(CNDCAM_WITH_GMSL_STEREO AND NOT CMAKE_SYSTEM_NAME STREQUAL "Linux")
    message(STATUS "CNS GMSL stereo backend: skipped (Linux only)")
    set(CNDCAM_WITH_GMSL_STEREO OFF)
endif()
option(CNDCAM_WITH_STEREO_TEST_SOURCES "Build non-hardware stereo raw sources such as synthetic and image-pair inputs" ON)
option(CNDCAM_BUILD_C_API "Build C-ABI shim (cndcam_depthcam_c)" ON)
# GPU demosaic for the Jetson CSI Bayer sensors. It is the only thing in this
# module that needs CUDA, and every other platform -- the UVC cameras, the x86
# build, Windows -- has no use for it. With it off the capture path converts on
# the CPU exactly as before, but that path computes no statistics, so the GMSL
# auto exposure and auto white balance have nothing to meter and switch
# themselves off at open. So it defaults on where it is wanted: on a Jetson
# (L4T leaves /etc/nv_tegra_release, in the sysroot when cross-compiling) that
# has a CUDA compiler.
if(NOT DEFINED CNDCAM_L4T_RELEASE_FILE)   # src/standalone sets it
    set(CNDCAM_L4T_RELEASE_FILE "${CMAKE_SYSROOT}/etc/nv_tegra_release")
endif()
set(_CNDCAM_ON_JETSON OFF)
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND EXISTS "${CNDCAM_L4T_RELEASE_FILE}")
    set(_CNDCAM_ON_JETSON ON)
endif()
set(_CNDCAM_JETSON_CAPTURE_DEFAULT OFF)
if(_CNDCAM_ON_JETSON)
    include(CheckLanguage)
    check_language(CUDA)
    if(CMAKE_CUDA_COMPILER)
        set(_CNDCAM_JETSON_CAPTURE_DEFAULT ON)
    endif()
endif()
option(CNDCAM_WITH_JETSON_CAPTURE "GPU software ISP for Jetson CSI capture (requires CUDA)"
       ${_CNDCAM_JETSON_CAPTURE_DEFAULT})
# The default reaches a fresh build only: a cache that already holds OFF keeps
# it, and that build would show nothing but the AE checkbox unticking itself.
if(_CNDCAM_ON_JETSON AND CNDCAM_WITH_GMSL_STEREO AND NOT CNDCAM_WITH_JETSON_CAPTURE)
    if(CMAKE_CUDA_COMPILER)
        set(_CNDCAM_JETSON_CAPTURE_FIX "Reconfigure with -DCNDCAM_WITH_JETSON_CAPTURE=ON.")
    else()
        set(_CNDCAM_JETSON_CAPTURE_FIX
            "No CUDA compiler was found: put nvcc on PATH "
            "(export PATH=/usr/local/cuda/bin:$PATH) and reconfigure with "
            "-DCNDCAM_WITH_JETSON_CAPTURE=ON.")
    endif()
    message(WARNING
        "CNDCAM_WITH_JETSON_CAPTURE is OFF on a Jetson. The GMSL cameras will "
        "not be built: their ISP, exposure and white balance are the Nexell SW "
        "ISP's, which runs on the GPU. "
        ${_CNDCAM_JETSON_CAPTURE_FIX})
endif()

# The GMSL adapter hands each pair to the Nexell SW ISP (libnexell_swisp, the
# installed libnexell-swisp package; src/standalone checks, installs and finds
# it). On a Jetson with the GPU path it is required: a build without it would
# leave the CNS camera out without a word. Elsewhere the adapter is not built;
# cndcam::IspConfig still is, from the library's headers.
if(CNDCAM_WITH_GMSL_STEREO AND NOT TARGET nexell::swisp)
    find_package(nexell_swisp 0.10 QUIET CONFIG)
endif()
if(CNDCAM_WITH_GMSL_STEREO AND _CNDCAM_ON_JETSON AND CNDCAM_WITH_JETSON_CAPTURE
   AND NOT TARGET nexell::swisp)
    message(FATAL_ERROR
        "CNS GMSL stereo backend: the Nexell SW ISP is not installed. Install "
        "prebuilt/nexell_swisp/libnexell-swisp_<version>+jp<6|7>_arm64.deb for this JetPack "
        "(sudo apt install ./prebuilt/nexell_swisp/...; src/standalone does it at configure "
        "time), or configure with -DCNDCAM_WITH_GMSL_STEREO=OFF to build without the CNS camera.")
endif()
if(CNDCAM_WITH_GMSL_STEREO AND NOT (TARGET nexell::swisp AND CNDCAM_WITH_JETSON_CAPTURE))
    message(STATUS "CNS GMSL stereo backend: skipped (needs a Jetson with the Nexell SW ISP "
                   "installed and CNDCAM_WITH_JETSON_CAPTURE)")
    set(CNDCAM_WITH_GMSL_STEREO OFF)
endif()

# cndcam_core already exists in a superbuild through add_subdirectory();
# in standalone builds, search for an installed package.
if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()
find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio imgcodecs)

# ---- cndcam_depthcam (C++ API) ----
# Always include the CND adapter.
set(DEPTHCAM_SOURCES
    src/version.cpp
    src/factory.cpp
    src/align.cpp
    src/usb_device_probe.cpp
    src/v4l2_device_probe.cpp
    src/gmsl_device_probe.cpp
    src/context.cpp
    src/device.cpp
    src/pipeline.cpp
    src/backends/cnd_usb_adapter.cpp)

# eSP876 over V4L2 + the kernel's UVC Extension Unit. No vendor SDK, so this is
# unconditional on Linux -- it is what makes the eSP876 work in a default build.
# Windows reaches the same Extension Unit through Media Foundation and KS
# (esp876_uvc_win.cpp).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux" OR WIN32)
    list(APPEND DEPTHCAM_SOURCES
        src/backends/esp876/esp876_xu.cpp
        src/backends/esp876/esp876_flash.cpp)
    if(WIN32)
        list(APPEND DEPTHCAM_SOURCES src/backends/esp876/esp876_uvc_win.cpp
                                     src/backends/esp876/esp876_capture_win.cpp
                                     src/backends/esp876/esp876_controls_win.cpp)
    endif()

    # The flash-read engine needs a layout module, and the device-specific
    # values live in that module rather than in this repository. Use its
    # binary package by default; CNDCAM_ESP876_LAYOUT_SRC is an override for
    # layout maintainers. With no package or source the stub reports the
    # capability unavailable.
    # Discover the architecture's binary automatically. The private package may
    # live beside the checkout OR beside the build directory (also when the
    # source is on a network drive). It stays outside the public checkout.
    # Explicit CNDCAM_ESP876_LAYOUT_LIB / _SRC override discovery.
    if(NOT CNDCAM_ESP876_LAYOUT_LIB AND NOT CNDCAM_ESP876_LAYOUT_SRC)
        # Windows names its processor AMD64 / ARM64, and MSVC wants a .lib.
        if(MSVC)
            set(_CNDCAM_LAYOUT_FILE "cndcam_esp876_layout_${CMAKE_SYSTEM_PROCESSOR}.lib")
        else()
            set(_CNDCAM_LAYOUT_FILE "libcndcam_esp876_layout_${CMAKE_SYSTEM_PROCESSOR}.a")
        endif()
        set(_CNDCAM_LAYOUT_DIRS
            "${CMAKE_CURRENT_SOURCE_DIR}/../../prebuilt/esp876_layout"
            "${CMAKE_CURRENT_SOURCE_DIR}/../../../private_layout"
            "${CMAKE_BINARY_DIR}/../private_layout")
        foreach(_dir IN LISTS _CNDCAM_LAYOUT_DIRS)
            if(EXISTS "${_dir}/${_CNDCAM_LAYOUT_FILE}")
                get_filename_component(CNDCAM_ESP876_LAYOUT_LIB
                    "${_dir}/${_CNDCAM_LAYOUT_FILE}" ABSOLUTE)
                if(MSVC)
                    get_filename_component(_stem "${_CNDCAM_LAYOUT_FILE}" NAME_WE)
                    if(EXISTS "${_dir}/${_stem}d.lib")
                        get_filename_component(_CNDCAM_LAYOUT_DEBUG_LIB
                            "${_dir}/${_stem}d.lib" ABSOLUTE)
                    endif()
                endif()
                break()
            endif()
        endforeach()
    endif()

    # A prebuilt library takes precedence, because that is how a release ships
    # the capability without the values: the archive can sit in the repository
    # while its source stays private.
    if(CNDCAM_ESP876_LAYOUT_LIB AND EXISTS "${CNDCAM_ESP876_LAYOUT_LIB}")
        set(_CNDCAM_LAYOUT_LIB "${CNDCAM_ESP876_LAYOUT_LIB}")
        message(STATUS "eSP876 layout: ${CNDCAM_ESP876_LAYOUT_LIB} (prebuilt)")
        # An archive older than the interface it implements still links -- every
        # function it is missing simply reports itself unavailable -- so a stale
        # one costs a capability without costing a build. That is the quiet kind
        # of wrong: on a Jetson it would read no calibration and replay the old
        # interleave sequence, and nothing would say so. Each architecture needs
        # its own rebuild, and they drift apart when only one machine is to hand.
        #
        # So every function esp876_layout.hpp declares has to be defined in the
        # archive, looked up by its mangled name (GCC/Clang: ...6layout<len><name>E;
        # MSVC: ?<name>@layout@esp876@cndcam@@). An earlier check compared file
        # times, and warned after every checkout and every comment-only change
        # to the header; this one warns only when a function is really missing.
        # It does not see a changed signature under the same name.
        set(_CNDCAM_LAYOUT_HPP
            "${CMAKE_CURRENT_SOURCE_DIR}/src/backends/esp876/esp876_layout.hpp")
        file(STRINGS "${_CNDCAM_LAYOUT_HPP}" _cndcam_layout_decls
             REGEX "^[A-Za-z][A-Za-z0-9_:<>]*[ *&]+[A-Za-z_][A-Za-z0-9_]*[ ]*\\(")
        file(STRINGS "${CNDCAM_ESP876_LAYOUT_LIB}" _cndcam_layout_syms
             REGEX "6layout[0-9]+[A-Za-z_][A-Za-z0-9_]*E|@layout@esp876@cndcam@@")
        string(JOIN "\n" _cndcam_layout_syms ${_cndcam_layout_syms})
        set(_cndcam_layout_missing "")
        foreach(_decl IN LISTS _cndcam_layout_decls)
            if(_decl MATCHES "^[A-Za-z][A-Za-z0-9_:<>]*[ *&]+([A-Za-z_][A-Za-z0-9_]*)[ ]*\\(")
                set(_name "${CMAKE_MATCH_1}")
                string(LENGTH "${_name}" _len)
                string(FIND "${_cndcam_layout_syms}" "6layout${_len}${_name}E" _gnu)
                string(FIND "${_cndcam_layout_syms}" "?${_name}@layout@esp876@cndcam@@" _msvc)
                if(_gnu EQUAL -1 AND _msvc EQUAL -1)
                    list(APPEND _cndcam_layout_missing "${_name}")
                endif()
            endif()
        endforeach()
        if(_cndcam_layout_missing)
            list(REMOVE_DUPLICATES _cndcam_layout_missing)
            string(JOIN ", " _cndcam_layout_missing_text ${_cndcam_layout_missing})
            message(WARNING
                "eSP876 layout archive lacks functions esp876_layout.hpp declares "
                "(${_cndcam_layout_missing_text}):\n"
                "  ${CNDCAM_ESP876_LAYOUT_LIB}\n"
                "It will link, and those functions will report themselves unavailable "
                "instead of working. Rebuild it on this architecture -- see "
                "prebuilt/esp876_layout/README.md.")
        endif()
        # MSVC has no weak defaults, so a .lib that predates a function would
        # fail the link instead. For the sparse mode, look for it in the library
        # (and its Debug twin) and compile the default when it is missing.
        if(MSVC)
            set(_CNDCAM_LAYOUT_HAS_SPARSE ON)
            foreach(_lib IN ITEMS "${_CNDCAM_LAYOUT_LIB}" "${_CNDCAM_LAYOUT_DEBUG_LIB}")
                if(_lib AND EXISTS "${_lib}")
                    file(STRINGS "${_lib}" _sparse_sym REGEX "sparseModeLayout@layout@esp876"
                         LIMIT_COUNT 1)
                    if(NOT _sparse_sym)
                        set(_CNDCAM_LAYOUT_HAS_SPARSE OFF)
                    endif()
                endif()
            endforeach()
            if(NOT _CNDCAM_LAYOUT_HAS_SPARSE)
                set(_CNDCAM_LAYOUT_WITHOUT_SPARSE ON)
                message(STATUS "eSP876 layout: library predates the sparse mode; it is unavailable")
            endif()
        endif()
    elseif(CNDCAM_ESP876_LAYOUT_SRC AND EXISTS "${CNDCAM_ESP876_LAYOUT_SRC}")
        list(APPEND DEPTHCAM_SOURCES "${CNDCAM_ESP876_LAYOUT_SRC}")
        message(STATUS "eSP876 layout: ${CNDCAM_ESP876_LAYOUT_SRC} (source)")
    else()
        list(APPEND DEPTHCAM_SOURCES src/backends/esp876/esp876_layout_stub.cpp)
        # MSVC cannot use GNU weak function attributes: compile these defaults
        # only with the stub. See esp876_flash.cpp.
        set(_CNDCAM_LAYOUT_STUB ON)
        if(CNDCAM_ESP876_LAYOUT_SRC)
            message(WARNING "CNDCAM_ESP876_LAYOUT_SRC=${CNDCAM_ESP876_LAYOUT_SRC} does not exist; using the stub")
        else()
            message(STATUS "eSP876 layout: none (stub; eSP876 unavailable)")
        endif()
    endif()
endif()

# The CNS GMSL pair: V4L2 capture, pairing and the sensors here, the ISP and
# the 3A loops in the Nexell SW ISP (nexell::swisp::IspSession).
if(CNDCAM_WITH_GMSL_STEREO)
    list(APPEND DEPTHCAM_SOURCES
        src/backends/cns_gmsl_adapter.cpp)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        list(APPEND DEPTHCAM_SOURCES
            src/backends/tegra/tegra_v4l2_capture.cpp
            src/backends/tegra/tegra_eye_capture.cpp)
    endif()
endif()

if(CNDCAM_WITH_STEREO_TEST_SOURCES)
    list(APPEND DEPTHCAM_SOURCES
        src/sources/image_pair_stereo_source.cpp
        src/sources/synthetic_stereo_source.cpp)
endif()

add_library(depthcam SHARED ${DEPTHCAM_SOURCES})
add_library(cndcam::depthcam ALIAS depthcam)
set_target_properties(depthcam PROPERTIES
    EXPORT_NAME depthcam
    OUTPUT_NAME cndcam_depthcam
    VISIBILITY_INLINES_HIDDEN ON)

target_compile_features(depthcam PUBLIC cxx_std_17)
target_include_directories(depthcam
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)
# The SW ISP (ISP, AE/AWB, profiles) is libnexell_swisp; the GMSL adapter
# reaches it through its public API only. Public: cndcam/isp_config_io.hpp
# names its readIspConfig / writeIspConfig.
target_link_libraries(depthcam PUBLIC cndcam::core PRIVATE ${OpenCV_LIBS})
if(CNDCAM_WITH_GMSL_STEREO)
    target_link_libraries(depthcam PUBLIC nexell::swisp)
endif()
set(CNDCAM_DEPTHCAM_WITH_SWISP ${CNDCAM_WITH_GMSL_STEREO})
# The private layout module lives outside the tree but includes
# esp876_layout.hpp from here, so the chip's own directory is on the path and
# not just backends/.
target_include_directories(depthcam PRIVATE src/backends src/backends/esp876)
if(_CNDCAM_LAYOUT_LIB)
    if(_CNDCAM_LAYOUT_DEBUG_LIB)
        target_link_libraries(depthcam PRIVATE
            optimized "${_CNDCAM_LAYOUT_LIB}" debug "${_CNDCAM_LAYOUT_DEBUG_LIB}")
    else()
        target_link_libraries(depthcam PRIVATE "${_CNDCAM_LAYOUT_LIB}")
    endif()
endif()
target_compile_definitions(depthcam PRIVATE $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>)

# The release the library reports (cndcam/version.hpp), from the release_X.Y.Z
# tags. Asked of git on every build rather than once at configure, which would
# go stale with the next commit; cmake/cndcam_version.cmake rewrites the header
# only when it changes. A source with no git history (an archive) reports the
# override, or "unknown".
find_package(Git QUIET)
set(CNDCAM_VERSION_OVERRIDE "" CACHE STRING
    "Version to report instead of asking git, for a source without git history (for example 0.9.0)")
set(_CNDCAM_VERSION_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(_CNDCAM_VERSION_ARGS
    -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
    -DOUT=${_CNDCAM_VERSION_DIR}/cndcam_version_info.h
    -DGIT_EXECUTABLE=${GIT_EXECUTABLE}
    -DOVERRIDE=${CNDCAM_VERSION_OVERRIDE}
    -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_version.cmake)
# Once now, so the header exists for a first build and for IDE indexing.
execute_process(COMMAND ${CMAKE_COMMAND} ${_CNDCAM_VERSION_ARGS})
add_custom_target(cndcam_version_info
    COMMAND ${CMAKE_COMMAND} ${_CNDCAM_VERSION_ARGS}
    BYPRODUCTS ${_CNDCAM_VERSION_DIR}/cndcam_version_info.h
    VERBATIM)
add_dependencies(depthcam cndcam_version_info)
target_include_directories(depthcam PRIVATE ${_CNDCAM_VERSION_DIR})
# Per configuration, for a multi-config generator (Visual Studio).
set_source_files_properties(src/version.cpp PROPERTIES
    COMPILE_DEFINITIONS "CNDCAM_BUILD_CONFIG=\"$<CONFIG>\"")

if(_CNDCAM_LAYOUT_STUB)
    target_compile_definitions(depthcam PRIVATE CNDCAM_ESP876_LAYOUT_STUB)
endif()
if(_CNDCAM_LAYOUT_WITHOUT_SPARSE)
    target_compile_definitions(depthcam PRIVATE CNDCAM_ESP876_LAYOUT_WITHOUT_SPARSE)
endif()

# probeUsbDevices() enumerates through SetupAPI on Windows, and finds each
# device's hub, for its link rate, through the configuration manager.
if(WIN32)
    target_link_libraries(depthcam PRIVATE setupapi cfgmgr32)
    # The eSP876 Extension Unit and capture pins through Media Foundation; see
    # esp876_uvc_win.hpp.
    target_link_libraries(depthcam PRIVATE mf mfplat mfreadwrite mfuuid ole32)
endif()

if(CNDCAM_WITH_GMSL_STEREO)
    target_compile_definitions(depthcam PRIVATE CNDCAM_WITH_GMSL_STEREO)
endif()

if(CNDCAM_WITH_STEREO_TEST_SOURCES)
    target_compile_definitions(depthcam PRIVATE CNDCAM_WITH_STEREO_TEST_SOURCES)
endif()

if(CNDCAM_WITH_JETSON_CAPTURE)
    # The adapter's #if blocks for the GPU path; the kernels themselves are in
    # libnexell_swisp.
    target_compile_definitions(depthcam PRIVATE CNDCAM_WITH_JETSON_CAPTURE)
endif()

install(TARGETS depthcam EXPORT cndcam_depthcamTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
# cndcam/isp_config_io.hpp is the SW ISP's reader and writer: only in a build
# that has it (cndcam/build_config.hpp, CNDCAM_WITH_SWISP).
if(TARGET nexell::swisp)
    install(DIRECTORY include/ DESTINATION include)
else()
    install(DIRECTORY include/ DESTINATION include PATTERN isp_config_io.hpp EXCLUDE)
endif()

# ---- C-ABI shim ----
if(CNDCAM_BUILD_C_API)
    add_library(depthcam_c SHARED c_api/src/cndcam_c.cpp)
    add_library(cndcam::depthcam_c ALIAS depthcam_c)
    set_target_properties(depthcam_c PROPERTIES
        EXPORT_NAME depthcam_c
        OUTPUT_NAME cndcam_depthcam_c)
    target_include_directories(depthcam_c PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/c_api/include>
        $<INSTALL_INTERFACE:include>)
    target_link_libraries(depthcam_c PRIVATE depthcam)
    target_compile_definitions(depthcam_c PRIVATE $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED>)
    install(TARGETS depthcam_c EXPORT cndcam_depthcamTargets
        ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
    install(DIRECTORY c_api/include/ DESTINATION include)
endif()

install(EXPORT cndcam_depthcamTargets
    FILE cndcam_depthcamTargets.cmake
    NAMESPACE cndcam::
    DESTINATION lib/cmake/cndcam_depthcam)

# ---- Package config for find_package(cndcam_depthcam) ----
include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_depthcamConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthcamConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_depthcam
)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthcamConfigVersion.cmake
    VERSION 0.1.0
    COMPATIBILITY SameMajorVersion
)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthcamConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_depthcamConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_depthcam
)
