# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
# The JetPack this build is for, read once at configure time from the Jetson
# Linux release file (CNDCAM_L4T_RELEASE_FILE; the sysroot's when
# cross-compiling). Sets:
#
#   CNDCAM_JETPACK_MAJOR   6 (R36) or 7 (R38, R39); a cache entry, so
#                          -DCNDCAM_JETPACK_MAJOR=<6|7> overrides the file
#   CNDCAM_JETPACK_MODELS  models_jetpack6.2.1 or models_jetpack7.2.2
#                          (the NSDNet engines in resource/)
#   CNDCAM_SWISP_DEB       libnexell-swisp_0.10.0+jp6_arm64.deb or +jp7
#                          (in prebuilt/nexell_swisp/)
#
# Without the release file (not a Jetson) all three are empty. A release with
# no JetPack known here leaves them empty too; whatever needs them (NSDNet
# engines, the SW ISP) stops the configure step then.
#
# The release file is a configure dependency: after a JetPack upgrade the next
# build configures again and picks the other engines and package.

set(CNDCAM_JETPACK_MAJOR "" CACHE STRING
    "JetPack major version (6 or 7); empty reads it from CNDCAM_L4T_RELEASE_FILE")

set(CNDCAM_L4T_RELEASE "")
if(EXISTS "${CNDCAM_L4T_RELEASE_FILE}")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${CNDCAM_L4T_RELEASE_FILE}")
    file(STRINGS "${CNDCAM_L4T_RELEASE_FILE}" CNDCAM_L4T_RELEASE LIMIT_COUNT 1)
endif()

set(_cndcam_jetpack "${CNDCAM_JETPACK_MAJOR}")
if(_cndcam_jetpack STREQUAL "" AND NOT CNDCAM_L4T_RELEASE STREQUAL "")
    if(CNDCAM_L4T_RELEASE MATCHES "^#[ \t]*R36[ \t]+\\(release\\)")
        set(_cndcam_jetpack 6)
    elseif(CNDCAM_L4T_RELEASE MATCHES "^#[ \t]*R(38|39)[ \t]+\\(release\\)")
        set(_cndcam_jetpack 7)
    endif()
endif()

set(CNDCAM_JETPACK_MODELS "")
set(CNDCAM_SWISP_DEB "")
if(_cndcam_jetpack STREQUAL "6")
    set(CNDCAM_JETPACK_MODELS models_jetpack6.2.1)
    set(CNDCAM_SWISP_DEB libnexell-swisp_0.10.0+jp6_arm64.deb)
elseif(_cndcam_jetpack STREQUAL "7")
    set(CNDCAM_JETPACK_MODELS models_jetpack7.2.2)
    set(CNDCAM_SWISP_DEB libnexell-swisp_0.10.0+jp7_arm64.deb)
elseif(NOT _cndcam_jetpack STREQUAL "")
    message(FATAL_ERROR "CNDCAM_JETPACK_MAJOR must be 6 or 7, not \"${_cndcam_jetpack}\"")
endif()

if(NOT _cndcam_jetpack STREQUAL "")
    message(STATUS "CNDCAM: JetPack ${_cndcam_jetpack} (${CNDCAM_JETPACK_MODELS}, ${CNDCAM_SWISP_DEB})")
elseif(NOT CNDCAM_L4T_RELEASE STREQUAL "")
    message(STATUS "CNDCAM: no JetPack known for \"${CNDCAM_L4T_RELEASE}\" "
                   "(-DCNDCAM_JETPACK_MAJOR=<6|7> to choose one)")
endif()
set(CNDCAM_JETPACK_MAJOR_DETECTED "${_cndcam_jetpack}")
unset(_cndcam_jetpack)

# Points <resource>/models at the engines for this JetPack: the source-tree
# config (apps/config/cndcam_config.yaml) names its engines through it.
function(cndcam_link_jetpack_models resource_dir)
    if(CNDCAM_JETPACK_MODELS STREQUAL "")
        return()
    endif()
    set(target "${CNDCAM_JETPACK_MODELS}")
    if(NOT IS_DIRECTORY "${resource_dir}/${target}")
        message(FATAL_ERROR "Missing JetPack model directory: ${resource_dir}/${target}")
    endif()
    set(link "${resource_dir}/models")
    if(EXISTS "${link}" AND NOT IS_SYMLINK "${link}")
        message(FATAL_ERROR "Cannot create the JetPack link: ${link} is a file or directory")
    endif()
    if(IS_SYMLINK "${link}")
        execute_process(COMMAND readlink -- "${link}"
            OUTPUT_VARIABLE current OUTPUT_STRIP_TRAILING_WHITESPACE)
        if(current STREQUAL target)
            return()
        endif()
    endif()
    execute_process(COMMAND ln -sfnT -- "${target}" "${link}" RESULT_VARIABLE result)
    if(NOT result STREQUAL "0")
        message(FATAL_ERROR "Cannot create ${link} -> ${target}: ${result}")
    endif()
    message(STATUS "CNDCAM: ${link} -> ${target}")
endfunction()
