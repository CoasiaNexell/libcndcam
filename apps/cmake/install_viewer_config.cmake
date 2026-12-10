# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
# Installs cndcam_config.yaml (CNDCAM_CONFIG_SRC) into <sysconfdir>/cndcam with
# its NSDNet engine paths rewritten: the source tree's ../../resource/models/
# becomes <libdir>/cndcam/models, relative to the installed config. A path left
# naming resource/models fails the install.
#
# Every directory is resolved here, at install time, against
# CMAKE_INSTALL_PREFIX as it is now -- `cmake --install --prefix <dir>` sets it
# -- and not against the prefix the build was configured with.

# A relative prefix (`--prefix install`, -DCMAKE_INSTALL_PREFIX=install) is
# under the current directory, as it is for every other file CMake installs:
# file(INSTALL) resolves it there. file(RELATIVE_PATH) below needs it absolute.
# In an install script the current source directory is the directory cmake was
# run from, on Windows as well, so get_filename_component resolves against it.
set(_cndcam_prefix "${CMAKE_INSTALL_PREFIX}")
if(NOT IS_ABSOLUTE "${_cndcam_prefix}")
    get_filename_component(_cndcam_prefix "${_cndcam_prefix}" ABSOLUTE
                           BASE_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
endif()

# GNUInstallDirs' rule: a relative directory is under the prefix, except that
# sysconfdir is /etc for the prefixes / and /usr, and /etc/opt/<x> for /opt/<x>.
function(_cndcam_full_dir out dir kind)
    if(IS_ABSOLUTE "${dir}")
        set(full "${dir}")
    elseif(kind STREQUAL "SYSCONFDIR" AND _cndcam_prefix MATCHES "^/(usr/?)?$")
        set(full "/${dir}")
    elseif(kind STREQUAL "SYSCONFDIR" AND _cndcam_prefix MATCHES "^/opt/(.*)")
        set(full "/${dir}/opt/${CMAKE_MATCH_1}")
    else()
        set(full "${_cndcam_prefix}/${dir}")
    endif()
    string(REGEX REPLACE "/+$" "" full "${full}")
    set(${out} "${full}" PARENT_SCOPE)
endfunction()

_cndcam_full_dir(bindir "${CNDCAM_INSTALL_BINDIR}" BINDIR)
_cndcam_full_dir(sysconfdir "${CNDCAM_INSTALL_SYSCONFDIR}" SYSCONFDIR)
_cndcam_full_dir(libdir "${CNDCAM_INSTALL_LIBDIR}" LIBDIR)
set(config_dir "${sysconfdir}/cndcam")
file(RELATIVE_PATH models "${config_dir}" "${libdir}/cndcam/models")

file(READ "${CNDCAM_CONFIG_SRC}" text)
string(REPLACE "../../resource/models/" "${models}/" text "${text}")
if(text MATCHES "resource/models")
    message(FATAL_ERROR "cndcam_config.yaml: a path still names resource/models after "
                        "the rewrite to ${models}: ${CNDCAM_CONFIG_SRC}")
endif()
set(dest "$ENV{DESTDIR}${config_dir}/cndcam_config.yaml")
message(STATUS "Installing: ${dest}")
file(WRITE "${dest}" "${text}")
list(APPEND CMAKE_INSTALL_MANIFEST_FILES "${dest}")

# The viewer looks for its config relative to itself, a path fixed when it was
# built. Say so when this prefix puts the config somewhere else.
file(RELATIVE_PATH from_viewer "${bindir}" "${config_dir}/cndcam_config.yaml")
if(DEFINED CNDCAM_VIEWER_INSTALLED_CONFIG
   AND NOT from_viewer STREQUAL CNDCAM_VIEWER_INSTALLED_CONFIG)
    message(WARNING "cndcam-viewer was built to find its config at "
                    "<bindir>/${CNDCAM_VIEWER_INSTALLED_CONFIG}, but this prefix installs it at "
                    "${config_dir}; configure with -DCMAKE_INSTALL_PREFIX=${_cndcam_prefix} "
                    "for a viewer that finds it.")
endif()
