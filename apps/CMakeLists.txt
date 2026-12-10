# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
# The viewer application, built on top of the libraries from the SDK superbuild.
#
# cndcam-viewer: the CNS and CND sessions in one window. cndcam_viewer.cpp is
# the shell and config/cndcam_config.yaml the CNS session's NSDNet engine and ISP preset
# mapping.
#
#   session/  the two sessions (cnd_session.cpp, cns_session.cpp) and what the
#             shell and a session share (session.hpp)
#   common/   what the sessions share: the Capture section's writers
#             (capture_save.hpp), the Log strip's helpers and the depth display
#             range (view_helpers.hpp), the image-pair replay
#             (file_replay_source)

if(TARGET cndcam::imageviewer)
    add_library(cndcam_apps_include INTERFACE)
    target_include_directories(cndcam_apps_include INTERFACE
        ${CMAKE_CURRENT_SOURCE_DIR}/session ${CMAKE_CURRENT_SOURCE_DIR}/common)

    # The sessions run capture threads of their own, and nothing they link is
    # guaranteed to pull pthread in.
    find_package(Threads REQUIRED)
    # The Capture section writes PNGs and depth files itself (capture_save.hpp).
    find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

    add_executable(cndcam_viewer cndcam_viewer.cpp session/cnd_session.cpp
                   common/viewer_startup_config.cpp)
    set_target_properties(cndcam_viewer PROPERTIES OUTPUT_NAME cndcam-viewer)
    target_link_libraries(cndcam_viewer PRIVATE cndcam::depthcam cndcam::imageviewer
                          Threads::Threads cndcam_apps_include ${OpenCV_LIBS})
    # Where the viewer finds cndcam_config.yaml (viewer_startup_config.cpp):
    # installed, <bindir>/../etc/cndcam/ (CNDCAM_VIEWER_INSTALLED_CONFIG, relative
    # to the executable); run from the build tree, the source tree's, whose
    # engine paths are relative to it (CNDCAM_VIEWER_CONFIG_FALLBACK).
    include(GNUInstallDirs)
    file(RELATIVE_PATH _cv_installed_config "${CMAKE_INSTALL_FULL_BINDIR}"
         "${CMAKE_INSTALL_FULL_SYSCONFDIR}/cndcam/cndcam_config.yaml")
    target_compile_definitions(cndcam_viewer PRIVATE
        CNDCAM_VIEWER_INSTALLED_CONFIG="${_cv_installed_config}"
        CNDCAM_VIEWER_CONFIG_FALLBACK="${CMAKE_CURRENT_SOURCE_DIR}/config/cndcam_config.yaml")
    # The JetPack the engines and SW ISP of this build are for: the viewer warns
    # when it runs on another one (cmake/jetpack.cmake).
    if(CNDCAM_JETPACK_MAJOR_DETECTED)
        target_compile_definitions(cndcam_viewer PRIVATE
            CNDCAM_VIEWER_BUILD_JETPACK=${CNDCAM_JETPACK_MAJOR_DETECTED})
    endif()

    # The About window's build time: a source rewritten on every build
    # (cmake/viewer_build_stamp.cmake), once now so it exists for the first.
    set(_cv_stamp "${CMAKE_CURRENT_BINARY_DIR}/viewer_build_stamp.cpp")
    set(_cv_stamp_args -DOUT=${_cv_stamp} -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/viewer_build_stamp.cmake)
    execute_process(COMMAND ${CMAKE_COMMAND} ${_cv_stamp_args})
    add_custom_target(cndcam_viewer_build_stamp
        COMMAND ${CMAKE_COMMAND} ${_cv_stamp_args}
        BYPRODUCTS ${_cv_stamp}
        VERBATIM)
    target_sources(cndcam_viewer PRIVATE ${_cv_stamp})
    add_dependencies(cndcam_viewer cndcam_viewer_build_stamp)

    # The About window says whether this build has the CUDA stages, and which
    # toolkit it was built with.
    if(CNDCAM_WITH_CUDA)
        find_package(CUDAToolkit QUIET)
        target_compile_definitions(cndcam_viewer PRIVATE
            CNDCAM_VIEWER_CUDA_VERSION="${CUDAToolkit_VERSION}")
    endif()
    # The CND session's Calibration view for a mode the chip rectifies: the
    # chip's rectification is published to it through cndcam_rectify. Hidden by
    # default (the code and the API stay); ON brings the tab back.
    option(CNDCAM_VIEWER_CND_RECALIBRATION "cndcam-viewer shows the CND session's Calibration tab" OFF)
    if(TARGET cndcam::rectify)
        target_link_libraries(cndcam_viewer PRIVATE cndcam::rectify)
        target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_VIEWER_WITH_RECTIFY=1)
        if(CNDCAM_VIEWER_CND_RECALIBRATION)
            target_compile_definitions(cndcam_viewer PRIVATE USB_VIEWER_RECALIBRATION=1)
        endif()
    endif()

    # The Nexell SW ISP's version in the About window, where it is linked.
    if(TARGET nexell::swisp)
        target_link_libraries(cndcam_viewer PRIVATE nexell::swisp)
        target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_VIEWER_WITH_SWISP=1)
    endif()

    # The CNS session: GMSL stereo with the depth computed on the host. Linux
    # only by default; on Windows its toolbar button stays, disabled.
    set(_cv_cns_default ON)
    if(WIN32)
        set(_cv_cns_default OFF)
    endif()
    option(CNDCAM_VIEWER_WITH_CNS "cndcam-viewer builds its CNS session" ${_cv_cns_default})
    if(CNDCAM_VIEWER_WITH_CNS AND TARGET cndcam::rectify AND TARGET cndcam::calcdepth AND
       TARGET cndcam::calibstore)
        find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio)
        target_sources(cndcam_viewer PRIVATE session/cns_session.cpp common/file_replay_source.cpp)
        target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_VIEWER_WITH_CNS=1)
        # The CNS session drains the device before it releases its engines.
        if(CNDCAM_WITH_CUDA OR CNDCAM_WITH_NSDNET)
            find_package(CUDAToolkit REQUIRED)
            target_link_libraries(cndcam_viewer PRIVATE CUDA::cudart)
            target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_VIEWER_CNS_CUDA)
        endif()
        option(CNDCAM_DEMO_PROFILE "The CNS session prints [timing] stage measurements" OFF)
        if(CNDCAM_DEMO_PROFILE)
            target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_DEMO_PROFILE)
            if(CNDCAM_WITH_CUDA OR CNDCAM_WITH_NSDNET)
                find_package(CUDAToolkit REQUIRED)
                target_link_libraries(cndcam_viewer PRIVATE CUDA::cudart)
                target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_DEMO_PROFILE_CUDA)
            endif()
        endif()
        option(CNDCAM_DEMO_PRINT_SETTINGS "The CNS session prints every setting when it opens" OFF)
        if(CNDCAM_DEMO_PRINT_SETTINGS)
            target_compile_definitions(cndcam_viewer PRIVATE CNDCAM_DEMO_PRINT_SETTINGS)
        endif()
        target_link_libraries(cndcam_viewer PRIVATE cndcam::calibstore cndcam::calcdepth
                              cndcam::depthfilter ${OpenCV_LIBS})
    endif()

    if(COMMAND cndcam_copy_runtime_dlls)
        cndcam_copy_runtime_dlls(cndcam_viewer)
    endif()

    # Installed: <prefix>/bin/cndcam-viewer and <sysconfdir>/cndcam/cndcam_config.yaml,
    # whose engine paths are rewritten from the source tree's resource/models/
    # to the installed engines in <libdir>/cndcam/models/ (relative to the
    # config). The directories are resolved at install time against the prefix
    # in effect then, so `cmake --install --prefix <dir>` is honoured.
    install(TARGETS cndcam_viewer RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
    install(CODE "set(CNDCAM_CONFIG_SRC [[${CMAKE_CURRENT_SOURCE_DIR}/config/cndcam_config.yaml]])
set(CNDCAM_INSTALL_BINDIR [[${CMAKE_INSTALL_BINDIR}]])
set(CNDCAM_INSTALL_SYSCONFDIR [[${CMAKE_INSTALL_SYSCONFDIR}]])
set(CNDCAM_INSTALL_LIBDIR [[${CMAKE_INSTALL_LIBDIR}]])
set(CNDCAM_VIEWER_INSTALLED_CONFIG [[${_cv_installed_config}]])")
    install(SCRIPT ${CMAKE_CURRENT_SOURCE_DIR}/cmake/install_viewer_config.cmake)
endif()
