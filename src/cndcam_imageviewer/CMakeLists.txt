# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.14) # FetchContent_MakeAvailable
project(cndcam_imageviewer LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# Select the GL backend.
# Default to desktop GL on normal Linux/Windows development machines, including Jetson Ubuntu.
# Use gles3 explicitly for embedded Wayland targets such as Yocto images.
if(NOT DEFINED NXVIEW_GL_BACKEND)
    set(NXVIEW_GL_BACKEND "desktop_gl3")
endif()
message(STATUS "cndcam_imageviewer GL backend: ${NXVIEW_GL_BACKEND}")

if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()
# Shared depth post-processing filter library.
# In a superbuild the target already exists; in standalone mode, search for an installed package.
if(NOT TARGET cndcam::depthfilter)
    find_package(cndcam_depthfilter REQUIRED)
endif()
option(CNDCAM_WITH_CUDA "Build CUDA-accelerated pipeline stages" OFF)

find_package(OpenCV REQUIRED COMPONENTS core imgproc)
if(CNDCAM_WITH_CUDA)
    enable_language(CUDA)
    find_package(CUDAToolkit REQUIRED)
    find_package(OpenCV QUIET COMPONENTS cudaimgproc cudawarping)
    if(NOT (OpenCV_cudaimgproc_FOUND AND OpenCV_cudawarping_FOUND))
        message(FATAL_ERROR
            "cndcam_imageviewer: CNDCAM_WITH_CUDA=ON requires OpenCV "
            "cudaimgproc and cudawarping")
    endif()
endif()

include(FetchContent)

# Prefer a system GLFW package first, and fetch sources only as a fallback.
# This keeps both Yocto and host builds working.
find_package(glfw3 QUIET)
if(NOT glfw3_FOUND)
    FetchContent_Declare(glfw GIT_REPOSITORY https://github.com/glfw/glfw.git GIT_TAG 3.3.8)
    set(GLFW_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    # Linked statically into imageviewer, so the SDK install does not ship it.
    set(GLFW_INSTALL OFF CACHE BOOL "" FORCE)
    if(NXVIEW_GL_BACKEND STREQUAL "gles3")
        set(GLFW_USE_WAYLAND ON CACHE BOOL "" FORCE) # Yocto targets use Wayland
    endif()
    FetchContent_MakeAvailable(glfw)
    # On target Wayland systems, avoid a wl_cursor_theme_get_cursor(NULL) crash when no cursor theme is installed.
    if(NXVIEW_GL_BACKEND STREQUAL "gles3")
        execute_process(COMMAND sed -i
            "s|#define wl_cursor_theme_get_cursor _glfw.wl.cursor.theme_get_cursor|#define wl_cursor_theme_get_cursor(t, n) ((t) ? _glfw.wl.cursor.theme_get_cursor((t), (n)) : NULL)|g"
            ${glfw_SOURCE_DIR}/src/wl_platform.h)
    endif()
endif()

# Stable ImGui branch, not the docking branch.
FetchContent_Declare(imgui GIT_REPOSITORY https://github.com/ocornut/imgui.git GIT_TAG v1.91.8)
FetchContent_MakeAvailable(imgui)
# On target Wayland systems, glfwCreateStandardCursor can crash without a cursor theme,
# so replace it with NULL.
if(NXVIEW_GL_BACKEND STREQUAL "gles3")
    execute_process(COMMAND sed -i
        "s/glfwCreateStandardCursor([^)]*)/(GLFWcursor*)0/g"
        ${imgui_SOURCE_DIR}/backends/imgui_impl_glfw.cpp)
endif()
set(IMGUI_DIR ${imgui_SOURCE_DIR})
set(IMGUI_SOURCES
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl3.cpp)

set(IMAGEVIEWER_SOURCES src/image_viewer.cpp src/disparity_chain.cpp src/file_browser.cpp src/validation_view.cpp
    ${IMGUI_SOURCES})
if(CNDCAM_WITH_CUDA AND NOT NXVIEW_GL_BACKEND STREQUAL "gles3")
    list(APPEND IMAGEVIEWER_SOURCES src/cuda_gl_texture.cu src/cuda_depth_filters.cu
                                    src/cuda_point_cloud.cu)
endif()
add_library(imageviewer SHARED ${IMAGEVIEWER_SOURCES})
add_library(cndcam::imageviewer ALIAS imageviewer)
set_target_properties(imageviewer PROPERTIES EXPORT_NAME imageviewer OUTPUT_NAME cndcam_imageviewer)

target_compile_features(imageviewer PUBLIC cxx_std_17)
target_include_directories(imageviewer
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    PRIVATE
        ${IMGUI_DIR} ${IMGUI_DIR}/backends ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(imageviewer PUBLIC cndcam::core PRIVATE ${OpenCV_LIBS} glfw cndcam::depthfilter)
if(CNDCAM_WITH_CUDA)
    target_link_libraries(imageviewer PRIVATE CUDA::cudart)
    set_target_properties(imageviewer PROPERTIES CUDA_STANDARD 17)
endif()
target_compile_definitions(imageviewer PRIVATE
    $<$<PLATFORM_ID:Windows>:CNDCAM_BUILD_SHARED;GL_CLAMP_TO_EDGE=0x812F>
    $<$<BOOL:${CNDCAM_WITH_CUDA}>:CNDCAM_HAS_CUDA=1>)
if(CNDCAM_WITH_CUDA AND NOT NXVIEW_GL_BACKEND STREQUAL "gles3")
    target_compile_definitions(imageviewer PRIVATE CNDCAM_IMAGEVIEWER_CUDA_GL=1)
endif()
# The Calibration view: recalibrating a stream a StereoPipeline in the same
# process rectifies, found through cndcam_rectify, and storing the result in a
# GMSL module's EEPROM through cndcam_calibstore. Without rectify there is no
# such view; without calibstore it stores to files only.
if(TARGET cndcam::rectify)
    target_sources(imageviewer PRIVATE src/calibration_view.cpp)
    target_link_libraries(imageviewer PRIVATE cndcam::rectify)
    target_compile_definitions(imageviewer PRIVATE CNDCAM_IMAGEVIEWER_CALIBRATION=1)
    if(TARGET cndcam::calibstore)
        target_link_libraries(imageviewer PRIVATE cndcam::calibstore)
        target_compile_definitions(imageviewer PRIVATE CNDCAM_IMAGEVIEWER_EEPROM=1)
    endif()
endif()

if(NXVIEW_GL_BACKEND STREQUAL "gles3")
    find_package(PkgConfig REQUIRED)
    pkg_check_modules(GLESV2 REQUIRED glesv2 egl)
    target_compile_definitions(imageviewer PRIVATE NXVIEW_GLES IMGUI_IMPL_OPENGL_ES3 GLFW_INCLUDE_NONE)
    target_include_directories(imageviewer PRIVATE ${GLESV2_INCLUDE_DIRS})
    target_link_libraries(imageviewer PRIVATE ${GLESV2_LIBRARIES})
else()
    find_package(OpenGL REQUIRED)
    target_link_libraries(imageviewer PRIVATE OpenGL::GL)
endif()

install(TARGETS imageviewer EXPORT cndcam_imageviewerTargets
    ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(EXPORT cndcam_imageviewerTargets
    FILE cndcam_imageviewerTargets.cmake NAMESPACE cndcam:: DESTINATION lib/cmake/cndcam_imageviewer)

include(CMakePackageConfigHelpers)
configure_package_config_file(
    ${CMAKE_CURRENT_SOURCE_DIR}/cmake/cndcam_imageviewerConfig.cmake.in
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_imageviewerConfig.cmake
    INSTALL_DESTINATION lib/cmake/cndcam_imageviewer)
write_basic_package_version_file(
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_imageviewerConfigVersion.cmake
    VERSION 0.1.0 COMPATIBILITY SameMajorVersion)
install(FILES
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_imageviewerConfig.cmake
    ${CMAKE_CURRENT_BINARY_DIR}/cndcam_imageviewerConfigVersion.cmake
    DESTINATION lib/cmake/cndcam_imageviewer)
