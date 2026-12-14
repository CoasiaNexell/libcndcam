# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
cmake_minimum_required(VERSION 3.11)
project(cndcam_tests LANGUAGES CXX)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# In a superbuild, the target already exists.
# In a standalone build, look for an installed package.
if(NOT TARGET cndcam::core)
    find_package(cndcam_core REQUIRED)
endif()
if(NOT TARGET cndcam::rectify)
    find_package(cndcam_rectify REQUIRED)
endif()
if(NOT TARGET cndcam::depthcam)
    find_package(cndcam_depthcam REQUIRED)
endif()
if(NOT TARGET cndcam::calcdepth)
    find_package(cndcam_calcdepth REQUIRED)
endif()
if(NOT TARGET cndcam::depthfilter)
    find_package(cndcam_depthfilter REQUIRED)
endif()
find_package(OpenCV REQUIRED COMPONENTS core imgcodecs imgproc calib3d)

enable_testing()
find_package(Threads REQUIRED)

# Lightweight tests with no external dependency such as gtest (check.hpp).
# The tests build into three executables, and ctest runs each case on its own
# as `<exe> <case>`, so every case still passes or fails by name:
#   cndcam_api_tests       the public headers only, as an SDK user sees them
#   cndcam_internal_tests  internal headers and sources the public API cannot reach
#   cndcam_gpu_tests       CUDA builds only, label `gpu`; a case without a GPU skips (77)
function(cndcam_add_test_cases exe)
    foreach(_case IN LISTS ARGN)
        add_test(NAME ${_case} COMMAND ${exe} ${_case})
    endforeach()
endfunction()

# --- external ----------------------------------------------------------------
set(_external_cases
    public_api_basics
    error_paths
    depth_metrics
    disparity_filter
    rectify
    rectify_conformance
    rectify_correction
    stereo_pipeline
    calib_format
    device_calibration
    product_profile
    dll_interface)
set(_external_libs
    cndcam::core cndcam::depthcam cndcam::calcdepth cndcam::rectify cndcam::depthfilter
    Threads::Threads ${OpenCV_LIBS})
# Module calibration storage: the GMSL EEPROM end to end on a bench file, and
# the eSP876 flash declining cleanly with no module.
if(TARGET cndcam::calibstore)
    list(APPEND _external_cases calib_store)
    list(APPEND _external_libs cndcam::calibstore)
endif()
if(TARGET cndcam::depthcam_c)
    list(APPEND _external_cases c_api_errors)
    list(APPEND _external_libs cndcam::depthcam_c)
endif()
set(_external_sources test_main.cpp)
foreach(_case IN LISTS _external_cases)
    list(APPEND _external_sources test_${_case}.cpp)
endforeach()
add_executable(cndcam_api_tests ${_external_sources})
target_link_libraries(cndcam_api_tests PRIVATE ${_external_libs})
target_include_directories(cndcam_api_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# Every library is a DLL on Windows: import it the way an SDK user does.
target_compile_definitions(cndcam_api_tests PRIVATE
    CNDCAM_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/data"
    $<$<PLATFORM_ID:Windows>:CNDCAM_USE_SHARED>)
if(COMMAND cndcam_copy_runtime_dlls)
    cndcam_copy_runtime_dlls(cndcam_api_tests)
endif()
cndcam_add_test_cases(cndcam_api_tests ${_external_cases})

# --- internal ----------------------------------------------------------------
# eSP876 depth payload decode (header-only), NSDNet input packing and the CUDA
# SGBM size limit (header-only under cndcam_calcdepth/src) and the portable CRT
# helpers: no hardware, no engine, no CUDA. esp876_restore is the register
# restore rule (header-only) against a simulated register file. depth_display_range is the
# viewer's header-only depth colour range (apps/common/view_helpers.hpp).
set(_internal_cases esp876_depth esp876_thermal_comp esp876_restore nsdnet_input_pack sgbm_cuda_limits portable_crt
    depth_display_range)
set(_internal_extra_sources "")
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # The string table and the calibration file writes, against a simulated
    # module. The flash engine is compiled in as is; test_esp876_write.cpp brings
    # an invented layout in place of the private one (and of the stub).
    list(APPEND _internal_cases esp876_strings esp876_write)
    list(APPEND _internal_extra_sources
        ${CMAKE_CURRENT_SOURCE_DIR}/../cndcam_depthcam/src/backends/esp876/esp876_flash.cpp)
endif()
if(WIN32)
    # Decode synthetic USB descriptors without a camera or private layout.
    list(APPEND _internal_cases esp876_descriptor)
endif()
set(_internal_sources test_main.cpp ${_internal_extra_sources})
foreach(_case IN LISTS _internal_cases)
    list(APPEND _internal_sources test_${_case}.cpp)
endforeach()
add_executable(cndcam_internal_tests ${_internal_sources})
target_link_libraries(cndcam_internal_tests PRIVATE cndcam::core ${OpenCV_LIBS})
target_include_directories(cndcam_internal_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
# Both libraries have a src/frame_internal.hpp, so each source sees only its own.
set_property(SOURCE test_depth_display_range.cpp APPEND PROPERTY INCLUDE_DIRECTORIES
    ${CMAKE_CURRENT_SOURCE_DIR}/../../apps)
set_property(SOURCE test_nsdnet_input_pack.cpp test_sgbm_cuda_limits.cpp APPEND PROPERTY INCLUDE_DIRECTORIES
    ${CMAKE_CURRENT_SOURCE_DIR}/../cndcam_calcdepth/src)
foreach(_src test_esp876_depth.cpp test_esp876_thermal_comp.cpp test_esp876_restore.cpp test_esp876_strings.cpp test_esp876_write.cpp
             test_esp876_descriptor.cpp ${_internal_extra_sources})
    set_property(SOURCE ${_src} APPEND PROPERTY INCLUDE_DIRECTORIES
        ${CMAKE_CURRENT_SOURCE_DIR}/../cndcam_depthcam/src)
endforeach()
set_property(SOURCE test_esp876_thermal_comp.cpp APPEND PROPERTY INCLUDE_DIRECTORIES
    ${CMAKE_CURRENT_SOURCE_DIR}/../cndcam_depthcam/include)
if(COMMAND cndcam_copy_runtime_dlls)
    cndcam_copy_runtime_dlls(cndcam_internal_tests)
endif()
cndcam_add_test_cases(cndcam_internal_tests ${_internal_cases})

# --- gpu ---------------------------------------------------------------------
if(CNDCAM_WITH_CUDA)
    set(_gpu_cases disparity_filter_cuda cuda_rectify_lease)
    set(_gpu_sources test_main.cpp)
    foreach(_case IN LISTS _gpu_cases)
        list(APPEND _gpu_sources test_${_case}.cpp)
    endforeach()
    add_executable(cndcam_gpu_tests ${_gpu_sources})
    target_link_libraries(cndcam_gpu_tests PRIVATE cndcam::depthfilter cndcam::rectify ${OpenCV_LIBS})
    target_include_directories(cndcam_gpu_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(COMMAND cndcam_copy_runtime_dlls)
        cndcam_copy_runtime_dlls(cndcam_gpu_tests)
    endif()
    cndcam_add_test_cases(cndcam_gpu_tests ${_gpu_cases})
    set_tests_properties(${_gpu_cases} PROPERTIES LABELS gpu SKIP_RETURN_CODE 77)
endif()
