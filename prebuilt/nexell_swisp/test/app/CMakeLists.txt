# swisp_conform - conformance test app for an installed libnexell-swisp.
# Links only the installed public package (find_package(nexell_swisp 0.10)).
# 0.10 is not ABI compatible with 0.9 (SONAME .so.0.10): a 0.9.x install is not accepted.
#
#   cmake -S app -B build -DCMAKE_BUILD_TYPE=Release
#   cmake --build build -j
#
# A swisp installed under another prefix: -DCMAKE_PREFIX_PATH=<prefix>.
#
# In the lib_swisp tree (tests/CMakeLists.txt adds this directory) the app
# links the library being built (nexell::swisp) instead, and is not installed.
cmake_minimum_required(VERSION 3.16)
project(swisp_conform VERSION 1.0.0 LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(NOT TARGET nexell::swisp)
  find_package(nexell_swisp 0.10 REQUIRED)
  message(STATUS "nexell_swisp ${nexell_swisp_VERSION}: ${nexell_swisp_DIR}")
endif()

add_executable(swisp_conform src/main.cpp)
target_compile_features(swisp_conform PRIVATE cxx_std_17)
target_compile_options(swisp_conform PRIVATE -Wall -Wextra)
target_link_libraries(swisp_conform PRIVATE nexell::swisp)
# GCC < 9 needs the filesystem library separately.
if(CMAKE_CXX_COMPILER_ID STREQUAL "GNU" AND CMAKE_CXX_COMPILER_VERSION VERSION_LESS 9)
  target_link_libraries(swisp_conform PRIVATE stdc++fs)
endif()

if(CMAKE_SOURCE_DIR STREQUAL CMAKE_CURRENT_SOURCE_DIR)
  install(TARGETS swisp_conform RUNTIME DESTINATION bin)
endif()
