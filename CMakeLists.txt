# SPDX-License-Identifier: GPL-3.0
# Copyright (C) 2026 changchuanyong
cmake_minimum_required(VERSION 3.12)

file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/debian/changelog" _changelog_first_line LIMIT_COUNT 1)
string(REGEX MATCH "\\(([0-9]+\\.[0-9]+\\.[0-9]+)" _ "${_changelog_first_line}")
set(ROBOPARTY_RP_HEAD_VERSION "${CMAKE_MATCH_1}")

project(roboparty_head VERSION ${ROBOPARTY_RP_HEAD_VERSION})

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")
if(NOT CMAKE_CROSSCOMPILING)
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -march=native")
endif()
find_program(CCACHE_PROGRAM ccache)
if(CCACHE_PROGRAM)
  set(CMAKE_CXX_COMPILER_LAUNCHER "${CCACHE_PROGRAM}")
endif()

set(THREADS_PREFER_PTHREAD_FLAG ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_BUILD_TYPE Release)

find_package(roboparty_motors REQUIRED)
find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
find_package(pybind11 REQUIRED)

add_library(head STATIC
  src/head_controller.cpp
)

target_include_directories(head
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(head PUBLIC roboparty_motors::motors)

install(DIRECTORY include/ DESTINATION include)

install(TARGETS head
  EXPORT roboparty_head-targets
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
  INCLUDES DESTINATION include
)

include(CMakePackageConfigHelpers)

configure_package_config_file(
  cmake/roboparty_headConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/roboparty_headConfig.cmake"
  INSTALL_DESTINATION lib/cmake/roboparty_head
)

write_basic_package_version_file(
  "${CMAKE_CURRENT_BINARY_DIR}/roboparty_headConfigVersion.cmake"
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion
)

install(EXPORT roboparty_head-targets
  FILE roboparty_headTargets.cmake
  NAMESPACE roboparty_head::
  DESTINATION lib/cmake/roboparty_head
)

install(FILES
  "${CMAKE_CURRENT_BINARY_DIR}/roboparty_headConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/roboparty_headConfigVersion.cmake"
  DESTINATION lib/cmake/roboparty_head
)

pybind11_add_module(head_motor_py
  src/pybind_module.cpp
)

target_link_libraries(head_motor_py PUBLIC head)

set(PYTHON_INSTALL_DIR "lib/python${Python3_VERSION_MAJOR}.${Python3_VERSION_MINOR}/site-packages")

install(TARGETS head_motor_py
  LIBRARY DESTINATION ${PYTHON_INSTALL_DIR}
  ARCHIVE DESTINATION ${PYTHON_INSTALL_DIR}
  RUNTIME DESTINATION ${PYTHON_INSTALL_DIR}
)

# Pure-Python controller built on the existing motors_py module (no C++ build).
install(DIRECTORY python/roboparty_head
  DESTINATION lib/python3/dist-packages
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
)

install(PROGRAMS
  python/roboparty-head
  python/head-enable
  python/head-disable
  DESTINATION bin
)

