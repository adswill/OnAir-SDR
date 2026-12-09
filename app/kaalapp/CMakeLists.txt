# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# A build of onair-kaal alone (fast): cmake -S app/kaalapp -B build-kaal -G Ninja && cmake --build build-kaal -j3
cmake_minimum_required(VERSION 3.20)
if(APPLE)
  project(onair-kaal VERSION 5.2 LANGUAGES C CXX OBJCXX)
  set(CMAKE_OBJCXX_STANDARD 20)
else()
  project(onair-kaal VERSION 5.2 LANGUAGES C CXX)
endif()
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
get_filename_component(ONAIR_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../.. ABSOLUTE)
enable_testing()
include(${CMAKE_CURRENT_SOURCE_DIR}/kaalapp.cmake)
