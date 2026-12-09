# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Standalone build of the KAAL-M PHY blocks and their tests (a clean build takes a few seconds):
#   cmake -S kaalm -B build-kaalm -DCMAKE_BUILD_TYPE=Release && cmake --build build-kaalm -j3 && ctest --test-dir build-kaalm
# The main build includes it with -DONAIR_KAALM_PHY=ON.
cmake_minimum_required(VERSION 3.16)
if(NOT PROJECT_NAME)
  project(kaalm_phy CXX)
  enable_testing()
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()
endif()
set(CMAKE_CXX_STANDARD 17)
set(_kroot "${CMAKE_CURRENT_LIST_DIR}/..")
file(GLOB _kaalm_src ${_kroot}/core/src/kaalm/*.cpp)
add_library(kaalm_phy STATIC ${_kaalm_src})
target_include_directories(kaalm_phy PUBLIC ${_kroot}/core/include)
file(GLOB _kaalm_tests ${_kroot}/tests/kaalm/test_kaalm_*.cpp)
foreach(src ${_kaalm_tests})
  get_filename_component(stem ${src} NAME_WE)
  string(REGEX REPLACE "^test_" "" t ${stem})
  add_executable(${stem} ${src})
  target_link_libraries(${stem} PRIVATE kaalm_phy)
  add_test(NAME ${t} COMMAND ${stem})
endforeach()
add_executable(kaalm_gen_cli ${_kroot}/tools/kaalm_gen_cli.cpp)
target_link_libraries(kaalm_gen_cli PRIVATE kaalm_phy)
add_executable(kaalm_listen_cli ${_kroot}/tools/kaalm_listen_cli.cpp)
target_link_libraries(kaalm_listen_cli PRIVATE kaalm_phy)
add_test(NAME kaalm_listen COMMAND kaalm_listen_cli --selftest)
