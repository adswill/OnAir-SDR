# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
#
# Standalone build of the KAAL-M PHY blocks and their tests (a clean build takes a few seconds):
#   cmake -S kaalm -B build-kaalm -DCMAKE_BUILD_TYPE=Release && cmake --build build-kaalm -j3 && ctest --test-dir build-kaalm
# The main build includes it with -DONAIR_KAALM_PHY=ON.
cmake_minimum_required(VERSION 3.16)
set(_kaalm_standalone OFF)
if(NOT PROJECT_NAME)
  set(_kaalm_standalone ON)
  project(kaalm_phy CXX)
  enable_testing()
  if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
  endif()
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 20)   # the voice codec headers use std::u8string
endif()
set(_kroot "${CMAKE_CURRENT_LIST_DIR}/..")
file(GLOB _kaalm_src ${_kroot}/core/src/kaalm/*.cpp)
if(_kaalm_standalone)   # the music codec links the KAAL voice codec (the main build gets it from dect2core)
  file(GLOB _kv_src ${_kroot}/core/src/kaalvoice/*.cpp)
  list(APPEND _kaalm_src ${_kv_src} ${_kroot}/core/src/kaal/kaal_codec.cpp ${_kroot}/core/src/kaal/kaal_codec3.cpp)
endif()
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
add_executable(kaalm_codec_cli ${_kroot}/tools/kaalm_codec_cli.cpp)
target_link_libraries(kaalm_codec_cli PRIVATE kaalm_phy)
