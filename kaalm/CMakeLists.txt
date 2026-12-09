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
<<<<<<< HEAD
add_library(kaalm_phy STATIC ${_kroot}/core/src/kaalm/ofdm.cpp ${_kroot}/core/src/kaalm/ldpc_long.cpp ${_kroot}/core/src/kaalm/ofdm_stream.cpp)
target_include_directories(kaalm_phy PUBLIC ${_kroot}/core/include)
foreach(t kaalm_phy_basic kaalm_chain kaalm_stream kaalm_aided)
=======
file(GLOB _kaalm_src ${_kroot}/core/src/kaalm/*.cpp)
add_library(kaalm_phy STATIC ${_kaalm_src})
target_include_directories(kaalm_phy PUBLIC ${_kroot}/core/include)
foreach(t kaalm_phy_basic kaalm_chain kaalm_gen_structure kaalm_gen_roundtrip kaalm_gen_speed)
>>>>>>> pub/kaalm-gen
  add_executable(test_${t} ${_kroot}/tests/kaalm/test_${t}.cpp)
  target_link_libraries(test_${t} PRIVATE kaalm_phy)
  add_test(NAME ${t} COMMAND test_${t})
endforeach()
add_executable(kaalm_gen_cli ${_kroot}/tools/kaalm_gen_cli.cpp)
target_link_libraries(kaalm_gen_cli PRIVATE kaalm_phy)
