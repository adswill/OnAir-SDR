# SPDX-License-Identifier: GPL-3.0-or-later
# The test extension module: -DONAIR_EXT_DIR=tests/ext/module (docs/EXTENSIONS.md). It only counts the calls it gets.
foreach(_t dect2 onair-server)
  if(TARGET ${_t})
    target_sources(${_t} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/module.cpp)
    target_include_directories(${_t} PRIVATE ${ONAIR_ROOT})
  endif()
endforeach()
