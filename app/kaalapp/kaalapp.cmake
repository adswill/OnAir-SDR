# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors

# onair-kaal: the lean build. Only the KAAL core, the audio input and output, the network sink to SimTX, ImGui and the platform layer: not the whole
# OnAir app and none of the 400 modes. Included by the main CMakeLists.txt (option ONAIR_KAAL_APP) and by app/kaalapp/CMakeLists.txt (a build of just this program:
#   cmake -S app/kaalapp -B build-kaal -G Ninja && cmake --build build-kaal -j3 ).
# Expects ONAIR_ROOT; defines the targets kaal_lean (library), onair-kaal (program) and the kaalapp tests.

set(KL ${ONAIR_ROOT})
file(GLOB KL_KAAL_SRC CONFIGURE_DEPENDS ${KL}/core/src/kaal/*.cpp)
file(GLOB KL_KAALM_SRC CONFIGURE_DEPENDS ${KL}/core/src/kaalm/*.cpp)
file(GLOB KL_KAALVOICE_SRC CONFIGURE_DEPENDS ${KL}/core/src/kaalvoice/*.cpp)
set(KL_CORE_SRC
  ${KL}/core/src/common/diag.cpp ${KL}/core/src/common/inflate.cpp ${KL}/core/src/dsp/resampler.cpp ${KL}/core/src/dsp/dsp_compat.cpp
  ${KL}/core/src/tx/tx_netsink.cpp ${KL}/core/src/tx/tx_iqstream.cpp
  ${KL}/core/src/net/netgate.cpp
  ${KL}/core/src/audio/audioout.cpp ${KL}/core/src/audio/audioin.cpp ${KL}/core/src/audio/clip_ring.cpp ${KL}/core/src/audio/audio_mirror.cpp
  ${KL}/core/src/audio/audio_rec.cpp ${KL}/core/src/audio/bitstream_out.cpp ${KL}/core/src/audio/audio_cleanup.cpp ${KL}/core/src/audio/audio_control.cpp
  ${KL}/core/src/audio/voice_inversion.cpp ${KL}/core/src/codec/codec_paths.cpp ${KL}/core/src/transcribe/audio_tap.cpp ${KL}/core/src/tones/tones_proto.cpp ${KL}/core/src/audio/neural_nr.cpp
  ${KL}/app/kaalapp/lean_stubs.cpp ${KL}/app/kaalapp/lean_source.cpp ${KL}/core/src/source/source_rtltcp.cpp)
if(APPLE)
  list(APPEND KL_CORE_SRC ${KL}/core/src/tx/tx_activity_apple.mm)
  set_source_files_properties(${KL}/core/src/tx/tx_activity_apple.mm PROPERTIES COMPILE_OPTIONS -fobjc-arc)
  list(APPEND KL_CORE_SRC ${KL}/core/src/audio/audioout_coreaudio.mm ${KL}/core/src/audio/audioin_coreaudio.mm ${KL}/core/src/audio/bitstream_out_coreaudio.mm)
else()
  list(APPEND KL_CORE_SRC ${KL}/core/src/tx/tx_activity_other.cpp ${KL}/core/src/audio/audioout_native.cpp ${KL}/core/src/audio/audioout_miniaudio.cpp ${KL}/core/src/audio/audioin_miniaudio.cpp)
endif()
add_library(kaal_lean STATIC ${KL_KAAL_SRC} ${KL_KAALVOICE_SRC} ${KL_KAALM_SRC} ${KL}/app/kaalapp/kaalm_rx.cpp ${KL}/app/kaalapp/auto_rx.cpp ${KL}/app/kaalapp/kaalm_tx.cpp ${KL}/app/kaalapp/kaalm_tx_settings.cpp ${KL_CORE_SRC} ${KL}/app/kaalapp/settings.cpp ${KL}/app/kaalapp/stations_logic.cpp ${KL}/app/kaalapp/shared_audio.cpp ${KL}/app/kaalapp/playlist.cpp ${KL}/app/kaalapp/playlist_source.cpp ${KL}/app/kaalapp/live_audio_source.cpp)
target_sources(kaal_lean PRIVATE ${KL}/app/kaalapp/width_detect.cpp ${KL}/app/kaalapp/overview.cpp ${KL}/app/kaalapp/picture_prep.cpp ${KL}/app/kaalapp/picture_settings.cpp)
target_include_directories(kaal_lean PUBLIC ${KL}/core/include ${KL}/core/src ${KL}/app/kaalapp)
target_include_directories(kaal_lean PRIVATE ${KL}/third_party/miniaudio ${KL}/third_party/stb)
if(APPLE)
  target_link_libraries(kaal_lean PUBLIC "-framework AudioToolbox" "-framework CoreAudio" "-framework AVFoundation" "-framework Foundation")
endif()
set_source_files_properties(${KL_KAALVOICE_SRC} ${KL_KAALM_SRC} PROPERTIES COMPILE_OPTIONS "-ffp-contract=off")   # deterministic float, as in dect2core
if(APPLE)
  target_link_libraries(kaal_lean PUBLIC "-framework Accelerate" "-framework CoreFoundation")
endif()
find_package(PkgConfig REQUIRED)
pkg_check_modules(KL_FFMPEG REQUIRED IMPORTED_TARGET libavformat libavcodec libavutil libswresample)   # AudioIn decodes WAV / MP3 files with it, as in the main app
target_link_libraries(kaal_lean PUBLIC PkgConfig::KL_FFMPEG)
find_package(Threads REQUIRED)
target_link_libraries(kaal_lean PUBLIC Threads::Threads)
if(WIN32)   # sockets (SimTX link, rtl_tcp), the sound back end, the settings folder; as in the main app
  target_link_libraries(kaal_lean PUBLIC ws2_32 iphlpapi shell32 crypt32 winhttp advapi32 winmm ole32 oleaut32 bcrypt)
  target_compile_definitions(kaal_lean PUBLIC _USE_MATH_DEFINES NOMINMAX)
  if(MINGW)
    target_link_options(kaal_lean PUBLIC -static-libgcc -static-libstdc++)   # fewer DLLs to ship
  endif()
endif()

# the pure-logic tests: no GUI, no sound, no network
foreach(t settings link rtl view playlist picture kaalm_tx stations_ui kaalm_rx live locktime rxchannel autorx_wide async snapshot overview rowsweep rxchain txstall slowlink rxfreeze widthswitch offsets)
  add_executable(test_kaalapp_${t} ${KL}/tests/kaalapp/test_kaalapp_${t}.cpp)
  if(t STREQUAL "view")
    target_sources(test_kaalapp_view PRIVATE ${KL}/app/kaalapp/rx_view_logic.cpp)
  endif()
  target_link_libraries(test_kaalapp_${t} PRIVATE kaal_lean)
  add_test(NAME kaalapp_${t} COMMAND test_kaalapp_${t})
endforeach()
# the noise reducer of the audio input chain (RNNoise, BSD-3, credited in THIRD_PARTY.md)
add_library(kaal_rnnoise STATIC ${KL}/third_party/rnnoise/src/denoise.c ${KL}/third_party/rnnoise/src/rnn.c ${KL}/third_party/rnnoise/src/rnn_data.c
  ${KL}/third_party/rnnoise/src/pitch.c ${KL}/third_party/rnnoise/src/kiss_fft.c ${KL}/third_party/rnnoise/src/celt_lpc.c)
target_include_directories(kaal_rnnoise PUBLIC ${KL}/third_party/rnnoise/include PRIVATE ${KL}/third_party/rnnoise/src)
set_target_properties(kaal_rnnoise PROPERTIES POSITION_INDEPENDENT_CODE ON C_STANDARD 99)
target_compile_options(kaal_rnnoise PRIVATE -w -fno-fast-math)
target_link_libraries(kaal_lean PUBLIC kaal_rnnoise)

# the program: ImGui + the main app's graphics back end (app/gfx) + GLFW
if(NOT ONAIR_KAAL_NO_GUI)
  pkg_check_modules(KL_GLFW REQUIRED IMPORTED_TARGET glfw3)
  set(KL_IMGUI_SRC ${KL}/third_party/imgui/imgui.cpp ${KL}/third_party/imgui/imgui_draw.cpp ${KL}/third_party/imgui/imgui_tables.cpp
    ${KL}/third_party/imgui/imgui_widgets.cpp ${KL}/third_party/imgui/backends/imgui_impl_glfw.cpp)
  set(KL_GFX_SRC ${KL}/app/gfx/gfx_png.cpp)
  if(APPLE)
    list(APPEND KL_IMGUI_SRC ${KL}/third_party/imgui/backends/imgui_impl_metal.mm)
    list(APPEND KL_GFX_SRC ${KL}/app/gfx/gfx_metal.mm)
  else()
    list(APPEND KL_IMGUI_SRC ${KL}/third_party/imgui/backends/imgui_impl_opengl3.cpp)
    list(APPEND KL_GFX_SRC ${KL}/app/gfx/gfx_gl.cpp)
  endif()
  add_library(kaal_imgui STATIC ${KL_IMGUI_SRC})
  target_include_directories(kaal_imgui PUBLIC ${KL}/third_party/imgui ${KL}/third_party/imgui/backends)
  target_link_libraries(kaal_imgui PUBLIC PkgConfig::KL_GLFW)
  if(APPLE)
    target_link_libraries(kaal_imgui PUBLIC "-framework Cocoa" "-framework IOKit" "-framework CoreVideo" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
    target_compile_options(kaal_imgui PRIVATE -fobjc-arc)
  elseif(WIN32)
    target_link_libraries(kaal_imgui PUBLIC opengl32 gdi32 imm32)
    target_compile_definitions(kaal_imgui PUBLIC _USE_MATH_DEFINES NOMINMAX)
  elseif(WIN32)
    target_link_libraries(kaal_imgui PUBLIC opengl32 gdi32 imm32)
    target_compile_definitions(kaal_imgui PUBLIC _USE_MATH_DEFINES NOMINMAX)
  else()
    target_link_libraries(kaal_imgui PUBLIC ${CMAKE_DL_LIBS})
  endif()
  add_executable(onair-kaal ${KL}/app/kaalapp/main.cpp ${KL}/app/kaalapp/ui.cpp ${KL}/app/kaalapp/tx_runner.cpp ${KL}/app/kaalapp/slot_ui.cpp ${KL}/app/kaalapp/kaalm_tx_ui.cpp ${KL}/app/kaalapp/live_audio_ui.cpp ${KL}/app/kaalapp/rx_panel.cpp ${KL}/app/kaalapp/kaalm_rx_ui.cpp ${KL}/app/kaalapp/guide_ui.cpp ${KL}/app/kaalapp/overview_ui.cpp ${KL}/app/kaalapp/stations_ui.cpp ${KL}/app/kaalapp/rx_view.cpp ${KL}/app/kaalapp/rx_view_logic.cpp ${KL}/app/kaalapp/kaal_style.cpp ${KL_GFX_SRC})
  if(APPLE)
    target_sources(onair-kaal PRIVATE ${KL}/app/kaalapp/file_dialog_mac.mm)
  else()
    target_sources(onair-kaal PRIVATE ${KL}/app/kaalapp/file_dialog_stub.cpp)
  endif()
  target_sources(onair-kaal PRIVATE ${KL}/app/kaalapp/picture_ui.cpp)
  if(APPLE)
    target_sources(onair-kaal PRIVATE ${KL}/app/kaalapp/file_dialog_images_mac.mm)
  else()
    target_sources(onair-kaal PRIVATE ${KL}/app/kaalapp/file_dialog_images_stub.cpp)
  endif()
  target_include_directories(onair-kaal PRIVATE ${KL}/app ${KL}/app/kaalapp ${KL}/third_party/stb)
  target_link_libraries(onair-kaal PRIVATE kaal_lean kaal_imgui)
  if(APPLE)
    set_source_files_properties(${KL}/app/gfx/gfx_metal.mm PROPERTIES COMPILE_OPTIONS -fobjc-arc)
  endif()
  # draws every tab headless for a few frames and fails on a duplicate Dear ImGui ID (its own ImGui copy, built with the conflict tracking on)
  add_executable(test_kaalapp_ui_ids ${KL}/tests/kaalapp/test_kaalapp_ui_ids.cpp ${KL_IMGUI_SRC} ${KL_GFX_SRC}
    ${KL}/app/kaalapp/ui.cpp ${KL}/app/kaalapp/tx_runner.cpp ${KL}/app/kaalapp/slot_ui.cpp ${KL}/app/kaalapp/kaalm_tx_ui.cpp ${KL}/app/kaalapp/live_audio_ui.cpp ${KL}/app/kaalapp/rx_panel.cpp
    ${KL}/app/kaalapp/stations_ui.cpp ${KL}/app/kaalapp/kaalm_rx_ui.cpp ${KL}/app/kaalapp/guide_ui.cpp ${KL}/app/kaalapp/overview_ui.cpp ${KL}/app/kaalapp/rx_view.cpp ${KL}/app/kaalapp/rx_view_logic.cpp ${KL}/app/kaalapp/picture_ui.cpp
    ${KL}/app/kaalapp/kaal_style.cpp ${KL}/app/kaalapp/file_dialog_stub.cpp ${KL}/app/kaalapp/file_dialog_images_stub.cpp)
  target_compile_definitions(test_kaalapp_ui_ids PRIVATE IMGUI_DEBUG_HIGHLIGHT_ALL_ID_CONFLICTS)
  target_include_directories(test_kaalapp_ui_ids PRIVATE ${KL}/third_party/stb ${KL}/app ${KL}/app/kaalapp ${KL}/third_party/imgui ${KL}/third_party/imgui/backends)
  target_link_libraries(test_kaalapp_ui_ids PRIVATE kaal_lean PkgConfig::KL_GLFW)
  if(APPLE)
    target_link_libraries(test_kaalapp_ui_ids PRIVATE "-framework Cocoa" "-framework IOKit" "-framework CoreVideo" "-framework QuartzCore" "-framework Metal" "-framework MetalKit")
    target_compile_options(test_kaalapp_ui_ids PRIVATE -fobjc-arc)
  endif()
  add_test(NAME kaalapp_ui_ids COMMAND test_kaalapp_ui_ids)
endif()
# developer tool: a fake rtl_tcp server with several synthetic KAAL stations (tests/kaalapp/kaal_fake_rtl.cpp)
add_executable(kaal_fake_rtl ${KL}/tests/kaalapp/kaal_fake_rtl.cpp)
target_link_libraries(kaal_fake_rtl PRIVATE kaal_lean)

# developer tool: a fake rtl_tcp server that plays one KAAL-M rate-list row the way a tuner delivers it (tests/kaalapp/kaalm_fake_rtl.cpp)
add_executable(kaalm_fake_rtl ${KL}/tests/kaalapp/kaalm_fake_rtl.cpp)
target_link_libraries(kaalm_fake_rtl PRIVATE kaal_lean)

# developer tool: lock latency and real-time factor of the receive chain per rate-list row (tests/kaalapp/kaalm_rx_bench.cpp)
add_executable(kaalm_rx_bench ${KL}/tests/kaalapp/kaalm_rx_bench.cpp)
target_link_libraries(kaalm_rx_bench PRIVATE kaal_lean)

# developer tool: how heavy the receive path is while decoding (tests/kaalapp/kaal_perf_bench.cpp)
add_executable(kaal_perf_bench ${KL}/tests/kaalapp/kaal_perf_bench.cpp)
target_link_libraries(kaal_perf_bench PRIVATE kaal_lean)

# developer tool: how fast the transmit side makes its signal (tests/kaalapp/kaal_tx_bench.cpp)
add_executable(kaal_tx_bench ${KL}/tests/kaalapp/kaal_tx_bench.cpp)
target_link_libraries(kaal_tx_bench PRIVATE kaal_lean)

# developer tool: the transmit controller against a loopback stand-in for SimTX: starvation, arrival gaps, envelope dips (tests/kaalapp/kaal_tx_soak.cpp)
add_executable(kaal_tx_soak ${KL}/tests/kaalapp/kaal_tx_soak.cpp)
target_link_libraries(kaal_tx_soak PRIVATE kaal_lean)
