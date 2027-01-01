cmake_minimum_required(VERSION 3.24)
project(ETS2SatNav LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

add_library(satnav_core STATIC src/route/route.cpp src/route/audio_wave.cpp src/route/cruise_pose.cpp src/route/anti_fatigue.cpp)
target_include_directories(satnav_core PUBLIC src)
if(MSVC)
    target_compile_options(satnav_core PRIVATE /utf-8)
endif()

enable_testing()
add_executable(satnav_tests tests/route_tests.cpp)
target_link_libraries(satnav_tests PRIVATE satnav_core)
add_test(NAME route_trace COMMAND satnav_tests)

add_executable(audio_wave_tests tests/audio_wave_tests.cpp)
target_link_libraries(audio_wave_tests PRIVATE satnav_core)
add_test(NAME audio_wave_tests COMMAND audio_wave_tests)

add_executable(anti_fatigue_tests tests/anti_fatigue_tests.cpp)
target_link_libraries(anti_fatigue_tests PRIVATE satnav_core)
add_test(NAME anti_fatigue_tests COMMAND anti_fatigue_tests)

option(SATNAV_BUILD_PLUGIN "Build the Windows game plugin" ON)
if(WIN32 AND SATNAV_BUILD_PLUGIN)
    set(RENDERER ${CMAKE_CURRENT_SOURCE_DIR}/third_party/BackingLanePrediction)
    set(MINHOOK ${RENDERER}/third_party/minhook)
    add_library(minhook STATIC
        ${MINHOOK}/src/buffer.c ${MINHOOK}/src/hook.c
        ${MINHOOK}/src/trampoline.c ${MINHOOK}/src/hde/hde64.c)
    target_include_directories(minhook PUBLIC ${MINHOOK}/include)

    add_executable(world_lines_tests tests/world_lines_tests.cpp src/plugin/world_lines.cpp
        ${RENDERER}/src/plugin/log.cpp)
    target_include_directories(world_lines_tests PRIVATE src ${RENDERER}/src ${MINHOOK}/include)
    target_compile_definitions(world_lines_tests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN)
    if(MSVC)
        target_compile_options(world_lines_tests PRIVATE /EHa /utf-8)
    endif()
    add_test(NAME world_lines COMMAND world_lines_tests)

    add_library(ets2_satnav SHARED
        src/plugin/plugin.cpp
        src/plugin/audio_capture.cpp
        ${RENDERER}/src/plugin/engine.cpp
        src/plugin/world_lines.cpp
        ${RENDERER}/src/plugin/log.cpp)
    target_include_directories(ets2_satnav PRIVATE
        ${RENDERER}/src ${RENDERER}/third_party/scs_sdk/include)
    target_link_libraries(ets2_satnav PRIVATE satnav_core minhook shell32 ole32 bcrypt user32 mmdevapi)
    target_compile_definitions(ets2_satnav PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
    if(MSVC)
        target_compile_options(ets2_satnav PRIVATE /EHa /utf-8)
        target_link_options(ets2_satnav PRIVATE "/DEF:${CMAKE_CURRENT_SOURCE_DIR}/src/plugin/exports.def")
    endif()
endif()

option(SATNAV_BUILD_HUD "Build aircraft-racing windscreen HUD module" ON)
add_executable(navigation_load_tests tests/navigation_load_tests.cpp src/plugin/navigation_load.cpp)
target_link_libraries(navigation_load_tests PRIVATE satnav_core)
if(MSVC)
    target_compile_options(navigation_load_tests PRIVATE /utf-8)
endif()
add_test(NAME navigation_load COMMAND navigation_load_tests)
set_tests_properties(navigation_load PROPERTIES TIMEOUT 15)
if(TARGET ets2_satnav)
    target_sources(ets2_satnav PRIVATE src/plugin/navigation_load.cpp)
endif()
if(TARGET ets2_satnav AND NOT SATNAV_BUILD_HUD)
    target_sources(ets2_satnav PRIVATE src/hud/hud_config.cpp src/hud/windscreen_math.cpp)
    if(MSVC)
        target_compile_options(ets2_satnav PRIVATE /utf-8)
    endif()
endif()
if(SATNAV_BUILD_HUD)
    add_library(hud_core STATIC
        src/hud/cab_frame_capture.cpp
        src/hud/hud_config.cpp
        src/hud/hud_model.cpp
        src/hud/minimap.cpp
        src/hud/windscreen_math.cpp)
    target_link_libraries(hud_core PUBLIC satnav_core)
    target_include_directories(hud_core PUBLIC src)
    target_link_libraries(navigation_load_tests PRIVATE hud_core)
    target_compile_definitions(navigation_load_tests PRIVATE SATNAV_ENABLE_HUD=1)

    add_executable(hud_tests tests/hud_tests.cpp)
    target_link_libraries(hud_tests PRIVATE hud_core)
    add_test(NAME hud_core_tests COMMAND hud_tests)

    if(WIN32)
        set(HUD_RENDERER_DEPS ${CMAKE_CURRENT_SOURCE_DIR}/third_party/BackingLanePrediction)
        set(HUD_MINHOOK ${HUD_RENDERER_DEPS}/third_party/minhook)
        if(NOT TARGET minhook)
            add_library(minhook STATIC
                ${HUD_MINHOOK}/src/buffer.c ${HUD_MINHOOK}/src/hook.c
                ${HUD_MINHOOK}/src/trampoline.c ${HUD_MINHOOK}/src/hde/hde64.c)
            target_include_directories(minhook PUBLIC ${HUD_MINHOOK}/include)
        endif()

        set(IMGUI_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party/imgui)
        add_library(imgui_hud STATIC
            ${IMGUI_DIR}/imgui.cpp
            ${IMGUI_DIR}/imgui_draw.cpp
            ${IMGUI_DIR}/imgui_tables.cpp
            ${IMGUI_DIR}/imgui_widgets.cpp
            ${IMGUI_DIR}/backends/imgui_impl_dx11.cpp)
        target_include_directories(imgui_hud PUBLIC ${IMGUI_DIR} ${IMGUI_DIR}/backends)
        target_link_libraries(imgui_hud PUBLIC d3d11)

        add_library(hud_dx11 STATIC
            src/hud/hud_painter.cpp
            src/hud/dx11_cab_capture.cpp
            src/hud/dx11_driving_line_renderer.cpp
            src/hud/dx11_minimap_renderer.cpp
            src/hud/dx11_windscreen_renderer.cpp
            src/hud/media_session.cpp
            src/hud/windscreen_hud.cpp
            src/hud/scs_telemetry_collector.cpp)
        target_include_directories(hud_dx11 PUBLIC
            src
            ${HUD_RENDERER_DEPS}/third_party/scs_sdk/include)
        target_link_libraries(hud_dx11 PUBLIC hud_core imgui_hud minhook d3d11 dxgi d3dcompiler user32 windowsapp windowscodecs)
        target_compile_definitions(hud_dx11 PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)

        add_executable(hud_preview tools/hud_preview/main.cpp)
        target_link_libraries(hud_preview PRIVATE hud_dx11)
        target_compile_definitions(hud_preview PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)

        add_executable(driving_line_preview tools/driving_line_preview/main.cpp)
        target_link_libraries(driving_line_preview PRIVATE hud_dx11)
        target_compile_definitions(driving_line_preview PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN
            SATNAV_PREVIEW_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/ets2_satnav.ini")

        add_executable(hud_dx11_tests tests/hud_dx11_tests.cpp)
        target_link_libraries(hud_dx11_tests PRIVATE hud_dx11)
        target_compile_definitions(hud_dx11_tests PRIVATE NOMINMAX WIN32_LEAN_AND_MEAN _CRT_SECURE_NO_WARNINGS)
        add_test(NAME hud_dx11_tests COMMAND hud_dx11_tests)

        if(TARGET ets2_satnav)
            target_link_libraries(ets2_satnav PRIVATE hud_dx11)
            target_compile_definitions(ets2_satnav PRIVATE SATNAV_ENABLE_HUD=1)
        endif()
        if(MSVC)
            target_compile_options(hud_core PRIVATE /utf-8)
            target_compile_options(hud_dx11 PRIVATE /utf-8)
            target_compile_options(hud_preview PRIVATE /utf-8)
            target_compile_options(driving_line_preview PRIVATE /utf-8)
            target_compile_options(hud_dx11_tests PRIVATE /utf-8)
        endif()
    endif()
endif()
