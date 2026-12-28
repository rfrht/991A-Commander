cmake_minimum_required(VERSION 3.20)
project(ft991a_sim C)

set(CMAKE_C_STANDARD 11)

option(HEADLESS_ONLY "Build headless CLI shack server without LVGL/GUI/HID" OFF)

find_package(PkgConfig REQUIRED)
pkg_check_modules(RTLSDR librtlsdr)
pkg_check_modules(OPUS opus)
if(HEADLESS_ONLY)
    pkg_check_modules(ALSA alsa)
    if(NOT ALSA_FOUND)
        pkg_check_modules(SDL2 REQUIRED sdl2)
    endif()
else()
    pkg_check_modules(SDL2 REQUIRED sdl2)
endif()

if(NOT HEADLESS_ONLY)
    include(FetchContent)

    set(LV_CONF_INCLUDE_SIMPLE ON CACHE BOOL "" FORCE)
    set(LV_CONF_PATH "${CMAKE_CURRENT_SOURCE_DIR}/lv_conf.h" CACHE STRING "" FORCE)

    FetchContent_Declare(
        lvgl
        GIT_REPOSITORY https://github.com/lvgl/lvgl.git
        GIT_TAG        v9.2.2
    )
    FetchContent_MakeAvailable(lvgl)
else()
    message(STATUS "HEADLESS_ONLY enabled - skipping LVGL/GUI/HID build")
endif()

add_executable(ft991a_sim
    sim_main.c
    sim_http.c
    sim_amp_ws.c
    sim_amp_serial.c
    sim_audio.c
    sim_rtlsdr.c
    ../components/app_core/cJSON.c
    ../components/app_core/amp_client.c
    ../components/app_core/audio_bridge.c
    ../components/app_core/btn_store.c
    ../components/app_core/cat_engine.c
    ../components/app_core/panel_json.c
    ../components/app_core/remote_link.c
    ../components/app_core/scope_dsp.c
)

if(HEADLESS_ONLY)
    target_compile_definitions(ft991a_sim PRIVATE HEADLESS_ONLY=1)
    if(ALSA_FOUND)
        message(STATUS "HEADLESS_ONLY native ALSA backend ENABLED (zero SDL2/hotplug overhead)")
        target_compile_definitions(ft991a_sim PRIVATE HAVE_ALSA=1)
        target_include_directories(ft991a_sim PRIVATE ${ALSA_INCLUDE_DIRS})
        target_link_libraries(ft991a_sim PRIVATE ${ALSA_LIBRARIES})
    else()
        message(STATUS "libasound (alsa) not found - HEADLESS_ONLY using SDL2 audio fallback")
        target_include_directories(ft991a_sim PRIVATE ${SDL2_INCLUDE_DIRS})
        target_link_libraries(ft991a_sim PRIVATE ${SDL2_LIBRARIES})
    endif()
else()
    target_sources(ft991a_sim PRIVATE
        sim_hid_sc60.c
        ../components/app_core/ui_panel.c
    )
    target_compile_definitions(ft991a_sim PRIVATE
        LV_CONF_INCLUDE_SIMPLE
        LV_CONF_PATH=${CMAKE_CURRENT_SOURCE_DIR}/lv_conf.h
        LV_LVGL_H_INCLUDE_SIMPLE
    )
    target_include_directories(ft991a_sim PRIVATE ${SDL2_INCLUDE_DIRS})
    target_link_libraries(ft991a_sim PRIVATE lvgl ${SDL2_LIBRARIES})
endif()

target_include_directories(ft991a_sim PRIVATE
    ../components/app_core/include
    ${CMAKE_CURRENT_SOURCE_DIR}
)

target_compile_options(ft991a_sim PRIVATE -Wall -Wno-error)

if(RTLSDR_FOUND)
    message(STATUS "RTL-SDR support ENABLED (librtlsdr found)")
    target_compile_definitions(ft991a_sim PRIVATE HAVE_LIBRTLSDR=1)
    target_include_directories(ft991a_sim PRIVATE ${RTLSDR_INCLUDE_DIRS})
    target_link_libraries(ft991a_sim PRIVATE ${RTLSDR_LIBRARIES})
else()
    message(STATUS "librtlsdr not found - building with synthetic RF test generator")
endif()

if(OPUS_FOUND)
    message(STATUS "Opus WAN audio codec ENABLED (libopus found)")
    target_compile_definitions(ft991a_sim PRIVATE HAVE_OPUS=1)
    target_include_directories(ft991a_sim PRIVATE ${OPUS_INCLUDE_DIRS})
    target_link_libraries(ft991a_sim PRIVATE ${OPUS_LIBRARIES})
else()
    message(STATUS "libopus not found - WAN audio will use built-in IMA-ADPCM fallback")
endif()

add_executable(ft991a_web
    web_bridge.c
)
target_include_directories(ft991a_web PRIVATE
    ../components/app_core/include
    ${CMAKE_CURRENT_SOURCE_DIR}
)
target_compile_options(ft991a_web PRIVATE -Wall -Wextra -Werror)
target_link_libraries(ft991a_web PRIVATE
    pthread
    m
)

target_link_libraries(ft991a_sim PRIVATE
    pthread
    m
)


