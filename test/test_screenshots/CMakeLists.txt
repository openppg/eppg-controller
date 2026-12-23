cmake_minimum_required(VERSION 3.14)
project(eppg_screenshot_tests LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD 11)

# Paths
set(PROJECT_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
set(STUBS_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../screenshot_stubs)
set(LVGL_DIR "" CACHE PATH "Path to LVGL source (e.g., /tmp/lvgl)")
set(GTEST_DIR "" CACHE PATH "Path to GoogleTest source (e.g., /tmp/googletest)")

if(NOT LVGL_DIR OR NOT EXISTS ${LVGL_DIR}/CMakeLists.txt)
  # Try FetchContent as fallback
  include(FetchContent)
  FetchContent_Declare(
    lvgl
    GIT_REPOSITORY https://github.com/lvgl/lvgl.git
    GIT_TAG v9.5.0
    GIT_SHALLOW TRUE
  )
  FetchContent_GetProperties(lvgl)
  if(NOT lvgl_POPULATED)
    FetchContent_Populate(lvgl)
    set(LVGL_DIR ${lvgl_SOURCE_DIR})
  endif()
endif()

if(NOT GTEST_DIR OR NOT EXISTS ${GTEST_DIR}/CMakeLists.txt)
  include(FetchContent)
  FetchContent_Declare(
    googletest
    GIT_REPOSITORY https://github.com/google/googletest.git
    GIT_TAG v1.15.2
    GIT_SHALLOW TRUE
  )
  FetchContent_MakeAvailable(googletest)
else()
  add_subdirectory(${GTEST_DIR} ${CMAKE_BINARY_DIR}/googletest)
endif()

# LVGL configuration: our lv_conf.h must be visible
# We compile LVGL sources directly rather than using its CMake to control flags precisely
file(GLOB_RECURSE LVGL_SOURCES
  ${LVGL_DIR}/src/*.c
)

add_library(lvgl STATIC ${LVGL_SOURCES})
target_include_directories(lvgl PUBLIC
  ${LVGL_DIR}
  ${PROJECT_ROOT}/inc/sp140/lvgl  # For lv_conf.h
)
target_compile_definitions(lvgl PUBLIC
  LV_CONF_INCLUDE_SIMPLE
  LV_LVGL_H_INCLUDE_SIMPLE
)
# Suppress warnings in LVGL source
target_compile_options(lvgl PRIVATE -w)

# Project UI source files (the actual code under test)
set(UI_SOURCES
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_ota.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_splash.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_main_screen.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_updates.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_alerts.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_climb_efficiency.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_fonts.cpp
  ${PROJECT_ROOT}/src/sp140/climb_efficiency.cpp
  ${PROJECT_ROOT}/src/sp140/thermal_headroom.cpp
  ${PROJECT_ROOT}/src/sp140/sensor_names.cpp
  ${PROJECT_ROOT}/src/sp140/lvgl/lvgl_qc_screen.cpp
)

# Emulator sources
set(EMULATOR_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/emulator_display.cpp
  ${CMAKE_CURRENT_SOURCE_DIR}/emulator_stubs.cpp
)

# Test sources
set(TEST_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/test_screenshots.cpp
)

add_executable(screenshot_tests
  ${UI_SOURCES}
  ${EMULATOR_SOURCES}
  ${TEST_SOURCES}
)

target_include_directories(screenshot_tests PRIVATE
  ${STUBS_DIR}              # Stubs FIRST (Arduino.h, SPI.h, etc.)
  ${PROJECT_ROOT}/inc       # Project headers (sp140/structs.h, etc.)
  ${PROJECT_ROOT}/inc/sp140/lvgl  # lv_conf.h
  ${LVGL_DIR}               # LVGL headers
  ${CMAKE_CURRENT_SOURCE_DIR}  # emulator_display.h
)

target_compile_definitions(screenshot_tests PRIVATE
  OPENPPG_FACTORY_QC
  LV_CONF_INCLUDE_SIMPLE
  LV_LVGL_H_INCLUDE_SIMPLE
  ARDUINO=1
  NATIVE_SCREENSHOT_TEST=1
)

target_link_libraries(screenshot_tests PRIVATE
  lvgl
  gtest
  gtest_main
)

# Suppress warnings in UI sources (they may use Arduino idioms)
set_source_files_properties(${UI_SOURCES} PROPERTIES COMPILE_FLAGS "-w")

# Interactive hand-controller emulator (tools/hc_emulator). Same UI sources on
# a virtual clock, driven over stdin/stdout by tools/hc_emulator/server.py.
option(EPPG_BUILD_EMULATOR "Build the interactive hand-controller emulator" ON)
if(EPPG_BUILD_EMULATOR)
  add_executable(hc_emulator
    ${UI_SOURCES}
    ${EMULATOR_SOURCES}
    ${PROJECT_ROOT}/tools/hc_emulator/hc_emulator.cpp
  )
  target_include_directories(hc_emulator PRIVATE
    ${STUBS_DIR}
    ${PROJECT_ROOT}/inc
    ${PROJECT_ROOT}/inc/sp140/lvgl
    ${LVGL_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}
  )
  target_compile_definitions(hc_emulator PRIVATE
    LV_CONF_INCLUDE_SIMPLE
    LV_LVGL_H_INCLUDE_SIMPLE
    ARDUINO=1
    NATIVE_SCREENSHOT_TEST=1
    EPPG_VIRTUAL_MILLIS=1
  )
  target_link_libraries(hc_emulator PRIVATE lvgl)
endif()

# Batch replay of the climb efficiency estimator alone (no UI), used by
# tools/hc_emulator/analysis to score it against real flight logs.
add_executable(climb_eff_replay
  ${PROJECT_ROOT}/src/sp140/climb_efficiency.cpp
  ${PROJECT_ROOT}/src/sp140/thermal_headroom.cpp
  ${PROJECT_ROOT}/tools/hc_emulator/climb_eff_replay.cpp
)
target_include_directories(climb_eff_replay PRIVATE ${PROJECT_ROOT}/inc)

# Host coverage of the production BLE OTA callbacks and wire protocol. Keep the
# flash/BLE fakes separate from the display emulator's stubs.
add_executable(ota_service_tests ../test_ota_service/test_ota_service.cpp)
target_include_directories(ota_service_tests PRIVATE ../test_ota_service/stubs ${PROJECT_ROOT}/inc)
target_link_libraries(ota_service_tests PRIVATE gtest gtest_main)
