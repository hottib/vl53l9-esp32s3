# TODO: Clean up CMake from AI
# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.5)
set(EXTRA_COMPONENT_DIRS ./components)
file(STRINGS "${CMAKE_CURRENT_LIST_DIR}/versions.env" VERSION_LINES)
foreach(line IN LISTS VERSION_LINES)
    if(line MATCHES "^FIRMWARE_VERSION=(.+)$")
        set(FIRMWARE_VERSION "${CMAKE_MATCH_1}")
    endif()
endforeach()

if(NOT DEFINED FIRMWARE_VERSION)
    message(FATAL_ERROR "versions.env must define FIRMWARE_VERSION")
endif()

set(PROJECT_VER "${FIRMWARE_VERSION}")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(lumi-igc)
