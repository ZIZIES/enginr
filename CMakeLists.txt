cmake_minimum_required(VERSION 3.20)
project(Enginr LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# ---------------------------------------------------------------------------
# Dependencies
# ---------------------------------------------------------------------------
# tools/fetch-deps.sh builds raylib here when the system does not have it.
list(APPEND CMAKE_PREFIX_PATH ${CMAKE_CURRENT_SOURCE_DIR}/vendor/raylib-install)
find_package(raylib REQUIRED)

set(VENDOR ${CMAKE_CURRENT_SOURCE_DIR}/vendor)
set(IMGUI_DIR ${VENDOR}/cimgui/imgui)

# Dear ImGui (docking) + cimgui C bindings + rlImGui raylib backend.
# All of this is C++; the application itself is pure C11 and talks to it
# through the cimgui / rlImGui C APIs.
add_library(imgui_c STATIC
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/imgui_demo.cpp
    ${VENDOR}/cimgui/cimgui.cpp
    ${VENDOR}/rlImGui/rlImGui.cpp
)
target_include_directories(imgui_c PUBLIC
    ${IMGUI_DIR}
    ${VENDOR}/cimgui
    ${VENDOR}/rlImGui
)
target_compile_definitions(imgui_c PUBLIC
    IMGUI_DISABLE_OBSOLETE_FUNCTIONS
    CIMGUI_VARGS0
    FONT_AWESOME_ICON_SIZE=14
    IMGUI_IMPL_API=extern\ \"C\"
)
target_link_libraries(imgui_c PUBLIC raylib)

# cJSON -- project save/load
add_library(cjson STATIC ${VENDOR}/cJSON/cJSON.c)
target_include_directories(cjson PUBLIC ${VENDOR}/cJSON)

# ---------------------------------------------------------------------------
# Enginr
# ---------------------------------------------------------------------------
file(GLOB_RECURSE ENGINR_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.c)

add_executable(enginr ${ENGINR_SOURCES})
target_include_directories(enginr PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(enginr PRIVATE raylib imgui_c cjson)
target_compile_definitions(enginr PRIVATE CIMGUI_DEFINE_ENUMS_AND_STRUCTS)

if(APPLE)
    target_link_libraries(enginr PRIVATE
        "-framework Cocoa" "-framework IOKit" "-framework CoreVideo" "-framework OpenGL")
endif()

if(MSVC)
    target_compile_options(enginr PRIVATE /W4)
else()
    target_compile_options(enginr PRIVATE -Wall -Wextra -Wno-unused-parameter)
    target_link_libraries(enginr PRIVATE m)
endif()
