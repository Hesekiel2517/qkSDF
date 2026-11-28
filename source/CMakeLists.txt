# qkSDF -- Build
#
#   cmake -B build -S source -DLXSDK_PATH=/path/to/LXSDK-251515
#   cmake --build build -j
#
# MODULE library with suffix .lx and no prefix (Modo only loads *.lx); the SDK's
# common/*.cpp are compiled in; symbols hidden so plug-ins never clash.
# The SDK part is a static library of its own, so changing a qkSDF source only
# recompiles that file.

cmake_minimum_required(VERSION 3.16)
project(qkSDF CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()
if(APPLE)
    if(NOT CMAKE_OSX_ARCHITECTURES)
        set(CMAKE_OSX_ARCHITECTURES "arm64" CACHE STRING "" FORCE)
    endif()
    set(CMAKE_OSX_DEPLOYMENT_TARGET "11.0" CACHE STRING "" FORCE)
endif()
if(NOT LXSDK_PATH)
    message(FATAL_ERROR "Set LXSDK_PATH to the Modo SDK folder")
endif()

file(GLOB LXSDK_COMMON "${LXSDK_PATH}/common/*.cpp")
add_library(lxsdk_common STATIC ${LXSDK_COMMON})
target_include_directories(lxsdk_common PUBLIC "${LXSDK_PATH}/include" "${LXSDK_PATH}/include/lxsdk")
set_target_properties(lxsdk_common PROPERTIES CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
if(MSVC)
    target_compile_options(lxsdk_common PRIVATE /O2 /w)
else()
    target_compile_options(lxsdk_common PRIVATE -O2 -w)
endif()

add_library(qkSDF MODULE
    sdf_scene.cpp
    sdf_glsl.cpp
    sdf_draw.cpp
    sdf_items.cpp
    sdf_cpu.cpp
    sdf_mesh.cpp
    sdf_meshop.cpp
    mesh_sdf.cpp
    qkgl.cpp
    plugin_main.cpp)
target_include_directories(qkSDF PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
target_link_libraries(qkSDF PRIVATE lxsdk_common)
set_target_properties(qkSDF PROPERTIES PREFIX "" SUFFIX ".lx" CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
if(MSVC)
    # Windows (untested build): Khronos glext.h ships in third_party/, entry points via wglGetProcAddress (qkgl.cpp)
    target_compile_options(qkSDF PRIVATE /O2 /W3 /D_USE_MATH_DEFINES /DNOMINMAX)
    target_link_libraries(qkSDF PRIVATE opengl32)
else()
    target_compile_options(qkSDF PRIVATE -O2 -Wall -Wno-unused-parameter -Wno-deprecated-declarations -Wno-ignored-attributes)
endif()
if(UNIX AND NOT APPLE)
    target_link_libraries(qkSDF PRIVATE GL)
endif()
if(APPLE)
    # lxsdk_common is a static archive referenced only through initialize():
    # force the whole archive in, as the SDK's entry points live there.
    target_link_options(qkSDF PRIVATE "-Wl,-force_load,$<TARGET_FILE:lxsdk_common>")
    target_link_libraries(qkSDF PRIVATE "-framework OpenGL" "-framework IOSurface" "-framework CoreFoundation")
endif()
find_package(Threads REQUIRED)
target_link_libraries(qkSDF PRIVATE Threads::Threads)
