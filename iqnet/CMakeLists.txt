# The shared core of the host software, see iqnet.h.
#   iqnet_core    static, C++ interface, no libiio: for the SoapySDR module and the tests
#   iqnet         shared, C interface only (iqnet.h): for GNU Radio, URH and others
#   iqnet_static  the same as a static library, built only if a program that takes these sources
#                 with add_subdirectory() links it, as the module for SDR++ does
cmake_minimum_required(VERSION 3.16)
project(iqnet CXX)

include(GNUInstallDirs)
find_package(Threads REQUIRED)

# libuv 1.27 or later, loop.cpp checks it. Its CMake package does not come with every system.
add_library(iqnet_uv INTERFACE)
find_package(libuv CONFIG QUIET)
find_package(PkgConfig QUIET)
if(PKG_CONFIG_FOUND AND NOT libuv_FOUND)
    pkg_check_modules(UV QUIET IMPORTED_TARGET libuv)
endif()
if(TARGET libuv::uv_a AND (WIN32 OR NOT TARGET libuv::uv))
    set(uv libuv::uv_a)  # static: one file less beside a program for Windows
elseif(TARGET libuv::uv)
    set(uv libuv::uv)
elseif(TARGET PkgConfig::UV)
    set(uv PkgConfig::UV)
else()
    find_path(UV_INCLUDE_DIR uv.h)
    find_library(UV_LIBRARY NAMES uv libuv uv_a)
    if(NOT UV_INCLUDE_DIR OR NOT UV_LIBRARY)
        message(FATAL_ERROR "libuv not found")
    endif()
    target_include_directories(iqnet_uv INTERFACE ${UV_INCLUDE_DIR})
    set(uv ${UV_LIBRARY})
endif()
target_link_libraries(iqnet_uv INTERFACE ${uv})
message(STATUS "libuv: ${uv}")

add_library(iqnet_options INTERFACE)
if(MSVC)
    target_compile_options(iqnet_options INTERFACE /W4 /utf-8 /permissive-)
    target_compile_definitions(iqnet_options INTERFACE _CRT_SECURE_NO_WARNINGS)
else()
    target_compile_options(iqnet_options INTERFACE -Wall -Wextra -pedantic)
endif()
if(WIN32)
    target_compile_definitions(iqnet_options INTERFACE NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

add_library(iqnet_core STATIC adlns.cpp common.cpp convert.cpp cs12.cpp loop.cpp net.cpp radio.cpp
    rx.cpp tx.cpp udp.cpp)
target_include_directories(iqnet_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(iqnet_core PUBLIC IQNET_STATIC)
target_link_libraries(iqnet_core PUBLIC Threads::Threads PRIVATE iqnet_uv
    $<BUILD_INTERFACE:iqnet_options>)
if(WIN32)
    target_link_libraries(iqnet_core PRIVATE ws2_32 winmm)
endif()
set_target_properties(iqnet_core PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 11
    CXX_EXTENSIONS OFF CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

add_library(iqnet_static STATIC EXCLUDE_FROM_ALL capi.cpp iio_load.cpp)
target_link_libraries(iqnet_static PUBLIC iqnet_core PRIVATE iqnet_uv
    $<BUILD_INTERFACE:iqnet_options>)
set_target_properties(iqnet_static PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 11
    CXX_EXTENSIONS OFF CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)

option(IQNET_SHARED "Build the C library" ON)
if(IQNET_SHARED)
    add_library(iqnet SHARED capi.cpp iio_load.cpp)
    target_link_libraries(iqnet PRIVATE iqnet_core iqnet_uv $<BUILD_INTERFACE:iqnet_options>)
    target_compile_definitions(iqnet PRIVATE IQNET_BUILD)
    target_include_directories(iqnet INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)
    set_target_properties(iqnet PROPERTIES VERSION 1.0.0 SOVERSION 1 CXX_STANDARD 11
        CXX_EXTENSIONS OFF CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON
        PUBLIC_HEADER iqnet.h)
    if(WIN32)
        include(windows.cmake)
    endif()
    install(TARGETS iqnet RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()
if(IQNET_SHARED AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # also keeps the symbols of the C++ library out, which a visibility attribute does not
    target_link_options(iqnet PRIVATE LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/iqnet.map)
endif()
