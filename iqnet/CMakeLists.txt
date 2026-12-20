# The shared core of the host software, see iqnet.h.
#   iqnet_core  static, C++ interface, no libiio: for the SoapySDR module and the tests
#   iqnet       shared, C interface only (iqnet.h): for GNU Radio, SDR++, URH and others
cmake_minimum_required(VERSION 3.16)
project(iqnet CXX)

include(GNUInstallDirs)
find_package(Threads REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(UV REQUIRED IMPORTED_TARGET libuv)

add_library(iqnet_core STATIC common.cpp convert.cpp cs12.cpp net.cpp radio.cpp rx.cpp tx.cpp)
target_include_directories(iqnet_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_definitions(iqnet_core PUBLIC IQNET_STATIC)
target_link_libraries(iqnet_core PUBLIC Threads::Threads PRIVATE PkgConfig::UV)
set_target_properties(iqnet_core PROPERTIES POSITION_INDEPENDENT_CODE ON CXX_STANDARD 11
    CXX_EXTENSIONS OFF CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON)
target_compile_options(iqnet_core PRIVATE -Wall -Wextra -pedantic)

option(IQNET_SHARED "Build the C library" ON)
if(IQNET_SHARED)
    add_library(iqnet SHARED capi.cpp iio_load.cpp)
    target_link_libraries(iqnet PRIVATE iqnet_core PkgConfig::UV)
    target_compile_definitions(iqnet PRIVATE IQNET_BUILD)
    target_include_directories(iqnet INTERFACE $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>)
    set_target_properties(iqnet PROPERTIES VERSION 1.0.0 SOVERSION 1 CXX_STANDARD 11
        CXX_EXTENSIONS OFF CXX_VISIBILITY_PRESET hidden VISIBILITY_INLINES_HIDDEN ON
        PUBLIC_HEADER iqnet.h)
    target_compile_options(iqnet PRIVATE -Wall -Wextra -pedantic)
    install(TARGETS iqnet RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR} ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        PUBLIC_HEADER DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
endif()
if(IQNET_SHARED AND CMAKE_SYSTEM_NAME STREQUAL "Linux")
    # also keeps the symbols of the C++ library out, which a visibility attribute does not
    target_link_options(iqnet PRIVATE LINKER:--version-script=${CMAKE_CURRENT_SOURCE_DIR}/iqnet.map)
endif()
