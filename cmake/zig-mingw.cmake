# SPDX-License-Identifier: MIT
# Cross toolchain: programs for x86_64 Windows (mingw-w64 headers, UCRT) on Linux or macOS, made
# with `zig cc`. Only zig is needed, no mingw-w64 package. docs/windows.md has the commands.
#
# The C++ runtime is libc++, linked statically. So the SoapySDR module works only with a SoapySDR
# made by the same toolchain, not with that of MSYS2 or radioconda. iqnet.dll has a C interface
# and goes with every program.
set(CMAKE_SYSTEM_NAME Windows)
set(CMAKE_SYSTEM_PROCESSOR x86_64)

find_program(ZIG_EXECUTABLE zig REQUIRED)
set(ZIG_TARGET x86_64-windows-gnu CACHE STRING "Target triple of zig cc")
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES ZIG_EXECUTABLE ZIG_TARGET ZIG_WRAPPER_DIR)

# CMake wants a program of its own for every tool, zig has subcommands
if(NOT ZIG_WRAPPER_DIR)
    set(ZIG_WRAPPER_DIR "${CMAKE_BINARY_DIR}/zig-wrappers" CACHE INTERNAL "")
endif()
foreach(tool cc c++ ar ranlib rc dlltool)
    set(wrapper "${ZIG_WRAPPER_DIR}/${tool}")
    if(NOT EXISTS "${wrapper}")
        set(target "")
        if(tool MATCHES "^c")
            set(target "-target ${ZIG_TARGET} ")
        endif()
        file(WRITE "${wrapper}" "#!/bin/sh\nexec \"${ZIG_EXECUTABLE}\" ${tool} ${target}\"$@\"\n")
        file(CHMOD "${wrapper}" PERMISSIONS
            OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE)
    endif()
endforeach()
set(CMAKE_C_COMPILER "${ZIG_WRAPPER_DIR}/cc")
set(CMAKE_CXX_COMPILER "${ZIG_WRAPPER_DIR}/c++")
set(CMAKE_AR "${ZIG_WRAPPER_DIR}/ar" CACHE FILEPATH "")
set(CMAKE_RANLIB "${ZIG_WRAPPER_DIR}/ranlib" CACHE FILEPATH "")
set(CMAKE_DLLTOOL "${ZIG_WRAPPER_DIR}/dlltool" CACHE FILEPATH "")
set(CMAKE_RC_COMPILER "${ZIG_WRAPPER_DIR}/rc" CACHE FILEPATH "")
# `zig rc` has the options of rc.exe; behind a compiler like GCC, CMake assumes those of windres
set(CMAKE_RC_COMPILE_OBJECT
    "<CMAKE_RC_COMPILER> /:output-format coff /:auto-includes gnu <DEFINES> <INCLUDES> <FLAGS> /fo <OBJECT> -- <SOURCE>")

# libuv links libsynchronization (WaitOnAddress), which zig does not have
if(NOT EXISTS "${ZIG_WRAPPER_DIR}/libsynchronization.a")
    file(WRITE "${ZIG_WRAPPER_DIR}/synchronization.def"
        "LIBRARY api-ms-win-core-synch-l1-2-0.dll\nEXPORTS\n"
        "WaitOnAddress\nWakeByAddressAll\nWakeByAddressSingle\n")
    execute_process(COMMAND "${ZIG_EXECUTABLE}" dlltool -m i386:x86-64
        -d "${ZIG_WRAPPER_DIR}/synchronization.def" -l "${ZIG_WRAPPER_DIR}/libsynchronization.a"
        COMMAND_ERROR_IS_FATAL ANY)
endif()
foreach(kind EXE SHARED MODULE)
    set(CMAKE_${kind}_LINKER_FLAGS_INIT "-L\"${ZIG_WRAPPER_DIR}\"")
endforeach()

# libraries only from CMAKE_FIND_ROOT_PATH, never those of this computer
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
set(ENV{PKG_CONFIG_LIBDIR} "")

# ctest runs the programs with wine
find_program(WINE_EXECUTABLE wine)
if(WINE_EXECUTABLE)
    set(CMAKE_CROSSCOMPILING_EMULATOR "${WINE_EXECUTABLE}")
endif()
