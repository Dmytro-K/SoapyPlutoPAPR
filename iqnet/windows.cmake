# SPDX-License-Identifier: MIT
# What iqnet.dll needs on Windows. Included by CMakeLists.txt.
set_target_properties(iqnet PROPERTIES PREFIX "")  # iqnet.dll with every compiler
if(MINGW AND NOT ZIG_EXECUTABLE)  # zig always does it and rejects the option
    # also the runtime of the compiler: the DLL depends on nothing but Windows
    target_link_options(iqnet PRIVATE -static)
endif()
if(NOT uv STREQUAL "libuv::uv_a")
    message(WARNING "no static libuv::uv_a was found: iqnet.dll may need the DLL of libuv")
endif()
set(bundle "$<TARGET_FILE:iqnet>" "$<TARGET_LINKER_FILE:iqnet>"
    "${CMAKE_CURRENT_SOURCE_DIR}/iqnet.h")

# The linker of MinGW makes libiqnet.dll.a. Visual Studio wants iqnet.lib.
if(NOT MSVC AND CMAKE_DLLTOOL AND CMAKE_SYSTEM_PROCESSOR MATCHES "^(x86_64|AMD64)$")
    file(STRINGS iqnet.h exports REGEX "^IQNET_API .*IQNET_CALL iqnet_")
    list(TRANSFORM exports REPLACE "^.*IQNET_CALL (iqnet_[a-z0-9_]+).*$" "\\1")
    list(JOIN exports "\n" exports)
    file(CONFIGURE OUTPUT iqnet.def CONTENT "LIBRARY iqnet.dll\nEXPORTS\n@exports@\n" @ONLY)
    set(lib "${CMAKE_CURRENT_BINARY_DIR}/iqnet.lib")
    add_custom_command(OUTPUT "${lib}" DEPENDS "${CMAKE_CURRENT_BINARY_DIR}/iqnet.def"
        COMMAND "${CMAKE_DLLTOOL}" -m i386:x86-64 -d "${CMAKE_CURRENT_BINARY_DIR}/iqnet.def"
            -l "${lib}" VERBATIM)
    add_custom_target(iqnet_msvc_lib ALL DEPENDS "${lib}")
    install(FILES "${lib}" DESTINATION ${CMAKE_INSTALL_LIBDIR})
    list(APPEND bundle "${lib}")
endif()

# cmake --build <dir> --target iqnet_bundle: a folder that works on every PC
get_filename_component(compiler_dir "${CMAKE_CXX_COMPILER}" DIRECTORY)
set(search "${compiler_dir}")
foreach(dir IN LISTS CMAKE_FIND_ROOT_PATH CMAKE_PREFIX_PATH)
    list(APPEND search "${dir}/bin")
endforeach()
if(MSVC)
    set(tool dumpbin)
else()
    set(tool "${CMAKE_OBJDUMP}")
endif()
# cmake --install also puts libiio, libad9361 and the DLLs they need beside iqnet.dll
option(IQNET_INSTALL_RUNTIME "Install libiio, libad9361 and the DLLs they need beside iqnet.dll"
    ON)
set(IQNET_RUNTIME_DIRS "" CACHE STRING
    "Folders with DLLs for the install, searched before the folder of the compiler")
if(IQNET_INSTALL_RUNTIME)
    set(runtime_search ${IQNET_RUNTIME_DIRS} ${search})
    list(TRANSFORM runtime_search REPLACE "\\\\" "/")
    install(CODE "
        set(IQNET_EXE \"$<TARGET_FILE:iqnet>\")
        set(IQNET_SEARCH \"${runtime_search}\")
        set(IQNET_OBJDUMP \"${tool}\")
        set(IQNET_BINDIR \"${CMAKE_INSTALL_BINDIR}\")")
    install(SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/install_runtime.cmake")
endif()

add_custom_target(iqnet_bundle
    COMMAND "${CMAKE_COMMAND}" "-DFILES=${bundle}" "-DSEARCH=${search}" "-DTOOL=${tool}"
        "-DOUT=${CMAKE_BINARY_DIR}/iqnet-windows"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/windows_bundle.cmake"
    DEPENDS iqnet VERBATIM)
if(TARGET iqnet_msvc_lib)
    add_dependencies(iqnet_bundle iqnet_msvc_lib)
endif()
