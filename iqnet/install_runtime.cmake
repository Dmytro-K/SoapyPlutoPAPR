# SPDX-License-Identifier: MIT
# Part of "cmake --install" on Windows: puts libiio, libad9361 and every DLL that they and
# iqnet.dll need, but that is not a part of Windows, beside iqnet.dll. iqnet.dll loads libiio and
# libad9361 at run time and looks for them in its own folder first, so the installed folder works
# on a PC without MSYS2. Set before by install(CODE): IQNET_EXE (the DLL), IQNET_SEARCH (folders
# with DLLs, in order of preference), IQNET_OBJDUMP (objdump or dumpbin), IQNET_BINDIR.

set(libraries "")
set(libiio_package libiio)
set(libiio_without "works only with --no-radio")
set(libad9361_package libad9361-iio)
set(libad9361_without "sets the rate without the FIR filters of libad9361")
foreach(name libiio libad9361)
    string(REGEX REPLACE "^lib" "" short ${name})
    set(found "")
    foreach(dir IN LISTS IQNET_SEARCH)
        foreach(file "${dir}/${name}.dll" "${dir}/${short}.dll")
            if(NOT found AND EXISTS "${file}")
                set(found "${file}")
            endif()
        endforeach()
    endforeach()
    if(found)
        list(APPEND libraries "${found}")
    else()
        message(WARNING "${name}.dll is not in ${IQNET_SEARCH}: iqnet.dll is installed without it "
            "and ${${name}_without} until it is beside iqnet.dll or in PATH "
            "(MSYS2: pacman -S $MINGW_PACKAGE_PREFIX-${${name}_package})")
    endif()
endforeach()

set(CMAKE_GET_RUNTIME_DEPENDENCIES_PLATFORM windows+pe)
set(CMAKE_GET_RUNTIME_DEPENDENCIES_COMMAND "${IQNET_OBJDUMP}")
if(IQNET_OBJDUMP MATCHES "dumpbin")
    set(CMAKE_GET_RUNTIME_DEPENDENCIES_TOOL dumpbin)
else()
    set(CMAKE_GET_RUNTIME_DEPENDENCIES_TOOL objdump)
endif()
set(system "^api-ms-win-" "^ext-ms-")
if(NOT CMAKE_HOST_WIN32)  # a cross build: no system32 to look into
    list(APPEND system "^(advapi32|bcrypt|crypt32|dbghelp|dnsapi|gdi32|iphlpapi|kernel32|mswsock|msvcrt|ntdll|ole32|oleaut32|psapi|secur32|setupapi|shell32|ucrtbase|user32|userenv|winmm|winusb|ws2_32|wsock32)\\.dll$")
endif()
file(GET_RUNTIME_DEPENDENCIES LIBRARIES "${IQNET_EXE}" ${libraries}
    DIRECTORIES ${IQNET_SEARCH}
    RESOLVED_DEPENDENCIES_VAR needed UNRESOLVED_DEPENDENCIES_VAR missing
    CONFLICTING_DEPENDENCIES_PREFIX conflict
    PRE_EXCLUDE_REGEXES ${system} POST_EXCLUDE_REGEXES "[/\\\\][Ss][Yy][Ss][Tt][Ee][Mm]32[/\\\\]")
foreach(name IN LISTS conflict_FILENAMES)
    list(GET conflict_${name} 0 first)  # the same name in several folders: the first one
    list(APPEND needed "${first}")
endforeach()
if(missing)
    message(FATAL_ERROR "DLLs that iqnet.dll needs were not found: ${missing}. "
        "Give their folder with -DIQNET_RUNTIME_DIRS=...")
endif()

# Installed into the folder they come from (to $MINGW_PREFIX in MSYS2) they are left alone: they
# belong to their packages, and an uninstall by install_manifest.txt must not remove them.
set(dest "$ENV{DESTDIR}${CMAKE_INSTALL_PREFIX}/${IQNET_BINDIR}")
file(MAKE_DIRECTORY "${dest}")  # this runs before iqnet.dll itself is installed
file(REAL_PATH "${dest}" dest)
set(dest_dir "${dest}")
string(TOLOWER "${dest}" dest)
set(all "")
set(candidates ${libraries} ${needed})
list(REMOVE_DUPLICATES candidates)
foreach(file IN LISTS candidates)
    get_filename_component(dir "${file}" DIRECTORY)
    file(REAL_PATH "${dir}" dir)
    string(TOLOWER "${dir}" dir)
    get_filename_component(name "${file}" NAME)
    if(dir STREQUAL dest)
        continue()
    endif()
    # Another program's DLL of the same name (a conda or Qt folder as the prefix) is not
    # replaced: that program would load ours and break.
    if(EXISTS "${dest_dir}/${name}")
        file(SHA256 "${file}" new_hash)
        file(SHA256 "${dest_dir}/${name}" old_hash)
        if(NOT new_hash STREQUAL old_hash)
            message(WARNING "${dest_dir}/${name} is there already and differs from ${file}: "
                "left as it is. Install into a folder of its own, or delete it first if it is "
                "an older copy from this install.")
            continue()
        endif()
    endif()
    list(APPEND all "${file}")
endforeach()
list(REMOVE_DUPLICATES all)
if(all)
    file(INSTALL DESTINATION "${CMAKE_INSTALL_PREFIX}/${IQNET_BINDIR}" TYPE SHARED_LIBRARY
        FOLLOW_SYMLINK_CHAIN FILES ${all})
endif()
