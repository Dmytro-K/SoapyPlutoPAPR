# SPDX-License-Identifier: MIT
# Copies iqnet.dll, libiio, libad9361 and every DLL they need that is not a part of Windows into
# one folder, which then works on a PC without MSYS2. Run by the target iqnet_bundle:
#   cmake -DFILES=<iqnet.dll and files beside it> -DSEARCH=<folders with DLLs>
#         -DTOOL=<objdump or dumpbin> -DOUT=<folder> -P windows_bundle.cmake
set(libraries "")
foreach(name libiio libad9361)
    string(REGEX REPLACE "^lib" "" short ${name})
    find_file(${name}_DLL NAMES ${name}.dll ${short}.dll PATHS ${SEARCH} NO_DEFAULT_PATH
        NO_CMAKE_FIND_ROOT_PATH)
    if(${name}_DLL)
        list(APPEND libraries "${${name}_DLL}")
    else()
        message(WARNING "${name}.dll not found in ${SEARCH}: the folder is without it")
    endif()
endforeach()
set(own ${FILES})
list(FILTER own INCLUDE REGEX "\\.dll$")

set(CMAKE_GET_RUNTIME_DEPENDENCIES_PLATFORM windows+pe)
set(CMAKE_GET_RUNTIME_DEPENDENCIES_COMMAND "${TOOL}")
if(TOOL MATCHES "dumpbin")
    set(CMAKE_GET_RUNTIME_DEPENDENCIES_TOOL dumpbin)
else()
    set(CMAKE_GET_RUNTIME_DEPENDENCIES_TOOL objdump)
endif()
set(system "^api-ms-win-" "^ext-ms-")
if(NOT CMAKE_HOST_WIN32)  # no system32 to look into
    list(APPEND system "^(advapi32|bcrypt|crypt32|dbghelp|dnsapi|iphlpapi|kernel32|mswsock|msvcrt|ntdll|ole32|psapi|secur32|setupapi|shell32|ucrtbase|user32|userenv|winmm|winusb|ws2_32|wsock32)\\.dll$")
endif()
file(GET_RUNTIME_DEPENDENCIES LIBRARIES ${own} ${libraries} DIRECTORIES ${SEARCH}
    RESOLVED_DEPENDENCIES_VAR needed UNRESOLVED_DEPENDENCIES_VAR missing
    CONFLICTING_DEPENDENCIES_PREFIX conflict
    PRE_EXCLUDE_REGEXES ${system} POST_EXCLUDE_REGEXES "[/\\\\][Ss][Yy][Ss][Tt][Ee][Mm]32[/\\\\]")
foreach(name IN LISTS conflict_FILENAMES)
    # the same name in several folders; SEARCH is in order of preference
    list(GET conflict_${name} 0 first)
    list(APPEND needed "${first}")
endforeach()
if(missing)
    message(FATAL_ERROR "DLLs not found: ${missing}")
endif()

file(REMOVE_RECURSE "${OUT}")
file(MAKE_DIRECTORY "${OUT}")
set(all ${FILES} ${libraries} ${needed})
list(REMOVE_DUPLICATES all)
foreach(file IN LISTS all)
    file(COPY "${file}" DESTINATION "${OUT}" FOLLOW_SYMLINK_CHAIN)
    get_filename_component(name "${file}" NAME)
    message(STATUS "${name}")
endforeach()
message(STATUS "is in ${OUT}")
