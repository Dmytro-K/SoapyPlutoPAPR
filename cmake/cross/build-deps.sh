#!/bin/sh
# SPDX-License-Identifier: MIT
# Builds the libraries for a cross build with ../zig-mingw.cmake and installs them in PREFIX:
# libuv, SoapySDR, libiio (network only), and import libraries of libad9361 and libxml2.
#
#   build-deps.sh SOURCES PREFIX
#
# SOURCES has the source trees libuv, SoapySDR and libiio (0.x). The headers of libad9361 and
# libxml2 come from this computer. The import libraries are enough to compile and link. The DLLs
# for a Windows PC come from MSYS2.
set -eu
if [ $# -ne 2 ]; then
    sed -n '3,11s/^# \{0,1\}//p' "$0"
    exit 2
fi
here=$(cd "$(dirname "$0")" && pwd)
sources=$(cd "$1" && pwd)
mkdir -p "$2"
prefix=$(cd "$2" && pwd)
work=$prefix/build
mkdir -p "$work" "$prefix/lib" "$prefix/include"

build()  # name, source tree, options of cmake
{
    name=$1
    shift
    if cmake -G Ninja -S "$sources/$name" -B "$work/$name" \
        -DCMAKE_TOOLCHAIN_FILE="$here/../zig-mingw.cmake" -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_INSTALL_PREFIX="$prefix" -DCMAKE_FIND_ROOT_PATH="$prefix" "$@" \
        > "$work/$name.log" 2>&1 &&
        cmake --build "$work/$name" -j "${JOBS:-8}" >> "$work/$name.log" 2>&1 &&
        cmake --install "$work/$name" >> "$work/$name.log" 2>&1; then
        echo "$name: ok"
    else
        tail -n 30 "$work/$name.log"
        echo "$name: failed, see $work/$name.log"
        exit 1
    fi
}

header_dir()  # pkg-config name, file
{
    for dir in $(pkg-config --cflags-only-I "$1" 2> /dev/null | sed 's/-I//g') \
        $(pkg-config --variable=includedir "$1" 2> /dev/null) /usr/include /usr/local/include; do
        if [ -e "$dir/$2" ]; then
            echo "$dir"
            return
        fi
    done
    echo "$2 not found" >&2
    exit 1
}

build libuv -DLIBUV_BUILD_TESTS=OFF -DLIBUV_BUILD_BENCH=OFF
build SoapySDR -DENABLE_PYTHON=OFF -DENABLE_PYTHON3=OFF -DENABLE_DOCS=OFF -DENABLE_TESTS=OFF

zig dlltool -m i386:x86-64 -d "$here/xml2.def" -l "$prefix/lib/libxml2.dll.a"
zig dlltool -m i386:x86-64 -d "$here/ad9361.def" -l "$prefix/lib/libad9361.dll.a"
ad9361=$(header_dir libad9361 ad9361.h)
xml=$(header_dir libxml-2.0 libxml/parser.h)
cp "$ad9361/ad9361.h" "$prefix/include/"
mkdir -p "$prefix/include/libxml2"
cp -r "$xml/libxml" "$prefix/include/libxml2/"

# libiio includes <Windows.h>, and here the case of the letters matters
mkdir -p "$work/case"
echo '#include <windows.h>' > "$work/case/Windows.h"
echo '#include <winsock2.h>' > "$work/case/Winsock2.h"
echo '#include <ws2tcpip.h>' > "$work/case/Ws2tcpip.h"
build libiio -DWITH_USB_BACKEND=OFF -DWITH_TESTS=OFF "-DCMAKE_C_FLAGS=-isystem $work/case" \
    "-DLIBXML2_LIBRARY=$prefix/lib/libxml2.dll.a" "-DLIBXML2_INCLUDE_DIR=$prefix/include/libxml2"
