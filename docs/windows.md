# Windows

There are two results:

- `iqnet.dll`, the C library (`iqnet/iqnet.h`). It needs no other DLL except those of Windows, so
  every 64 bit program can use it: Python from anywhere, Visual Studio, MinGW. To control the radio
  it loads `libiio.dll` and `libad9361.dll`, first from its own folder, then from the `PATH`.
- `libTezukaSupport.dll`, the SoapySDR module. It has a C++ interface, so it must be made by the
  same kind of compiler as the SoapySDR that loads it.

| Program | `iqnet.dll` | SoapySDR module |
|---|---|---|
| MSYS2 UCRT64 | yes | build it with MSYS2 UCRT64 |
| radioconda, conda-forge | the one made by MSYS2 works | build it with Visual Studio |
| Python from python.org | the one made by MSYS2 works | - |

State of the tests: the code is cross compiled for Windows, and all tests but those written in
Python run under wine. On Windows itself nothing has been run yet. `test/windows_check.sh` does
that, see below. The build with Visual Studio has never been tried; the sources of `iqnet/` only
pass clang in its Visual Studio mode, with the headers of wine.

## MSYS2 UCRT64

Install [MSYS2](https://www.msys2.org) and open "MSYS2 UCRT64" from the start menu, not "MSYS2
MSYS" or "MINGW64".

```
pacman -S --needed git mingw-w64-ucrt-x86_64-{gcc,cmake,ninja,pkgconf,libuv,libiio,libad9361-iio,soapysdr}
pacman -S --needed mingw-w64-ucrt-x86_64-{python,python-numpy}    # for test/windows_check.sh
```

In the folder of this repository:

```
cmake -G Ninja -S . -B build/ucrt -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$MINGW_PREFIX
cmake --build build/ucrt
cmake --install build/ucrt
SoapySDRUtil --info
```

The last command has to list `tezuka` under "Available factories". The module is installed in
`/ucrt64/lib/SoapySDR/modules0.9` (the number is the ABI of SoapySDR), `iqnet.dll` in
`/ucrt64/bin`.

### One folder for other programs

```
cmake --build build/ucrt --target iqnet_bundle
```

makes `build/ucrt/iqnet-windows` with `iqnet.dll`, `libiio.dll`, `libad9361.dll` and everything
these two need (libxml2, libusb, ...). It does not depend on MSYS2 and can be copied to another
PC. Keep the files together. If you give the folder to others, add the licences of these libraries;
they are in `/ucrt64/share/licenses`.

`cmake --install build/ucrt --prefix <folder>` does the same in `<folder>/bin`: beside `iqnet.dll`
it puts `libiio.dll`, `libad9361.dll` and the DLLs they need, found in the folder of the compiler
and in `-DIQNET_RUNTIME_DIRS=...`. Into the folder they come from (`$MINGW_PREFIX`) nothing extra
is copied. `-DIQNET_INSTALL_RUNTIME=OFF` installs `iqnet.dll` alone.

The folder also has what a compiler needs: `iqnet.h`, `iqnet.lib` for Visual Studio and
`libiqnet.dll.a` for MinGW.

### Check

```
test/windows_check.sh
```

builds everything in `build/windows-check`, runs all tests, and measures what the network code can
do on this PC: whether Windows splits and joins datagrams (USO, URO), how exact its timers are,
and whether 81000 datagrams per second pass in both directions. It takes about 5 minutes, installs
nothing, and needs no board. The report is printed and written to
`build/windows-check/report.txt`.

## Visual Studio and conda

Only needed for the SoapySDR module of radioconda or conda-forge. Not tried yet. In the "x64 Native
Tools Command Prompt" of Visual Studio 2022, with the conda environment active:

```
conda install -c conda-forge cmake ninja libuv libiio libad9361-iio soapysdr
cmake -G Ninja -S . -B build\conda -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=%CONDA_PREFIX%\Library -DCMAKE_INSTALL_PREFIX=%CONDA_PREFIX%\Library -DCMAKE_INSTALL_LIBDIR=lib
cmake --build build\conda
cmake --install build\conda
SoapySDRUtil --info
```

## Cross build on Linux

Needs [zig](https://ziglang.org) 0.17, cmake, ninja, the headers of libad9361 and libxml2, and
wine for the tests. `SOURCES` is a folder with the source trees `libuv`, `SoapySDR` and `libiio`
(version 0.x).

```
cmake/cross/build-deps.sh SOURCES $PWD/build/win-deps
cmake -G Ninja -S . -B build/win -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/zig-mingw.cmake \
      -DCMAKE_FIND_ROOT_PATH=$PWD/build/win-deps -DCMAKE_BUILD_TYPE=Release -DTEZUKA_BUILD_TESTS=ON
cmake --build build/win
WINEPREFIX=$PWD/build/wine WINEDEBUG=-all WINEPATH=$PWD/build/win-deps/bin \
      ctest --test-dir build/win --output-on-failure
```

`iqnet.dll` of this build is a complete one. The SoapySDR module is only good for tests: its C++
library is not that of MSYS2. What wine cannot show:

- It does not know USO and URO, so datagrams are always sent and received one by one. The test of
  joined datagrams of a wrong length says "skipped".
- Its timers are those of Linux, and its throughput says nothing about Windows.
- The tests in Python are left out: they need a Python for Windows.

## Firewall

The board sends the RX data from its UDP port 30432 to a port of the PC (30432 too, if nothing else
is set). The library first sends one small datagram to the board, which should make the Windows
firewall let the answers in (with `tezuka_udp_path=pl`; not tested yet). If the log says "no data
from ... in the first second", allow it once, in a PowerShell with administrator rights, with the
address of the board:

```
New-NetFirewallRule -DisplayName "pluto-direct" -Direction Inbound -Protocol UDP -RemoteAddress 192.168.1.20 -RemotePort 30432 -Action Allow
```

With `tezuka_udp_path=kernel` the port of the board is another one: use `-LocalPort 30432` instead
of `-RemotePort 30432`. If you once answered "no" when Windows asked about a program, it has made a
rule that blocks this program, and such a rule wins: delete it.

TX needs no rule: the PC sends first.

## If data is lost

- Set the environment variable `IQNET_UDP_OFFLOAD=0`. Then the system sends and receives every
  datagram on its own. Some network drivers do it wrong otherwise.
- The link has to run at 1 Gbit/s.
