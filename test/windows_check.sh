#!/bin/bash
# SPDX-License-Identifier: MIT
# Checks on a Windows PC what cannot be checked with wine. Run it in the "MSYS2 UCRT64" shell:
#
#   test/windows_check.sh [build folder]
#
# It configures, builds, runs all tests and measures the speed of the network code, about 5
# minutes in all, and prints a short report. It installs nothing, needs no board, and sends only
# to 127.0.0.1. If Windows asks whether a test program may use the network, the answer does not
# matter.
#   --any-system  do not insist on MSYS2 UCRT64
set -u

any_system=0
if [ "${1:-}" = --any-system ]; then
    any_system=1
    shift
fi
if [ "${1:-}" = --help ]; then
    sed -n '3,12s/^# \{0,1\}//p' "$0"
    exit 0
fi
source=$(cd "$(dirname "$0")/.." && pwd)
build=${1:-$source/build/windows-check}

if [ $any_system = 0 ]; then
    if [ "${MSYSTEM:-}" != UCRT64 ]; then
        echo "This is not the MSYS2 UCRT64 shell (MSYSTEM=${MSYSTEM:-not set})."
        echo "Open \"MSYS2 UCRT64\" from the start menu and run the script there."
        exit 2
    fi
    missing=
    for name in gcc cmake ninja pkgconf libuv libiio libad9361-iio soapysdr python python-numpy; do
        pacman -Qq "mingw-w64-ucrt-x86_64-$name" > /dev/null 2>&1 ||
            missing="$missing mingw-w64-ucrt-x86_64-$name"
    done
    if [ -n "$missing" ]; then
        echo "Packages are missing. Install them and start again:"
        echo "  pacman -S --needed$missing"
        exit 2
    fi
fi

mkdir -p "$build" || exit 2
build=$(cd "$build" && pwd)
report=$build/report.txt
: > "$report"
failed=0
skipped=0
say()
{
    echo "$*" | tee -a "$report"
}
# step NAME LOG COMMAND...: one line in the report, the output goes to the log
step()
{
    local name=$1 log=$build/$2 begin=$SECONDS
    shift 2
    if "$@" > "$log" 2>&1; then
        say "$(printf '%-15s ok (%d s)' "$name" $((SECONDS - begin)))"
        return 0
    fi
    failed=1
    say "$(printf '%-15s FAILED, the end of %s:' "$name" "$log")"
    tail -n 25 "$log" | tee -a "$report"
    return 1
}
finish()
{
    if [ $failed != 0 ]; then
        say "result          FAILED"
    elif [ $skipped != 0 ]; then
        say "result          PASSED, BUT SOME TESTS WERE SKIPPED"
    else
        say "result          ALL PASSED"
    fi
    echo
    echo "The report is in $report"
    exit $failed
}

say "pluto-direct host check, $(uname -s), $(gcc --version | head -n 1)"
step configure configure.log cmake -G Ninja -S "$source" -B "$build/out" \
    -DCMAKE_BUILD_TYPE=Release -DTEZUKA_BUILD_TESTS=ON || finish
step build build.log cmake --build "$build/out" || finish
say "$(printf '%-15s %s' 'warnings' "$(grep -c 'warning:' "$build/build.log")")"

if [ -e "$build/out/iqnet/iqnet.dll" ]; then
    foreign=$(objdump -p "$build/out/iqnet/iqnet.dll" | sed -n 's/^.*DLL Name: //p' |
        grep -iE '^lib|uv|zlib' | tr '\n' ' ')
    if [ -z "$foreign" ]; then
        say "iqnet.dll       needs only DLLs of Windows"
    else
        say "iqnet.dll       also needs $foreign"
    fi
    step "bundle" bundle.log cmake --build "$build/out" --target iqnet_bundle &&
        say "                $(ls "$build/out/iqnet-windows" | tr '\n' ' ')"
fi

# the module in a real SoapySDR. This looks for no devices.
if command -v SoapySDRUtil > /dev/null; then
    modules=$build/modules
    mkdir -p "$modules"
    cp "$build"/out/libTezukaSupport.* "$modules/"
    SOAPY_SDR_PLUGIN_PATH=$modules SoapySDRUtil --info > "$build/soapy.log" 2>&1
    # "Module found: <file>", and the reason in the next line if it cannot be loaded
    if tr -d '\r' < "$build/soapy.log" |
        awk '/Module found: .*modules.libTezukaSupport/ { getline; ok = !/^  / } END { exit !ok }'
    then
        say "SoapySDR module loads"
    else
        failed=1
        say "SoapySDR module DOES NOT LOAD, see $build/soapy.log"
    fi
fi

# One after the other: they measure time
ctest --test-dir "$build/out" --output-on-failure > "$build/tests.log" 2>&1 || failed=1
sed -n 's/^ *[0-9]*\/[0-9]* Test *#[0-9]*: \([^ ]*\) \.*[ *]*\([A-Z].*\)$/\1 \2/p' \
    "$build/tests.log" | while read -r name result; do
    say "$(printf '%-18s %s' "$name" "$result")"
done
# At most one line for every kind of failure. Only this file has the output of tests that were
# skipped or passed, where a part may say that it was skipped.
output=$build/out/Testing/Temporary/LastTest.log
grep -ahE '^(FAIL|skipped|AssertionError|RuntimeError)|Error:|ended with 0x|terminat' \
    "$output" | tr -d '\r' | sort | uniq -c | head -n 30 | tee -a "$report"
if grep -qaE '^skipped' "$output" || grep -qF '***Skipped' "$build/tests.log"; then
    skipped=1
fi
if ! grep -q iqnet_py_test "$build/tests.log"; then
    skipped=1
    say "Python tests       not run, no Python was found"
fi

say ""
"$build/out/test/iqnet_net_probe" 3 2>&1 | tr -d '\r' | tee -a "$report"
[ "${PIPESTATUS[0]}" = 0 ] || failed=1
say ""
finish
