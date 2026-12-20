// SPDX-License-Identifier: MIT
#include "iio_api.hpp"

#include "common.hpp"

#include <mutex>
#include <uv.h>
#include <vector>
#ifdef _WIN32
#include <windows.h>
#endif

namespace iqnet
{

#if defined(_WIN32)
static const char *const IIO_NAMES[] = {"libiio.dll", "iio.dll"};
static const char *const AD9361_NAMES[] = {"libad9361.dll", "ad9361.dll"};
#elif defined(__APPLE__)
static const char *const IIO_NAMES[] = {"libiio.0.dylib", "iio.framework/iio",
                                        "/Library/Frameworks/iio.framework/iio"};
static const char *const AD9361_NAMES[] = {"libad9361.0.dylib",
                                           "/Library/Frameworks/ad9361.framework/ad9361"};
#else
static const char *const IIO_NAMES[] = {"libiio.so.0"};  // 1.x has another API
static const char *const AD9361_NAMES[] = {"libad9361.so.0"};
#endif

// The directory of this library, with a separator: on Windows the system does not look there
static std::string own_directory()
{
#ifdef _WIN32
    HMODULE self = nullptr;
    wchar_t path[MAX_PATH];
    if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS |
                               GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT,
                           reinterpret_cast<LPCWSTR>(&own_directory), &self) == 0)
        return "";
    const DWORD n = GetModuleFileNameW(self, path, MAX_PATH);
    if (n == 0 || n == MAX_PATH)
        return "";
    char utf8[3 * MAX_PATH];
    if (WideCharToMultiByte(CP_UTF8, 0, path, -1, utf8, sizeof(utf8), nullptr, nullptr) == 0)
        return "";
    const std::string s = utf8;
    return s.substr(0, s.find_last_of("\\/") + 1);
#else
    return "";  // rpath and the loader configuration do it
#endif
}

template <size_t N>
static bool open_library(uv_lib_t &lib, const char *const (&names)[N], const char *env,
                         std::string &err)
{
    std::vector<std::string> list;
    const std::string given = environment(env);
    if (!given.empty())
    {
        list.push_back(given);
    }
    else
    {
        const std::string dir = own_directory();
        for (const char *name : names)
        {
            if (!dir.empty())
                list.push_back(dir + name);
            list.push_back(name);
        }
    }
    for (const std::string &name : list)
    {
        if (uv_dlopen(name.c_str(), &lib) == 0)
            return true;
        if (err.empty())
        {
            err = uv_dlerror(&lib);
#ifdef _WIN32  // there the text ends a line and does not say which file
            err = name + ": " + err.substr(0, err.find_last_not_of("\r\n ") + 1);
#endif
        }
        uv_dlclose(&lib);
    }
    return false;
}

template <typename F> static bool symbol(uv_lib_t &lib, const char *name, F &f)
{
    void *p = nullptr;
    if (uv_dlsym(&lib, name, &p) != 0 || p == nullptr)
        return false;
    f = reinterpret_cast<F>(p);
    return true;
}

// The libraries are never unloaded: libiio may have threads of its own.
static bool load(IioApi &api, std::string &err)
{
    static uv_lib_t iio, ad9361;
    if (!open_library(iio, IIO_NAMES, "IQNET_LIBIIO", err))
        return false;
#define X(ret, name, args)                                                                        \
    if (!symbol(iio, "iio_" #name, api.name))                                                     \
    {                                                                                             \
        err = "this libiio has no iio_" #name " (version 0.x is needed)";                         \
        return false;                                                                             \
    }
    IQNET_IIO_FUNCTIONS(X)
#undef X
    std::string ignored;
    if (!open_library(ad9361, AD9361_NAMES, "IQNET_LIBAD9361", ignored) ||
        !symbol(ad9361, "ad9361_set_bb_rate", api.ad9361_set_bb_rate))
        logmsg(IQNET_LOG_WARNING,
               "libad9361 not found (%s): the AD9361 runs without its FIR "
               "filter and not below 2.083 MSPS",
               ignored.c_str());
    return true;
}

const IioApi *iio_api(std::string &err)
{
    static std::mutex mutex;
    static IioApi api;
    static bool loaded = false;
    std::lock_guard<std::mutex> lock(mutex);
    if (!loaded)
        loaded = load(api, err);  // tried again next time: the user may install it meanwhile
    return loaded ? &api : nullptr;
}

}  // namespace iqnet
