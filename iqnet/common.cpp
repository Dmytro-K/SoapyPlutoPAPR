// SPDX-License-Identifier: MIT
#include "common.hpp"

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <mutex>
#include <uv.h>
#include <vector>

namespace iqnet
{

static std::mutex log_mutex;
static std::atomic<int> log_level(IQNET_LOG_WARNING);
static iqnet_log_fn log_fn = nullptr;
static void *log_user = nullptr;

void set_log(const int level, const iqnet_log_fn fn, void *user)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    log_level = level;
    log_fn = fn;
    log_user = user;
}

void logmsg(const int level, const char *format, ...)
{
    if (level > log_level)
        return;
    char text[1024];
    va_list args;
    va_start(args, format);
    vsnprintf(text, sizeof(text), format, args);
    va_end(args);

    std::lock_guard<std::mutex> lock(log_mutex);
    if (log_fn != nullptr)
        log_fn(level, text, log_user);
    else
        fprintf(stderr, "%s\n", text);
}

// getenv() of Windows knows only the code page of the user and a copy of the environment made by
// the C runtime
std::string environment(const char *name)
{
    std::vector<char> value(256);
    size_t size = value.size();
    int r = uv_os_getenv(name, value.data(), &size);
    if (r == UV_ENOBUFS)
    {
        value.resize(size);
        r = uv_os_getenv(name, value.data(), &size);
    }
    return r == 0 ? std::string(value.data(), size) : "";
}

}  // namespace iqnet
