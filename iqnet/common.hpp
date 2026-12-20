// SPDX-License-Identifier: MIT
// What every part of the core uses: errors, log, directions. Nothing here knows SoapySDR.
#pragma once

#include "iqnet.h"

#include <stdexcept>
#include <string>

namespace iqnet
{

// the values of SOAPY_SDR_TX/RX and of IQNET_TX/RX, also an array index
enum Direction
{
    DIR_TX = IQNET_TX,
    DIR_RX = IQNET_RX
};

// Thrown by constructors and setters. Streaming calls return the IQNET_ERR_* instead.
class Error : public std::runtime_error
{
public:
    Error(const int code_, const std::string &text) : std::runtime_error(text), code(code_)
    {
    }
    const int code;
};

#if defined(__MINGW32__)
#define IQNET_PRINTF __attribute__((format(__MINGW_PRINTF_FORMAT, 2, 3)))
#elif defined(__GNUC__)
#define IQNET_PRINTF __attribute__((format(printf, 2, 3)))
#else
#define IQNET_PRINTF
#endif

// Level IQNET_LOG_*. One sink per copy of the core: the SoapySDR module and the C library have
// their own.
void logmsg(const int level, const char *format, ...) IQNET_PRINTF;
void set_log(const int level, const iqnet_log_fn fn, void *user);

// "" if it is not set. UTF-8, also on Windows.
std::string environment(const char *name);

}  // namespace iqnet
