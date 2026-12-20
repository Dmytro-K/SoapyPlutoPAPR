// SPDX-License-Identifier: MIT
// The functions of libiio 0.x and libad9361 the core needs, as a table: filled at run time by
// iio_load.cpp (the C library) or at link time by iio_link.cpp (the SoapySDR module, the tests).
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

struct iio_context;
struct iio_device;
struct iio_channel;
struct iio_scan_context;
struct iio_context_info;

// ptrdiff_t stands for ssize_t, which Visual Studio does not have; it is the same type there as in
// iio.h
#define IQNET_IIO_FUNCTIONS(X)                                                                    \
    X(iio_context *, create_context_from_uri, (const char *))                                     \
    X(iio_context *, create_default_context, (void))                                              \
    X(void, context_destroy, (iio_context *))                                                     \
    X(const char *, context_get_attr_value, (const iio_context *, const char *))                  \
    X(iio_device *, context_find_device, (const iio_context *, const char *))                     \
    X(iio_channel *, device_find_channel, (const iio_device *, const char *, bool))               \
    X(const char *, channel_find_attr, (const iio_channel *, const char *))                       \
    X(ptrdiff_t, channel_attr_read, (const iio_channel *, const char *, char *, size_t))          \
    X(ptrdiff_t, channel_attr_write, (const iio_channel *, const char *, const char *))           \
    X(int, channel_attr_read_longlong, (const iio_channel *, const char *, long long *))          \
    X(int, channel_attr_write_longlong, (const iio_channel *, const char *, long long))           \
    X(int, channel_attr_write_bool, (const iio_channel *, const char *, bool))                    \
    X(iio_scan_context *, create_scan_context, (const char *, unsigned int))                      \
    X(void, scan_context_destroy, (iio_scan_context *))                                           \
    X(ptrdiff_t, scan_context_get_info_list, (iio_scan_context *, iio_context_info ***))          \
    X(void, context_info_list_free, (iio_context_info **))                                        \
    X(const char *, context_info_get_description, (const iio_context_info *))                     \
    X(const char *, context_info_get_uri, (const iio_context_info *))                             \
    X(void, strerror, (int, char *, size_t))

namespace iqnet
{

struct IioApi
{
#define X(ret, name, args) ret(*name) args = nullptr;
    IQNET_IIO_FUNCTIONS(X)
#undef X
    // libad9361, may be missing
    int (*ad9361_set_bb_rate)(iio_device *, unsigned long) = nullptr;
};

// The same table for every caller, loaded once. nullptr with the reason in err without libiio.
const IioApi *iio_api(std::string &err);

}  // namespace iqnet
