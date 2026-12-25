// SPDX-License-Identifier: MIT
// The C interface (iqnet.h) on top of Radio, UdpRx and UdpTx. No exception leaves this file.
#include "iqnet.h"

#include "radio.hpp"
#include "rx.hpp"
#include "tx.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <new>
#include <vector>

using namespace iqnet;

static_assert(IQNET_FORMAT_CF32 == HOST_CF32 && IQNET_FORMAT_CS16 == HOST_CS16 &&
                  IQNET_FORMAT_CS12 == HOST_CS12 && IQNET_FORMAT_CS8 == HOST_CS8 &&
                  IQNET_WIRE_CS16 == WIRE_CS16 && IQNET_WIRE_CS12 == WIRE_CS12 &&
                  IQNET_WIRE_CS8 == WIRE_CS8 && IQNET_WIRE_AD8 == WIRE_AD8 &&
                  IQNET_WIRE_AD6 == WIRE_AD6,
              "values of iqnet.h");

// Sizes of version 1. They never change, also when a struct grows: a smaller struct_size is an
// error, a larger one belongs to a newer program.
static constexpr size_t V1_CONFIG = sizeof(void *) == 8 ? 48 : 40;
static constexpr size_t V1_CAPS = 32;
static constexpr size_t V1_STREAM = 24;
static constexpr size_t V1_INFO = 360;
static constexpr size_t V1_RX_STATS = 88;
static constexpr size_t V1_TX_STATS = 80;

static_assert(IQNET_API_VERSION != 1 ||
                  (sizeof(iqnet_config) == V1_CONFIG && sizeof(iqnet_caps) == V1_CAPS &&
                   sizeof(iqnet_stream_config) == V1_STREAM &&
                   sizeof(iqnet_device_info) == V1_INFO && sizeof(iqnet_rx_stats) == V1_RX_STATS &&
                   sizeof(iqnet_tx_stats) == V1_TX_STATS),
              "layout of version 1");

struct iqnet_device
{
    NetConfig net;
    Caps caps;
    std::unique_ptr<Radio> radio;  // null without libiio
    std::mutex rate_mutex;         // instead of the one of the radio, if there is none
    unsigned factors[2] = {1, 1};  // without a radio

    std::mutex control_mutex[2];  // start and stop of one direction
    std::mutex stream_mutex;      // the pointers, never held during I/O
    std::shared_ptr<UdpRx> rx;
    std::shared_ptr<UdpTx> tx;
    iqnet_tx_stats tx_last = {};  // of the stream stopped last, until the next start

    std::shared_ptr<UdpRx> get_rx()
    {
        std::lock_guard<std::mutex> lock(stream_mutex);
        return rx;
    }
    std::shared_ptr<UdpTx> get_tx()
    {
        std::lock_guard<std::mutex> lock(stream_mutex);
        return tx;
    }
    bool active(const Direction dir)
    {
        std::lock_guard<std::mutex> lock(stream_mutex);
        return dir == DIR_RX ? rx && rx->is_started() : tx && tx->is_started();
    }
    Radio &need_radio()
    {
        if (!radio)
            throw Error(IQNET_ERR_NOT_SUPPORTED, "the device is open without radio control");
        return *radio;
    }
};

struct iqnet_scan
{
    std::vector<std::pair<std::string, std::string>> found;  // uri, description
};

// plain memory: no destructor has to run when a thread or the library goes away
static thread_local char last_error[512];

static int fail(const int code, const char *text) noexcept
{
    snprintf(last_error, sizeof(last_error), "%s", text);
    return code;
}

template <typename F> static int guarded(const F &f) noexcept
{
    try
    {
        return f();
    }
    catch (const Error &e)
    {
        return fail(e.code, e.what());
    }
    catch (const std::bad_alloc &)
    {
        return fail(IQNET_ERR_INTERNAL, "out of memory");
    }
    catch (const std::exception &e)
    {
        return fail(IQNET_ERR_INTERNAL, e.what());
    }
    catch (...)
    {
        return fail(IQNET_ERR_INTERNAL, "unknown exception");
    }
}

static void need(const bool ok, const char *what)
{
    if (!ok)
        throw Error(IQNET_ERR_INVALID, std::string("invalid ") + what);
}

static Direction checked(const int direction)
{
    need(direction == IQNET_RX || direction == IQNET_TX, "direction");
    return direction == IQNET_RX ? DIR_RX : DIR_TX;
}

static int attribute(const Radio &radio, const int r, const char *what)
{
    if (r < 0)
        throw Error(IQNET_ERR_RADIO, std::string("cannot access ") + what +
                                         " of the AD9361: " + radio.error_text(r));
    return IQNET_OK;
}

// Streaming works without the radio, so what fails here is only reported
static void radio_on(Radio &radio, const Direction dir)
{
    const int port = radio.select_port(dir);
    const int lo = radio.power_lo(dir, true);
    if (port < 0 || lo < 0)
        logmsg(IQNET_LOG_WARNING, "iqnet: cannot turn on the %s of the AD9361: %s",
               dir == DIR_RX ? "receiver" : "transmitter",
               radio.error_text(port < 0 ? port : lo).c_str());
}

/**
 * Start a stream with the radio on. After a failure the local oscillator is off again if it was
 * off before. A busy board belongs to another program, which needs it on and may have turned it on
 * only after we looked.
 */
template <typename F>
static void start_with_radio(Radio *const radio, const Direction dir, const F &start)
{
    const bool was_on = radio != nullptr && radio->lo_is_on(dir);
    if (radio != nullptr)
        radio_on(*radio, dir);
    bool busy = false;
    try
    {
        try
        {
            start();
        }
        catch (const Error &e)
        {
            busy = e.code == IQNET_ERR_BUSY;
            throw;
        }
    }
    catch (...)
    {
        if (radio != nullptr && !busy && !was_on)
            radio->power_lo(dir, false);
        throw;
    }
}

// A struct of the caller, which may be older or newer than this library. What an older caller
// does not know is 0; a newer one must leave unknown members 0, or it would be ignored silently.
template <typename T> static T read_struct(const T *in, const size_t v1)
{
    T out;
    memset(&out, 0, sizeof(out));
    if (in == nullptr)
        return out;
    const size_t size = in->struct_size;
    need(size >= v1 && size <= 4096, "struct_size");
    for (size_t k = sizeof(T); k < size; k++)
        if (reinterpret_cast<const unsigned char *>(in)[k] != 0)
            throw Error(IQNET_ERR_NOT_SUPPORTED, "the iqnet library is too old for this program");
    memcpy(&out, in, std::min(size, sizeof(T)));
    return out;
}

template <typename T> static void write_struct(T *out, T &value, const size_t v1)
{
    need(out != nullptr && out->struct_size >= v1 && out->struct_size <= 4096, "struct_size");
    const uint32_t size = out->struct_size;
    memset(out, 0, size);
    value.struct_size = size;
    memcpy(out, &value, std::min<size_t>(size, sizeof(T)));
}

static int64_t timeout_us(const int32_t ms)
{
    return ms < 0 ? INT64_MAX : int64_t(ms) * 1000;
}

uint32_t iqnet_api_version(void)
{
    return IQNET_API_VERSION;
}

const char *iqnet_strerror(const int error)
{
    switch (error)
    {
        case IQNET_ERR_TIMEOUT:
            return "timeout";
        case IQNET_ERR_STREAM:
            return "stream error";
        case IQNET_ERR_OVERFLOW:
            return "overflow";
        case IQNET_ERR_NOT_SUPPORTED:
            return "not supported";
        case IQNET_ERR_UNDERFLOW:
            return "underflow";
        case IQNET_ERR_INVALID:
            return "invalid argument";
        case IQNET_ERR_CONNECT:
            return "cannot connect";
        case IQNET_ERR_BOARD:
            return "refused by the board";
        case IQNET_ERR_BUSY:
            return "busy";
        case IQNET_ERR_NO_LIBIIO:
            return "libiio not found";
        case IQNET_ERR_RADIO:
            return "radio control failed";
        default:
            return error >= 0 ? "ok" : "internal error";
    }
}

const char *iqnet_last_error(void)
{
    return last_error;
}

void iqnet_set_log(const int level, const iqnet_log_fn fn, void *user)
{
    set_log(level, fn, user);
}

// ------------------------------------------------------------------ finding and opening

int iqnet_scan_create(iqnet_scan **scan)
{
    return guarded([&] {
        need(scan != nullptr, "scan");
        *scan = nullptr;
        std::string err;
        const IioApi *api = iio_api(err);
        if (api == nullptr)
            throw Error(IQNET_ERR_NO_LIBIIO, "cannot load libiio: " + err);
        std::unique_ptr<iqnet_scan> result(new iqnet_scan);
        ptrdiff_t r = -EIO;
        if (iio_scan_context *const ctx = api->create_scan_context("ip", 0))
        {
            iio_context_info **list = nullptr;
            r = api->scan_context_get_info_list(ctx, &list);
            for (ptrdiff_t k = 0; k < r; k++)
                result->found.emplace_back(api->context_info_get_uri(list[k]),
                                           api->context_info_get_description(list[k]));
            if (r >= 0)
                api->context_info_list_free(list);
            api->scan_context_destroy(ctx);
        }
        if (r == -ENODEV)
            throw Error(IQNET_ERR_NOT_SUPPORTED, "this libiio cannot search the network");
        if (r < 0)  // no errno if it comes from avahi, so there is no text for it
            throw Error(IQNET_ERR_RADIO, "cannot search the network (libiio error " +
                                             std::to_string(r) +
                                             "); on Linux avahi-daemon must run");
        const int n = int(result->found.size());
        *scan = result.release();
        return n;
    });
}

int iqnet_scan_get(const iqnet_scan *scan, const uint32_t index, iqnet_device_info *info)
{
    return guarded([&] {
        need(scan != nullptr && index < scan->found.size(), "index");
        iqnet_device_info out = {};
        const std::string &uri = scan->found[index].first;
        snprintf(out.uri, sizeof(out.uri), "%s", uri.c_str());
        snprintf(out.host, sizeof(out.host), "%s", host_from_uri(uri).c_str());
        snprintf(out.label, sizeof(out.label), "%s", scan->found[index].second.c_str());
        write_struct(info, out, V1_INFO);
        return IQNET_OK;
    });
}

void iqnet_scan_free(iqnet_scan *scan)
{
    delete scan;
}

int iqnet_open(const iqnet_config *config, iqnet_device **device)
{
    return guarded([&] {
        need(device != nullptr && config != nullptr, "argument");
        *device = nullptr;
        const iqnet_config c = read_struct(config, V1_CONFIG);
        need(c.ctrl_port <= 65535 && c.rx_port <= 65535, "port");
        need(c.payload % IQNET_BURST == 0 && c.payload <= IQNET_MAX_PAYLOAD, "payload");
        need((c.flags & ~7u) == 0, "flags");
        need(c.connect_timeout_ms <= uint32_t(INT_MAX), "connect_timeout_ms");

        std::unique_ptr<iqnet_device> d(new iqnet_device);
        std::string uri = c.uri != nullptr ? c.uri : "";
        d->net.pl = true;
        d->net.host = c.host != nullptr ? c.host : "";
        if (d->net.host.empty())
            d->net.host = host_from_uri(uri);
        if (uri.empty() && !d->net.host.empty())
            uri = "ip:" + d->net.host;
        if (c.ctrl_port != 0)
            d->net.ctrl_port = uint16_t(c.ctrl_port);
        if ((c.flags & IQNET_OPEN_RX_ANY_PORT) != 0)
            d->net.udp_port = 0;
        else if (c.rx_port != 0)
            d->net.udp_port = uint16_t(c.rx_port);
        if (c.rcvbuf != 0)
            d->net.rcvbuf = c.rcvbuf;
        d->net.payload = c.payload;
        d->net.tx_start_level = c.tx_start_level;
        if (c.connect_timeout_ms != 0)
            d->net.connect_timeout_ms = int(c.connect_timeout_ms);

        // the board first: it answers or fails in a known time, libiio does not
        const auto ask_board = [&] {
            std::string err;
            if (!query_caps(d->net, d->caps, err))
                throw Error(IQNET_ERR_CONNECT, err);
        };
        const bool address_known = !d->net.host.empty();
        if (address_known)
            ask_board();

        if ((c.flags & IQNET_OPEN_NO_RADIO) == 0)
        {
            try
            {
                d->radio.reset(new Radio(uri));
            }
            catch (const Error &e)
            {
                if ((c.flags & IQNET_OPEN_RADIO_OPTIONAL) == 0)
                    throw;
                logmsg(IQNET_LOG_WARNING, "no radio control: %s", e.what());
            }
        }
        if (!address_known)
        {
            if (d->radio)
                d->net.host = d->radio->address();
            need(!d->net.host.empty(), "host: the address of the board is needed");
            ask_board();
        }
        if (d->radio)
        {
            d->radio->offer_factor(DIR_RX, d->caps.decim > 1);
            d->radio->offer_factor(DIR_TX, d->caps.interp > 1);
        }
        *device = d.release();
        return IQNET_OK;
    });
}

void iqnet_close(iqnet_device *device)
{
    if (device == nullptr)
        return;
    iqnet_rx_stop(device);
    iqnet_tx_stop(device, IQNET_TX_STOP_NOW);
    delete device;
}

int iqnet_get_caps(iqnet_device *device, iqnet_caps *caps)
{
    return guarded([&] {
        need(device != nullptr, "device");
        iqnet_caps out = {};
        out.radio = device->radio != nullptr;
        out.rx = device->caps.pl;
        out.tx = device->caps.tx;
        out.max_decim = device->caps.decim;
        out.max_interp = device->caps.interp;
        out.channels = device->caps.channels;
        out.adlns = device->caps.adlns;
        write_struct(caps, out, V1_CAPS);
        return IQNET_OK;
    });
}

// ------------------------------------------------------------------ radio

int iqnet_set_frequency(iqnet_device *device, const int direction, const double hz)
{
    return guarded([&] {
        need(device != nullptr, "device");
        Radio &radio = device->need_radio();
        return attribute(radio, radio.set_frequency(checked(direction), hz), "frequency");
    });
}

int iqnet_get_frequency(iqnet_device *device, const int direction, double *hz)
{
    return guarded([&] {
        need(device != nullptr && hz != nullptr, "argument");
        const Radio &radio = device->need_radio();
        return attribute(radio, radio.get_frequency(checked(direction), *hz), "frequency");
    });
}

int iqnet_set_gain(iqnet_device *device, const int direction, const int channel, const double db)
{
    return guarded([&] {
        need(device != nullptr && channel >= 0, "argument");
        Radio &radio = device->need_radio();
        return attribute(radio, radio.set_gain(checked(direction), size_t(channel), db), "gain");
    });
}

int iqnet_get_gain(iqnet_device *device, const int direction, const int channel, double *db)
{
    return guarded([&] {
        need(device != nullptr && channel >= 0 && db != nullptr, "argument");
        const Radio &radio = device->need_radio();
        return attribute(radio, radio.get_gain(checked(direction), size_t(channel), *db), "gain");
    });
}

int iqnet_set_agc(iqnet_device *device, const int channel, const int mode)
{
    return guarded([&] {
        need(device != nullptr && channel >= 0, "argument");
        Radio &radio = device->need_radio();
        return attribute(radio, radio.set_agc(size_t(channel), mode), "gain control");
    });
}

int iqnet_get_agc(iqnet_device *device, const int channel, int *mode)
{
    return guarded([&] {
        need(device != nullptr && channel >= 0 && mode != nullptr, "argument");
        const Radio &radio = device->need_radio();
        return attribute(radio, radio.get_agc(size_t(channel), *mode), "gain control");
    });
}

int iqnet_set_bandwidth(iqnet_device *device, const int direction, const double hz)
{
    return guarded([&] {
        need(device != nullptr, "device");
        Radio &radio = device->need_radio();
        return attribute(radio, radio.set_bandwidth(checked(direction), hz), "bandwidth");
    });
}

int iqnet_get_bandwidth(iqnet_device *device, const int direction, double *hz)
{
    return guarded([&] {
        need(device != nullptr && hz != nullptr, "argument");
        const Radio &radio = device->need_radio();
        return attribute(radio, radio.get_bandwidth(checked(direction), *hz), "bandwidth");
    });
}

int iqnet_set_rate(iqnet_device *device, const int direction, const double rate)
{
    return guarded([&] {
        need(device != nullptr, "device");
        Radio &radio = device->need_radio();
        return attribute(radio, radio.set_rate(radio.lock_rates(), checked(direction), rate),
                         "sample rate");
    });
}

int iqnet_get_rate(iqnet_device *device, const int direction, double *rate)
{
    return guarded([&] {
        need(device != nullptr && rate != nullptr, "argument");
        const Radio &radio = device->need_radio();
        *rate = radio.rate(checked(direction));
        return attribute(radio, *rate > 0.0 ? 0 : -EIO, "sample rate");
    });
}

static unsigned max_factor(const iqnet_device &device, const Direction dir)
{
    return dir == DIR_RX ? device.caps.decim : device.caps.interp;
}

static Radio::RateLock lock_rates(iqnet_device &device)
{
    return device.radio ? device.radio->lock_rates() : Radio::RateLock(device.rate_mutex);
}

int iqnet_set_factor(iqnet_device *device, const int direction, const uint32_t factor)
{
    return guarded([&] {
        need(device != nullptr, "device");
        const Direction dir = checked(direction);
        need(factor == 1 || factor == 2 || factor == 4 || factor == 8, "factor: 1, 2, 4 or 8");
        if (factor > max_factor(*device, dir))
            throw Error(IQNET_ERR_NOT_SUPPORTED, std::string(factor_name(dir)) +
                                                     " of the board is limited to " +
                                                     std::to_string(max_factor(*device, dir)));
        const Radio::RateLock lock = lock_rates(*device);
        if (device->active(dir))
            throw Error(IQNET_ERR_BUSY, std::string(factor_name(dir)) +
                                            " cannot be changed while the stream is active");
        if (device->radio)
            return attribute(*device->radio, device->radio->set_factor(lock, dir, factor),
                             "sample rate");
        device->factors[dir] = factor;
        return IQNET_OK;
    });
}

int iqnet_get_factor(iqnet_device *device, const int direction, uint32_t *factor)
{
    return guarded([&] {
        need(device != nullptr && factor != nullptr, "argument");
        const Direction dir = checked(direction);
        *factor = device->radio ? device->radio->factor(dir) : device->factors[dir];
        return IQNET_OK;
    });
}

int iqnet_set_rate_auto(iqnet_device *device, const int direction, const double rate)
{
    return guarded([&] {
        need(device != nullptr, "device");
        const Direction dir = checked(direction);
        Radio &radio = device->need_radio();
        const Radio::RateLock lock = radio.lock_rates();
        return attribute(radio,
                         device->active(dir)
                             ? radio.set_rate(lock, dir, rate)
                             : radio.set_rate_auto(lock, dir, rate, max_factor(*device, dir)),
                         "sample rate");
    });
}

int iqnet_get_range(iqnet_device *device, const int direction, const int what, double *min,
                    double *max)
{
    return guarded([&] {
        need(device != nullptr && min != nullptr && max != nullptr, "argument");
        const Direction dir = checked(direction);
        switch (what)
        {
            case IQNET_RANGE_FREQUENCY:
                *min = 46e6;
                *max = 6e9;
                break;
            case IQNET_RANGE_GAIN:
                *min = 0.0;
                *max = dir == DIR_RX ? 71.0 : 89.0;
                break;
            case IQNET_RANGE_BANDWIDTH:
                device->need_radio().bandwidth_range(dir, *min, *max);
                break;
            case IQNET_RANGE_RATE:
                device->need_radio().rate_range(dir, *min, *max);
                break;
            case IQNET_RANGE_RATE_AUTO:
                *min = device->need_radio().min_phy_rate() / max_factor(*device, dir);
                *max = MAX_PHY_RATE;
                break;
            default:
                throw Error(IQNET_ERR_INVALID, "invalid range");
        }
        return IQNET_OK;
    });
}

// ------------------------------------------------------------------ streams

static iqnet_stream_config stream_config(const iqnet_device &device,
                                         const iqnet_stream_config *config)
{
    iqnet_stream_config c = read_struct(config, V1_STREAM);
    if (c.channels == 0)
        c.channels = IQNET_CHANNEL_A;
    need(c.format <= IQNET_FORMAT_CS8, "format");
    need(c.wire <= IQNET_WIRE_AD6, "wire format");
    need(c.channels <= IQNET_CHANNEL_AB, "channels");
    need((c.flags & ~IQNET_STREAM_CS16_FULL) == 0, "flags");
    if (c.channels != IQNET_CHANNEL_A && device.caps.channels < 2)
        throw Error(IQNET_ERR_NOT_SUPPORTED, "the board streams channel A only");
    if ((c.wire == IQNET_WIRE_AD8 || c.wire == IQNET_WIRE_AD6) && !device.caps.adlns)
        throw Error(IQNET_ERR_NOT_SUPPORTED, "the bitstream of the board has no ADLNS codec");
    return c;
}

// The lock of the rates is held: the rate cannot change before the stream runs.
static WireFormat wire_format(const iqnet_device &device, const iqnet_stream_config &c,
                              const Direction dir)
{
    if (c.wire != IQNET_WIRE_AUTO)
        return WireFormat(c.wire);
    return choose_wire(device.net, device.radio ? device.radio->rate(dir) : 0.0,
                       mask_channels(c.channels), device.caps.adlns);
}

int iqnet_rx_start(iqnet_device *device, const iqnet_stream_config *config)
{
    return guarded([&] {
        need(device != nullptr, "device");
        const iqnet_stream_config c = stream_config(*device, config);
        if (!device->caps.pl)
            throw Error(IQNET_ERR_NOT_SUPPORTED, "the board has no RX streamer in the PL");
        std::lock_guard<std::mutex> control(device->control_mutex[DIR_RX]);
        if (device->get_rx())
            throw Error(IQNET_ERR_BUSY, "RX is running already");
        // the factor must not change between here and the stream being active
        const Radio::RateLock rates = lock_rates(*device);
        const bool full = c.format == IQNET_FORMAT_CS16 && (c.flags & IQNET_STREAM_CS16_FULL) != 0;
        const std::shared_ptr<UdpRx> rx =
            std::make_shared<UdpRx>(device->net, full ? HOST_CS16_FULL : HostFormat(c.format),
                                    wire_format(*device, c, DIR_RX), c.channels);
        start_with_radio(device->radio.get(), DIR_RX, [&] {
            rx->start(device->radio ? device->radio->factor(DIR_RX) : device->factors[DIR_RX]);
        });
        std::lock_guard<std::mutex> lock(device->stream_mutex);
        device->rx = rx;
        return IQNET_OK;
    });
}

int iqnet_rx_read(iqnet_device *device, void *const *buffers, const uint32_t samples,
                  const uint32_t min_samples, const int32_t timeout_ms)
{
    if (device == nullptr || buffers == nullptr)
        return fail(IQNET_ERR_INVALID, "invalid argument");
    return guarded([&] {
        const std::shared_ptr<UdpRx> rx = device->get_rx();
        if (!rx)
            return fail(IQNET_ERR_STREAM, "RX is not running");
        const int r = rx->recv(buffers, std::min<uint32_t>(samples, INT_MAX), min_samples,
                               timeout_us(timeout_ms));
        if (r == IQNET_ERR_STREAM)
            return fail(r, "the board ended the stream");
        if (r == 0 && samples != 0)  // stopped meanwhile
            return fail(IQNET_ERR_STREAM, "RX is not running");
        return r;
    });
}

int iqnet_rx_stop(iqnet_device *device)
{
    return guarded([&] {
        need(device != nullptr, "device");
        std::lock_guard<std::mutex> control(device->control_mutex[DIR_RX]);
        const std::shared_ptr<UdpRx> rx = device->get_rx();
        if (!rx)
            return IQNET_OK;
        rx->close();
        {
            std::lock_guard<std::mutex> lock(device->stream_mutex);
            device->rx.reset();
        }
        if (device->radio)
            device->radio->power_lo(DIR_RX, false);
        return IQNET_OK;
    });
}

int iqnet_rx_get_stats(iqnet_device *device, iqnet_rx_stats *stats)
{
    return guarded([&] {
        need(device != nullptr, "device");
        iqnet_rx_stats out = {};
        if (const std::shared_ptr<UdpRx> rx = device->get_rx())
        {
            const RxStats s = rx->stats();
            out.running = rx->is_started() && !rx->is_ended();
            out.wire = rx->wire_format();
            out.datagrams = s.datagrams;
            out.bytes = s.bytes;
            out.gaps = s.gaps;
            out.lost_datagrams = s.lost_datagrams;
            out.lost_bytes = s.lost_bytes;
            out.board_lost_bytes = s.board_lost_bytes;
            out.last_gap = s.last_gap;
            out.late = s.late;
            out.bad = s.bad + s.foreign;
        }
        write_struct(stats, out, V1_RX_STATS);
        return IQNET_OK;
    });
}

int iqnet_tx_start(iqnet_device *device, const iqnet_stream_config *config)
{
    return guarded([&] {
        need(device != nullptr, "device");
        const iqnet_stream_config c = stream_config(*device, config);
        if (!device->caps.tx)
            throw Error(IQNET_ERR_NOT_SUPPORTED, "the board has no TX streamer in the PL");
        std::lock_guard<std::mutex> control(device->control_mutex[DIR_TX]);
        if (device->get_tx())
            throw Error(IQNET_ERR_BUSY, "TX is running already");
        const Radio::RateLock rates = lock_rates(*device);
        const std::shared_ptr<UdpTx> tx = std::make_shared<UdpTx>(
            device->net, HostFormat(c.format), wire_format(*device, c, DIR_TX), c.channels);
        start_with_radio(device->radio.get(), DIR_TX, [&] {
            tx->start(device->radio ? device->radio->factor(DIR_TX) : device->factors[DIR_TX]);
        });
        std::lock_guard<std::mutex> lock(device->stream_mutex);
        device->tx = tx;
        device->tx_last = iqnet_tx_stats();
        return IQNET_OK;
    });
}

int iqnet_tx_write(iqnet_device *device, const void *const *buffers, const uint32_t samples,
                   const uint32_t flags, const int32_t timeout_ms)
{
    if (device == nullptr || (buffers == nullptr && samples != 0) ||
        (flags & ~IQNET_TX_END_BURST) != 0)
        return fail(IQNET_ERR_INVALID, "invalid argument");
    return guarded([&] {
        const std::shared_ptr<UdpTx> tx = device->get_tx();
        if (!tx)
            return fail(IQNET_ERR_STREAM, "TX is not running");
        const int r = tx->send(buffers, std::min<uint32_t>(samples, INT_MAX),
                               (flags & IQNET_TX_END_BURST) != 0, timeout_us(timeout_ms));
        if (r == IQNET_ERR_STREAM)
            return fail(r, "the board ended the stream, or sending failed");
        return r;
    });
}

int iqnet_tx_wait_event(iqnet_device *device, const int32_t timeout_ms)
{
    return guarded([&] {
        need(device != nullptr, "device");
        const std::shared_ptr<UdpTx> tx = device->get_tx();
        if (!tx)
            return fail(IQNET_ERR_STREAM, "TX is not running");
        const int r = tx->wait_status(timeout_us(timeout_ms));
        if (r == IQNET_ERR_TIMEOUT && tx->is_ended())
            return fail(IQNET_ERR_STREAM, "the board ended the stream");
        return r;
    });
}

static iqnet_tx_stats tx_stats_of(UdpTx &tx)
{
    iqnet_tx_stats out = {};
    const TxStats s = tx.stats();
    out.running = tx.is_started() && !tx.is_ended();
    out.wire = tx.wire_format();
    out.datagrams = s.datagrams;
    out.sent = s.sent;
    out.consumed = s.consumed;
    out.underflows = s.underflows;
    out.gaps = s.gaps;
    out.late = s.late;
    out.drops = s.drops;
    out.bad = s.bad;
    return out;
}

int iqnet_tx_stop(iqnet_device *device, const uint32_t flags)
{
    return guarded([&] {
        need(device != nullptr, "device");
        std::lock_guard<std::mutex> control(device->control_mutex[DIR_TX]);
        const std::shared_ptr<UdpTx> tx = device->get_tx();
        if (!tx)
            return IQNET_OK;
        tx->stop((flags & IQNET_TX_STOP_NOW) == 0);
        {
            const iqnet_tx_stats last = tx_stats_of(*tx);  // with the final report of the board
            std::lock_guard<std::mutex> lock(device->stream_mutex);
            device->tx.reset();
            device->tx_last = last;
        }
        if (device->radio)
            device->radio->power_lo(DIR_TX, false);
        return IQNET_OK;
    });
}

int iqnet_tx_get_stats(iqnet_device *device, iqnet_tx_stats *stats)
{
    return guarded([&] {
        need(device != nullptr, "device");
        iqnet_tx_stats out = {};
        if (const std::shared_ptr<UdpTx> tx = device->get_tx())
            out = tx_stats_of(*tx);
        else
        {
            std::lock_guard<std::mutex> lock(device->stream_mutex);
            out = device->tx_last;
        }
        write_struct(stats, out, V1_TX_STATS);
        return IQNET_OK;
    });
}

int iqnet_get_block(iqnet_device *device, const int direction)
{
    return guarded([&] {
        need(device != nullptr, "device");
        if (checked(direction) == DIR_RX)
        {
            const std::shared_ptr<UdpRx> rx = device->get_rx();
            return rx ? int(rx->mtu()) : fail(IQNET_ERR_STREAM, "RX is not running");
        }
        const std::shared_ptr<UdpTx> tx = device->get_tx();
        return tx ? int(tx->mtu()) : fail(IQNET_ERR_STREAM, "TX is not running");
    });
}
