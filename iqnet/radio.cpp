// SPDX-License-Identifier: MIT
#include "radio.hpp"

#include "convert.hpp"
#include "net.hpp"

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <sstream>

namespace iqnet
{

const char *factor_name(const Direction dir)
{
    return dir == DIR_RX ? "decimation" : "interpolation";
}

static Direction opposite(const Direction dir)
{
    return dir == DIR_RX ? DIR_TX : DIR_RX;
}

static std::mutex contexts_mutex;

void SharedContext::open(const IioApi &api, const std::string &uri)
{
    static std::map<std::string, std::weak_ptr<iio_context>> contexts;
    std::lock_guard<std::mutex> lock(contexts_mutex);
    ctx = contexts[uri].lock();
    if (ctx)
        return;
    iio_context *const c = uri.empty() ? api.create_default_context()
                                       : api.create_context_from_uri(ipv4_uri(uri).c_str());
    if (c == nullptr)
        throw Error(IQNET_ERR_CONNECT, "no device context found");
    ctx.reset(c, api.context_destroy);
    contexts[uri] = ctx;
}

SharedContext::~SharedContext()
{
    // A pointer that nobody owns any more does not mean that the context is closed already. So the
    // last owner goes while open() cannot look.
    std::lock_guard<std::mutex> lock(contexts_mutex);
    ctx.reset();
}

Radio::Radio(const std::string &uri)
{
    std::string err;
    api = iio_api(err);
    if (api == nullptr)
        throw Error(IQNET_ERR_NO_LIBIIO, "cannot load libiio: " + err);
    for (std::atomic<unsigned> &factor : factors)
        factor = 1;

    ctx.open(*api, uri);
    phy = api->context_find_device(ctx.get(), "ad9361-phy");
    ports[DIR_RX] = api->context_find_device(ctx.get(), "cf-ad9361-lpc");
    ports[DIR_TX] = api->context_find_device(ctx.get(), "cf-ad9361-dds-core-lpc");
    if (phy == nullptr || ports[DIR_RX] == nullptr || ports[DIR_TX] == nullptr)
        throw Error(IQNET_ERR_NOT_SUPPORTED, "no device found in this context");

    for (const Direction dir : {DIR_TX, DIR_RX})
    {
        char buf[128];

        // "[min step max]"; the numbers of the kernel driver, if it does not tell
        min_bandwidth[dir] = 200e3;
        max_bandwidth[dir] = dir == DIR_RX ? 56e6 : 40e6;
        long long min = 0, step = 0, max = 0;
        if (api->channel_attr_read(phy_channel(dir, 0), "rf_bandwidth_available", buf,
                                   sizeof(buf)) > 0 &&
            sscanf(buf, "[%lld %lld %lld]", &min, &step, &max) == 3 && min > 0 && max > min)
        {
            min_bandwidth[dir] = double(min);
            max_bandwidth[dir] = double(max);
        }

        // the attribute is there in any case, but reading it fails in a design without the
        // filters
        const iio_channel *chn = api->device_find_channel(ports[dir], "voltage0", dir == DIR_TX);
        kernel_x8[dir] =
            chn != nullptr && api->channel_find_attr(chn, "sampling_frequency_available") &&
            api->channel_attr_read(chn, "sampling_frequency_available", buf, sizeof(buf)) > 0;
    }
}

Radio::~Radio()
{
    // leave the old x8 filters off for the next user
    for (const Direction dir : {DIR_RX, DIR_TX})
    {
        long long phy_rate = 0;
        if (kernel_x8_used[dir] && api->channel_attr_read_longlong(
                                       api->device_find_channel(phy, "voltage0", dir == DIR_TX),
                                       "sampling_frequency", &phy_rate) == 0)
            api->channel_attr_write_longlong(
                api->device_find_channel(ports[dir], "voltage0", dir == DIR_TX),
                "sampling_frequency", phy_rate);
    }
}

std::string Radio::address() const
{
    const char *ip = api->context_get_attr_value(ctx.get(), "ip,ip-addr");
    return ip != nullptr ? ip : "";
}

// The data port has an I and a Q channel per RF channel. In 1R1T mode there is one pair.
size_t Radio::channels(const Direction dir) const
{
    return api->device_find_channel(ports[dir], "voltage2", dir == DIR_TX) != nullptr ? 2 : 1;
}

iio_channel *Radio::phy_channel(const Direction dir, const size_t channel) const
{
    iio_channel *const chn =
        channel < channels(dir)
            ? api->device_find_channel(phy, channel == 0 ? "voltage0" : "voltage1", dir == DIR_TX)
            : nullptr;
    if (chn == nullptr)
        throw Error(IQNET_ERR_INVALID, "the device has no channel " + std::to_string(channel));
    return chn;
}

static const char *lo_channel(const Direction dir)
{
    return dir == DIR_RX ? "altvoltage0" : "altvoltage1";
}

// the attribute is 0 at full power and -89 at least
static constexpr double TX_GAIN_OFFSET = 89.0;

// libiio may use another C runtime with other numbers than this library
std::string Radio::error_text(const int error) const
{
    char text[256] = "";
    api->strerror(-error, text, sizeof(text));
    return text;
}

void Radio::set_defaults()
{
    select_port(DIR_RX);
    for (size_t channel = 0; channel < channels(DIR_RX); channel++)
        set_agc(channel, IQNET_AGC_OFF);
    select_port(DIR_TX);
}

int Radio::select_port(const Direction dir)
{
    return set_antenna(dir, dir == DIR_RX ? "A_BALANCED" : "A");
}

int Radio::set_antenna(const Direction dir, const char *name)
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    const ptrdiff_t r = api->channel_attr_write(phy_channel(dir, 0), "rf_port_select", name);
    return r < 0 ? int(r) : 0;
}

int Radio::set_frequency(const Direction dir, const double hz)
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    return api->channel_attr_write_longlong(api->device_find_channel(phy, lo_channel(dir), true),
                                            "frequency", (long long)hz);
}

int Radio::get_frequency(const Direction dir, double &hz) const
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    long long v = 0;
    const int r = api->channel_attr_read_longlong(
        api->device_find_channel(phy, lo_channel(dir), true), "frequency", &v);
    hz = r == 0 ? double(v) : 0.0;
    return r;
}

int Radio::power_lo(const Direction dir, const bool on)
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    return api->channel_attr_write_bool(api->device_find_channel(phy, lo_channel(dir), true),
                                        "powerdown", !on);
}

bool Radio::lo_is_on(const Direction dir) const
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    long long off = 1;
    return api->channel_attr_read_longlong(api->device_find_channel(phy, lo_channel(dir), true),
                                           "powerdown", &off) == 0 &&
           off == 0;
}

// attr_mutex is held
int Radio::write_bandwidth(const Direction dir, const double hz)
{
    const double limited = std::min(std::max(hz, min_bandwidth[dir]), max_bandwidth[dir]);
    return api->channel_attr_write_longlong(phy_channel(dir, 0), "rf_bandwidth",
                                            (long long)std::round(limited));
}

int Radio::set_bandwidth(const Direction dir, const double hz)
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    auto_bandwidth[dir] = !(hz > 0.0);
    // a change of the rate in another thread comes here after it: follow_rates()
    const double wanted = auto_bandwidth[dir] ? rate(dir) : hz;
    return wanted > 0.0 ? write_bandwidth(dir, wanted) : -EIO;
}

// After every change of a rate, which is the rate of both directions.
void Radio::follow_rates()
{
    for (const Direction dir : {DIR_TX, DIR_RX})
    {
        std::lock_guard<std::mutex> lock(attr_mutex[dir]);
        const double now = auto_bandwidth[dir] ? rate(dir) : 0.0;
        if (now > 0.0 && write_bandwidth(dir, now) != 0)
            logmsg(IQNET_LOG_WARNING, "cannot adapt the %s bandwidth to the sample rate",
                   dir == DIR_RX ? "RX" : "TX");
    }
}

void Radio::bandwidth_range(const Direction dir, double &min, double &max) const
{
    min = min_bandwidth[dir];
    max = max_bandwidth[dir];
}

int Radio::get_bandwidth(const Direction dir, double &hz) const
{
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    long long v = 0;
    const int r = api->channel_attr_read_longlong(phy_channel(dir, 0), "rf_bandwidth", &v);
    hz = r == 0 ? double(v) : 0.0;
    return r;
}

int Radio::set_gain(const Direction dir, const size_t channel, const double db)
{
    iio_channel *const chn = phy_channel(dir, channel);
    const long long v = (long long)db - (dir == DIR_TX ? (long long)TX_GAIN_OFFSET : 0);
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    return api->channel_attr_write_longlong(chn, "hardwaregain", v);
}

int Radio::get_gain(const Direction dir, const size_t channel, double &db) const
{
    const iio_channel *const chn = phy_channel(dir, channel);
    std::lock_guard<std::mutex> lock(attr_mutex[dir]);
    long long v = 0;
    const int r = api->channel_attr_read_longlong(chn, "hardwaregain", &v);
    db = r == 0 ? double(v) + (dir == DIR_TX ? TX_GAIN_OFFSET : 0.0) : 0.0;
    return r;
}

static const char *const AGC_MODES[] = {"manual", "slow_attack", "fast_attack", "hybrid"};

int Radio::set_agc(const size_t channel, const int mode)
{
    if (mode < IQNET_AGC_OFF || mode > IQNET_AGC_HYBRID)
        throw Error(IQNET_ERR_INVALID, "invalid AGC mode " + std::to_string(mode));
    iio_channel *const chn = phy_channel(DIR_RX, channel);
    std::lock_guard<std::mutex> lock(attr_mutex[DIR_RX]);
    const ptrdiff_t r = api->channel_attr_write(chn, "gain_control_mode", AGC_MODES[mode]);
    return r < 0 ? int(r) : 0;
}

int Radio::get_agc(const size_t channel, int &mode) const
{
    const iio_channel *const chn = phy_channel(DIR_RX, channel);
    char text[64] = "";
    std::lock_guard<std::mutex> lock(attr_mutex[DIR_RX]);
    const ptrdiff_t r = api->channel_attr_read(chn, "gain_control_mode", text, sizeof(text) - 1);
    if (r < 0)
        return int(r);
    const std::string name(text, strcspn(text, " \r\n"));
    for (int k = IQNET_AGC_OFF; k <= IQNET_AGC_HYBRID; k++)
    {
        if (name == AGC_MODES[k])
        {
            mode = k;
            return 0;
        }
    }
    return -EINVAL;
}

// ------------------------------------------------------------ sample rate

double Radio::min_phy_rate() const
{
    // below 25e6/12 the AD9361 needs its x4 FIR, which libad9361 loads
    return api->ad9361_set_bb_rate != nullptr ? 25e6 / 48 : 25e6 / 12;
}

Radio::RateLock Radio::lock_rates()
{
    return RateLock(rate_mutex);
}

// The AD9361 rate for `rate` samples per second on the host, and whether the x8 filters of old
// designs are needed for it. Returns what is wrong with the rate, or an empty string.
std::string Radio::plan(const Direction dir, const double rate, const unsigned factor,
                        long long &phy_rate, bool &x8) const
{
    const double wanted = rate * factor;
    const double min = min_phy_rate();
    std::ostringstream msg;
    msg << "sample rate " << rate / 1e6 << " MSPS with " << factor_name(dir) << "=" << factor;
    const std::string hint = factor_offered[dir] ? std::string("; to change both, set ") +
                                                       factor_name(dir) + " first, then the rate"
                                                 : "";

    if (!(wanted > 0.0) || std::round(wanted) > MAX_PHY_RATE)
    {
        msg << " needs the AD9361 at " << wanted / 1e6 << " MSPS; it supports at most "
            << MAX_PHY_RATE / 1e6 << hint;
        return msg.str();
    }

    // the driver truncates what it reports: a rate that was read may be just below the limit
    const double slack = 8.0;
    x8 = wanted < min - slack && factor == 1 && kernel_x8[dir];
    const double phy_wanted = x8 ? wanted * 8 : wanted;
    if (phy_wanted < min - slack)
    {
        msg << " is too low: the AD9361 runs at " << min / 1e6 << " MSPS or more" << hint;
        return msg.str();
    }
    phy_rate = (long long)std::max(std::round(phy_wanted), std::ceil(min));
    return "";
}

// Throws before anything is changed if the AD9361 cannot run at the rate this needs.
int Radio::apply(const Direction dir, const double wanted, const unsigned factor)
{
    const bool tx = dir == DIR_TX;
    long long phy_rate = 0;
    bool x8 = false;
    const std::string error = plan(dir, wanted, factor, phy_rate, x8);
    if (!error.empty())
        throw Error(IQNET_ERR_INVALID, error);

    int result = api->channel_attr_write_longlong(api->device_find_channel(phy, "voltage0", tx),
                                                  "sampling_frequency", phy_rate);
    if (api->ad9361_set_bb_rate != nullptr)
    {
        // the write above may fail at a rate that needs the FIR, which is loaded only here
        result = api->ad9361_set_bb_rate(phy, (unsigned long)phy_rate);
        if (result != 0)
            logmsg(IQNET_LOG_ERROR, "Unable to set BB rate.");
    }

    // after ad9361_set_bb_rate(), which resets the rate of the data port
    if (kernel_x8[dir])
        api->channel_attr_write_longlong(api->device_find_channel(ports[dir], "voltage0", tx),
                                         "sampling_frequency", x8 ? phy_rate / 8 : phy_rate);
    kernel_x8_used[dir] = x8;

    const Direction other = opposite(dir);
    if (requested[other] > 0.0)
    {
        const double now = rate(other);
        if (std::fabs(now - requested[other]) > 1e-4 * requested[other])
            logmsg(IQNET_LOG_WARNING,
                   "the AD9361 has one sample rate: this changed the %s rate to %g MSPS",
                   tx ? "RX" : "TX", now / 1e6);
    }
    return result;
}

int Radio::set_rate(const RateLock &, const Direction dir, const double wanted)
{
    const int result = apply(dir, wanted, factors[dir]);
    requested[dir] = wanted;
    follow_rates();
    return result;
}

int Radio::set_factor(const RateLock &, const Direction dir, const unsigned factor)
{
    if (factor == factors[dir])
        return 0;
    int result = 0;
    if (requested[dir] > 0.0)
    {
        long long phy_rate = 0;
        bool x8 = false;
        if (plan(dir, requested[dir], factor, phy_rate, x8).empty())
        {
            result = apply(dir, requested[dir], factor);
        }
        else
        {
            logmsg(
                IQNET_LOG_WARNING,
                "%g MSPS is not possible with %s=%u: the sample rate is %g MSPS until it is set "
                "again",
                requested[dir] / 1e6, factor_name(dir), factor,
                rate(dir) * factors[dir] / factor / 1e6);
            requested[dir] = 0.0;
        }
    }
    factors[dir] = factor;
    follow_rates();
    return result;
}

int Radio::set_rate_auto(const RateLock &, const Direction dir, const double wanted,
                         const unsigned max_factor)
{
    for (unsigned factor = 1; factor <= max_factor; factor *= 2)
    {
        long long phy_rate = 0;
        bool x8 = false;
        if (factor < max_factor && !plan(dir, wanted, factor, phy_rate, x8).empty() &&
            wanted * factor < MAX_PHY_RATE)
            continue;
        const int result = apply(dir, wanted, factor);
        factors[dir] = factor;
        requested[dir] = wanted;
        follow_rates();
        return result;
    }
    throw Error(IQNET_ERR_INVALID, "invalid largest factor");
}

double Radio::rate(const Direction dir) const
{
    // the rate of the data port includes the x8 filters, if the kernel offers them
    const bool tx = dir == DIR_TX;
    long long v = 0;
    if (api->channel_attr_read_longlong(
            api->device_find_channel(kernel_x8[dir] ? ports[dir] : phy, "voltage0", tx),
            "sampling_frequency", &v) != 0)
        return 0.0;
    return double(v) / factors[dir];
}

void Radio::rate_range(const Direction dir, double &min, double &max) const
{
    const unsigned factor = factors[dir];
    min = min_phy_rate() / (factor == 1 && kernel_x8[dir] ? 8 : factor);
    max = MAX_PHY_RATE / factor;
}

}  // namespace iqnet
