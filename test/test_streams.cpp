// SPDX-License-Identifier: MIT
// Tests of the streaming code through the public SoapySDR API, see CMakeLists.txt.

#include "SoapyPlutoSDR.hpp"
#include "fake_board.hpp"
#include "fake_iio.hpp"

#include <SoapySDR/Registry.hpp>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <map>
#include <random>
#include <set>
#include <thread>

typedef std::chrono::steady_clock tclk;
typedef std::unique_ptr<SoapyPlutoSDR> Dev;

static const std::string RX_PORT = std::to_string(free_udp_port());

static int failures = 0;
static std::string context;

#define CHECK(cond)                                                                               \
    do                                                                                            \
    {                                                                                             \
        if (!(cond))                                                                              \
        {                                                                                         \
            failures++;                                                                           \
            fprintf(stderr, "FAIL %s:%d [%s] %s\n", __FILE__, __LINE__, context.c_str(), #cond);  \
        }                                                                                         \
    } while (0)

static const RefWire WIRES[] = {REF_CS16, REF_CS12, REF_CS8};
static const char *const WIRE_NAMES[] = {"CS16", "CS12", "CS8"};
static const char *const FORMATS[] = {SOAPY_SDR_CF32, SOAPY_SDR_CS16, SOAPY_SDR_CS12,
                                      SOAPY_SDR_CS8};

static double seconds_since(const tclk::time_point t)
{
    return std::chrono::duration<double>(tclk::now() - t).count();
}

static std::string error_of(const std::function<void()> &f)
{
    try
    {
        f();
    }
    catch (const std::exception &e)
    {
        return e.what();
    }
    return "";
}

static bool contains(const std::string &s, const std::string &part)
{
    return s.find(part) != std::string::npos;
}

static Dev open_device(const std::string &extra)
{
    return Dev(new SoapyPlutoSDR(SoapySDR::KwargsFromString("uri=ip:127.0.0.1," + extra)));
}

static std::string udp_args(const FakeBoard &b, const std::string &extra = "")
{
    return "tezuka_transport=udp,tezuka_udp_path=pl,tezuka_udp_port=" + RX_PORT +
           ",tezuka_udp_ctrl_port=" + std::to_string(b.port()) +
           (extra.empty() ? "" : "," + extra);
}

static std::vector<size_t> channel_list(const unsigned mask)
{
    return mask == 1   ? std::vector<size_t>{0}
           : mask == 2 ? std::vector<size_t>{1}
                       : std::vector<size_t>{0, 1};
}

static size_t elem_size(const std::string &format)
{
    return format == SOAPY_SDR_CF32   ? 8
           : format == SOAPY_SDR_CS16 ? 4
           : format == SOAPY_SDR_CS12 ? 3
                                      : 2;
}

static int sext(const int v, const int bits)
{
    const int m = 1 << (bits - 1);
    return ((v & ((1 << bits) - 1)) ^ m) - m;
}

// ------------------------------------------------------------ RX model

// 12 bit sample n of a channel (8 bit resolution on wire CS8): the position is readable
// from the value, so a slipped or swapped sample cannot go unnoticed
static RefIq rx_sample(const size_t n, const size_t chan, const RefWire wire)
{
    const size_t x = n * 5 + chan * 12345;
    if (wire == REF_CS8)
        return {sext(int(x), 8), sext(int(x >> 8) ^ 0x35, 8)};
    return {sext(int(x), 12), sext(int(x >> 12) ^ 0x2C5, 12)};
}

static const size_t SYNC_PERIOD = 32768;
static const size_t FIRST_SYNC = 5;  // burst number of the first sync burst
static const size_t RX_BURSTS = SYNC_PERIOD + 1200;

static bool is_sync(const size_t burst)
{
    return burst % SYNC_PERIOD == FIRST_SYNC;
}

static std::vector<uint8_t> encode_rx_stream(const RefWire wire, const unsigned mask)
{
    const std::vector<size_t> chans = channel_list(mask);
    std::vector<uint8_t> out;
    const size_t bursts = wire == REF_CS12 ? RX_BURSTS : 4096;
    for (size_t b = 0; b < bursts; b++)
    {
        std::vector<uint8_t> x;
        if (wire == REF_CS12 && is_sync(b))
        {
            x = ref_sync_burst(chans.size(), uint32_t(77 + b / SYNC_PERIOD));
        }
        else
        {
            std::vector<std::vector<RefIq>> s(chans.size());
            for (size_t c = 0; c < chans.size(); c++)
                for (size_t k = 0; k < 8; k++)
                    s[c].push_back(rx_sample(b * 8 + k, chans[c], wire));
            x = ref_encode(wire, s);
        }
        out.insert(out.end(), x.begin(), x.end());
    }
    return out;
}

// the reference encoder is slow: every stream is made once
static const std::vector<uint8_t> &make_rx_stream(const RefWire wire, const unsigned mask)
{
    static std::mutex mutex;
    static std::map<std::pair<int, unsigned>, std::vector<uint8_t>> made;
    std::lock_guard<std::mutex> lock(mutex);
    std::vector<uint8_t> &s = made[std::make_pair(int(wire), mask)];
    if (s.empty())
        s = encode_rx_stream(wire, mask);
    return s;
}

// is the host value at p what sample v has to look like?
static bool rx_matches(const std::string &format, const uint8_t *p, const RefIq v)
{
    if (format == SOAPY_SDR_CF32)
    {
        float f[2];
        memcpy(f, p, sizeof(f));
        return f[0] == float(v.i) / 2048.0f && f[1] == float(v.q) / 2048.0f;
    }
    if (format == SOAPY_SDR_CS16)
    {
        int16_t s[2];
        memcpy(s, p, sizeof(s));
        return s[0] == v.i && s[1] == v.q;
    }
    if (format == SOAPY_SDR_CS12)
        return sext(p[0] | (p[1] & 15) << 8, 12) == v.i && sext(p[1] >> 4 | p[2] << 4, 12) == v.q;
    return int8_t(p[0]) == v.i >> 4 && int8_t(p[1]) == v.q >> 4;
}

struct RxRun
{
    std::vector<std::vector<uint8_t>> data;
    size_t samples = 0;
    std::vector<size_t> overflow_at;  // samples delivered before each overflow
};

// read until nothing comes any more, or until `want` samples are there
static RxRun read_all(SoapyPlutoSDR &dev, SoapySDR::Stream *stream, const std::string &format,
                      const size_t nch, const size_t want = SIZE_MAX)
{
    RxRun r;
    r.data.resize(nch);
    std::mt19937 rng(7);
    const size_t elem = elem_size(format);
    std::vector<std::vector<uint8_t>> buf(nch, std::vector<uint8_t>(20000 * elem));
    while (r.samples < want)
    {
        void *ptrs[2] = {buf[0].data(), buf[nch - 1].data()};
        int flags = 0;
        long long t = 0;
        const size_t n = 1 + rng() % 20000;
        const int got = dev.readStream(stream, ptrs, n, flags, t, 100000);
        if (got == SOAPY_SDR_OVERFLOW)
        {
            r.overflow_at.push_back(r.samples);
            continue;
        }
        if (got <= 0)
            break;
        CHECK(size_t(got) <= n);
        for (size_t c = 0; c < nch; c++)
            r.data[c].insert(r.data[c].end(), buf[c].begin(),
                             buf[c].begin() + long(size_t(got) * elem));
        r.samples += size_t(got);
    }
    return r;
}

// samples of the stream the host must deliver, given the datagrams that did not arrive
static std::vector<size_t> rx_expected(const RefWire wire, const size_t nch, const size_t payload,
                                       const size_t stream_bytes, const std::set<size_t> &lost)
{
    std::vector<size_t> out;
    const size_t datagrams = stream_bytes / payload;
    const size_t unit = wire == REF_CS12 ? 24 * nch : nch * (wire == REF_CS8 ? 2 : 4);
    const size_t per_unit = wire == REF_CS12 ? 8 : 1;
    bool synced = wire != REF_CS12;
    for (size_t u = 0; u < datagrams * payload / unit; u++)
    {
        if (lost.count(u * unit / payload) != 0)
            continue;
        if (wire == REF_CS12 && is_sync(u))
        {
            synced = true;
            continue;
        }
        if (synced)
            for (size_t k = 0; k < per_unit; k++)
                out.push_back(u * per_unit + k);
    }
    return out;
}

static void check_rx(const RxRun &r, const std::vector<size_t> &expected, const RefWire wire,
                     const std::string &format, const std::vector<size_t> &chans)
{
    CHECK(r.samples == expected.size());
    const size_t n = std::min(r.samples, expected.size());
    for (size_t c = 0; c < chans.size(); c++)
        for (size_t k = 0; k < n; k++)
        {
            RefIq v = rx_sample(expected[k], chans[c], wire);
            if (wire == REF_CS8)
                v = {v.i * 16, v.q * 16};
            if (!rx_matches(format, &r.data[c][k * elem_size(format)], v))
            {
                fprintf(stderr, "channel %zu sample %zu (stream sample %zu)\n", chans[c], k,
                        expected[k]);
                CHECK(!"RX sample mismatch");
                break;
            }
        }
}

static void test_rx_udp()
{
    BoardOptions o;
    o.rx_stream = make_rx_stream;
    FakeBoard board(o);
    unsigned factor = 1;
    size_t runs = 0;
    for (const size_t payload : {size_t(1440), size_t(8952), size_t(24)})
        for (const RefWire wire : WIRES)
            for (const char *format : FORMATS)
                for (const unsigned mask : {1u, 2u, 3u})
                {
                    if (payload == 24 && (wire == REF_CS12) != (mask == 3))
                        continue;  // the corner of interest is the rounding up to 48
                    context = std::string("rx udp ") + WIRE_NAMES[wire] + " " + format + " mask " +
                              std::to_string(mask) + " payload " + std::to_string(payload) +
                              " decim " + std::to_string(factor);
                    const std::vector<size_t> chans = channel_list(mask);
                    const Dev dev = open_device(
                        udp_args(board, std::string("tezuka_format=") + WIRE_NAMES[wire] +
                                            ",tezuka_udp_payload=" + std::to_string(payload) +
                                            ",decimation=" + std::to_string(factor)));
                    SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, format, chans);
                    CHECK(dev->activateStream(s) == 0);
                    const RxRun r = read_all(*dev, s, format, chans.size());
                    CHECK(dev->deactivateStream(s) == 0);
                    dev->closeStream(s);

                    const size_t unit = wire == REF_CS12 ? 24 * chans.size() : 24;
                    const size_t real = std::max(payload / unit * unit, unit);
                    const std::string start = board.commands()[board.commands().size() - 3];
                    CHECK(contains(start, "START " + RX_PORT + " ") &&
                          contains(start, " path=pl"));
                    CHECK(contains(start, " channels=" + std::to_string(mask)) == (mask != 1));
                    CHECK(contains(start, " decim=" + std::to_string(factor)) == (factor != 1));
                    CHECK(contains(start, " payload=" + std::to_string(real)) == (real != 1440));

                    CHECK(r.overflow_at.empty());
                    check_rx(r,
                             rx_expected(wire, chans.size(), real,
                                         make_rx_stream(wire, mask).size(), {}),
                             wire, format, chans);
                    factor = factor == 8 ? 1 : factor * 2;
                    runs++;
                }
    printf("rx udp: %zu combinations\n", runs);
}

static void test_rx_loss()
{
    for (const RefWire wire : WIRES)
        for (const unsigned mask : {1u, 3u})
        {
            // the caller's order of the channels is not that of the wire
            const std::vector<size_t> chans =
                mask == 3 ? std::vector<size_t>{1, 0} : channel_list(mask);
            context = std::string("rx loss ") + WIRE_NAMES[wire] + " mask " + std::to_string(mask);
            const size_t payload = 1440;
            // the datagrams with the second sync burst are among the lost ones
            const size_t sync2 = (SYNC_PERIOD + FIRST_SYNC) * 24 * chans.size() / payload;
            BoardOptions o;
            o.rx_stream = make_rx_stream;
            o.rx_drop = {7, 20, 21, 22};
            o.rx_swap = {40};
            std::set<size_t> lost = {7, 20, 21, 22, 40};
            if (wire == REF_CS12)
            {
                o.rx_drop.push_back(sync2);
                lost.insert(sync2);
            }
            FakeBoard board(o);
            const Dev dev =
                open_device(udp_args(board, std::string("tezuka_format=") + WIRE_NAMES[wire]));
            SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, chans);
            CHECK(dev->activateStream(s) == 0);
            const RxRun r = read_all(*dev, s, SOAPY_SDR_CS16, chans.size());
            const size_t bytes = make_rx_stream(wire, mask).size();
            check_rx(r, rx_expected(wire, chans.size(), payload, bytes, lost), wire,
                     SOAPY_SDR_CS16, chans);
            CHECK(r.overflow_at.size() == (wire == REF_CS12 ? 4u : 3u));
            if (!r.overflow_at.empty())  // reported where it happened
                CHECK(r.overflow_at[0] ==
                      rx_expected(wire, chans.size(), payload, 7 * payload, {}).size());
            dev->closeStream(s);
        }
    printf("rx loss and reordering\n");
}

// Hand-made CS12 streams: what the position inside the sync period, the sync counters and the
// checks of the datagram header are for.
struct Cs12Stream
{
    size_t nch;
    size_t first_sync;    // burst number
    uint32_t counter[2];  // of the first sync burst; the channels count separately
    size_t splice;        // from here on counters are 1 ahead: the PL has lost samples
    size_t broken;        // the sync burst with this number is missing in channel B

    std::vector<uint8_t> burst(const size_t b) const
    {
        std::vector<std::vector<RefIq>> s(nch);
        for (size_t c = 0; c < nch; c++)
            for (size_t k = 0; k < 8; k++)
                s[c].push_back(rx_sample(b * 8 + k, c, REF_CS12));
        std::vector<uint8_t> out = ref_encode(REF_CS12, s);
        if (b < first_sync || (b - first_sync) % SYNC_PERIOD != 0)
            return out;
        const size_t n = (b - first_sync) / SYNC_PERIOD;
        for (size_t c = 0; c < (n == broken ? 1 : nch); c++)
        {
            const std::vector<uint8_t> one =
                ref_sync_burst(1, counter[c] + uint32_t(n) + (n >= splice ? 1 : 0));
            for (size_t k = 0; k < one.size(); k++)
                out[k / 4 * 4 * nch + 4 * c + k % 4] = one[k];
        }
        return out;
    }
    std::vector<uint8_t> datagram(const size_t k, const size_t payload) const
    {
        std::vector<uint8_t> d(16, 0);
        const uint64_t offset = k * payload;
        memcpy(&d[0], "INQ1", 4);
        for (int i = 0; i < 4; i++)
            d[size_t(4 + i)] = uint8_t(k >> (8 * i));
        for (int i = 0; i < 8; i++)
            d[size_t(8 + i)] = uint8_t(offset >> (8 * i));
        const size_t per = payload / (24 * nch);
        for (size_t b = k * per; b < (k + 1) * per; b++)
        {
            const std::vector<uint8_t> x = burst(b);
            d.insert(d.end(), x.begin(), x.end());
        }
        return d;
    }
    // append the samples of datagrams [from, to) except the sync bursts
    void expect(std::vector<size_t> &out, const size_t from, const size_t to,
                const size_t payload) const
    {
        const size_t per = payload / (24 * nch);
        for (size_t b = std::max(from * per, first_sync); b < to * per; b++)
            if ((b - first_sync) % SYNC_PERIOD != 0)
                for (size_t k = 0; k < 8; k++)
                    out.push_back(b * 8 + k);
    }
};

static void test_rx_cs12_sync()
{
    const size_t payload = 8928;
    for (const size_t nch : {size_t(1), size_t(2)})
    {
        const size_t per = payload / (24 * nch);
        const size_t period = SYNC_PERIOD / per + 1;  // datagrams, rounded up
        const std::vector<size_t> chans = nch == 2 ? std::vector<size_t>{0, 1} : channel_list(1);
        const auto run = [&](const std::string &what, const std::vector<std::vector<uint8_t>> &raw,
                             const std::vector<size_t> &expected, const size_t overflows) {
            context = "rx cs12 " + what + ", channels " + std::to_string(nch);
            BoardOptions o;
            o.rx_raw = raw;
            FakeBoard board(o);
            const Dev dev =
                open_device(udp_args(board, "tezuka_format=CS12,tezuka_udp_payload=8928"));
            SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, chans);
            CHECK(dev->activateStream(s) == 0);
            const RxRun r = read_all(*dev, s, SOAPY_SDR_CS16, nch);
            check_rx(r, expected, REF_CS12, SOAPY_SDR_CS16, chans);
            CHECK(r.overflow_at.size() == overflows);
            dev->closeStream(s);
        };
        const Cs12Stream good = {
            nch, 3, {0xfffffffe, 100}, SIZE_MAX, SIZE_MAX};  // the counter of A wraps
        {
            // one sync burst lost, then more than a whole period: the next ones still fit
            std::vector<std::vector<uint8_t>> raw;
            std::vector<size_t> expected;
            const size_t lost1 = (3 + SYNC_PERIOD) / per, lost2 = lost1 + 20;
            const size_t back = lost2 + period + 10, end = back + 2 * period;
            for (size_t k = 0; k < end; k++)
                if (k != lost1 && (k < lost2 || k >= back))
                    raw.push_back(good.datagram(k, payload));
            good.expect(expected, 0, lost1, payload);
            good.expect(expected, lost1 + 1, lost2, payload);
            good.expect(expected, back, end, payload);
            run("long gap", raw, expected, 2);
        }
        {
            Cs12Stream x = good;
            x.splice = 1;
            std::vector<std::vector<uint8_t>> raw;
            std::vector<size_t> expected;
            for (size_t k = 0; k < period + 5; k++)
                raw.push_back(x.datagram(k, payload));
            x.expect(expected, 0, period + 5, payload);
            run("sync counter jump", raw, expected, 1);
        }
        if (nch == 2)
        {
            Cs12Stream x = good;
            x.broken = 1;
            std::vector<std::vector<uint8_t>> raw;
            std::vector<size_t> expected;
            for (size_t k = 0; k < 2 * period + 5; k++)
                raw.push_back(x.datagram(k, payload));
            for (size_t b = 4; b < (2 * period + 5) * per; b++)
                if (b < 3 + SYNC_PERIOD || b > 3 + 2 * SYNC_PERIOD)
                    for (size_t k = 0; k < 8; k++)
                        expected.push_back(b * 8 + k);
            run("sync lost in one channel", raw, expected, 1);
        }
        {
            // the board starts over, with another sync position
            const Cs12Stream second = {nch, 700, {5, 6}, SIZE_MAX, SIZE_MAX};
            std::vector<std::vector<uint8_t>> raw;
            std::vector<size_t> expected;
            for (size_t k = 0; k < 10; k++)
                raw.push_back(good.datagram(k, payload));
            for (size_t k = 0; k < period + 10; k++)
                raw.push_back(second.datagram(k, payload));
            good.expect(expected, 0, 10, payload);
            second.expect(expected, 0, period + 10, payload);
            run("new stream", raw, expected, 1);
        }
        {
            // datagrams that are not ours must not disturb the position
            std::vector<std::vector<uint8_t>> raw;
            std::vector<size_t> expected;
            for (size_t k = 0; k < 10; k++)
            {
                std::vector<uint8_t> bad = good.datagram(k, payload);
                bad[0] ^= 1;
                raw.push_back(bad);  // magic
                bad = good.datagram(k, payload);
                bad.resize(bad.size() - 1);
                raw.push_back(bad);  // length
                bad.resize(16);
                raw.push_back(bad);  // no payload
                bad.resize(3);
                raw.push_back(bad);
                bad = good.datagram(k, payload);
                bad.resize(bad.size() + 24);
                raw.push_back(bad);  // longer than the payload of START
                raw.push_back(good.datagram(k, payload));
            }
            good.expect(expected, 0, 10, payload);
            run("junk", raw, expected, 0);
        }
    }
    {
        context = "rx foreign source";
        BoardOptions o;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board));
        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(s) == 0);
        const Socket other = udp_socket(LOOPBACK + 1);
        const Cs12Stream x = {1, 3, {0, 0}, SIZE_MAX, SIZE_MAX};
        const std::vector<uint8_t> d = x.datagram(0, 1440);
        CHECK(udp_send(other, uint16_t(std::stoi(RX_PORT)), d.data(), d.size()));
        CHECK(read_all(*dev, s, SOAPY_SDR_CS16, 1).samples == 0);
        close_socket(other);
        dev->closeStream(s);
    }
    printf("rx cs12 sync and bad datagrams\n");
}

static void test_rx_iio()
{
    for (const RefWire wire : WIRES)
        for (const char *format : FORMATS)
            for (const unsigned mask : {1u, 2u, 3u})
            {
                context = std::string("rx iio ") + WIRE_NAMES[wire] + " " + format + " mask " +
                          std::to_string(mask);
                fake_iio.reset();
                const std::vector<size_t> chans = channel_list(mask);
                const std::vector<uint8_t> stream = make_rx_stream(wire, mask);
                size_t pos = 0;
                bool end = false;
                const Dev dev = open_device(std::string("tezuka_format=") + WIRE_NAMES[wire]);
                SoapySDR::Kwargs args;
                args["bufflen"] = "5000";  // bursts straddle the buffers
                SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, format, chans, args);
                CHECK(dev->activateStream(s) == 0);
                fake_iio.rx_source = [&](uint8_t *d, const size_t n) {
                    end = pos + n > stream.size();
                    if (!end)
                        memcpy(d, &stream[pos], n);
                    pos += n;
                };
                // I enables CS8, Q CS12, both CS16
                std::vector<std::string> enabled;
                for (const size_t c : chans)
                {
                    if (wire != REF_CS12)
                        enabled.push_back("voltage" + std::to_string(2 * c));
                    if (wire != REF_CS8)
                        enabled.push_back("voltage" + std::to_string(2 * c + 1));
                }
                CHECK(fake_iio.enabled == enabled);

                const std::vector<size_t> expected =
                    rx_expected(wire, chans.size(), 24 * chans.size(), stream.size(), {});
                const size_t want = expected.size() * 9 / 10;
                RxRun r = read_all(*dev, s, format, chans.size(), want);
                CHECK(!end && r.samples >= want && r.overflow_at.empty());
                check_rx(r,
                         std::vector<size_t>(expected.begin(), expected.begin() + long(r.samples)),
                         wire, format, chans);
                dev->deactivateStream(s);
                dev->closeStream(s);
            }
    fake_iio.reset();
    printf("rx iio\n");
}

// ------------------------------------------------------------ TX model

struct TxSignal
{
    std::vector<std::vector<uint8_t>> host;  // per channel, host format
    std::vector<std::vector<RefIq>> wire;    // per channel, what the wire must carry
};

static int clamp_round(const int v, const int shift, const int max)
{
    return std::min(int(std::floor(v / double(1 << shift) + 0.5)), max);
}

static TxSignal make_tx(const std::string &format, const RefWire wire, const size_t nch,
                        const size_t n, const unsigned seed)
{
    TxSignal t;
    t.host.resize(nch);
    t.wire.resize(nch);
    std::mt19937 rng(seed);
    const int bits = wire == REF_CS16 ? 16 : wire == REF_CS12 ? 12 : 8;
    const int full = (1 << (bits - 1)) - 1;
    for (size_t c = 0; c < nch; c++)
    {
        t.host[c].resize(n * elem_size(format));
        for (size_t k = 0; k < n; k++)
        {
            int v[2], out[2];
            uint8_t *p = &t.host[c][k * elem_size(format)];
            for (int r = 0; r < 2; r++)
            {
                // extremes first, then noise
                const int raw = k == 0 ? -32768 : k == 1 ? 32767 : int16_t(rng());
                if (format == SOAPY_SDR_CF32)
                {
                    // codes of the wire format are exact, anything beyond 1.0 saturates
                    const int code = raw >> (16 - bits);
                    float f = float(code) / float(full);
                    out[r] = std::max(code, -full);
                    if (k == 2 || k == 3)
                    {
                        f = k == 2 ? 1.5f : -100.0f;
                        out[r] = k == 2 ? full : -full;
                    }
                    memcpy(p + 4 * r, &f, 4);
                }
                else if (format == SOAPY_SDR_CS16)
                {
                    v[r] = raw;
                    out[r] = bits == 16 ? raw : clamp_round(raw, 16 - bits, full);
                    const int16_t s = int16_t(raw);
                    memcpy(p + 2 * r, &s, 2);
                }
                else if (format == SOAPY_SDR_CS12)
                {
                    v[r] = raw >> 4;
                    out[r] = bits == 16   ? v[r] * 16
                             : bits == 12 ? v[r]
                                          : clamp_round(v[r], 4, full);
                }
                else
                {
                    v[r] = raw >> 8;
                    out[r] = v[r] * (1 << (bits - 8));
                    p[r] = uint8_t(v[r]);
                }
            }
            if (format == SOAPY_SDR_CS12)
            {
                p[0] = uint8_t(v[0]);
                p[1] = uint8_t((v[0] >> 8 & 15) | (v[1] & 15) << 4);
                p[2] = uint8_t(v[1] >> 4);
            }
            t.wire[c].push_back({out[0], out[1]});
        }
    }
    return t;
}

// write everything in pieces of random size; returns the number of samples taken
static size_t write_all(SoapyPlutoSDR &dev, SoapySDR::Stream *s, const TxSignal &t,
                        const std::string &format, const bool eob, const size_t max_piece = 9000,
                        const long timeoutUs = 1000000)
{
    const size_t elem = elem_size(format);
    const size_t n = t.wire[0].size();
    std::mt19937 rng(3);
    size_t done = 0;
    while (done < n)
    {
        const size_t piece = std::min<size_t>(1 + rng() % max_piece, n - done);
        const void *ptrs[2] = {&t.host[0][done * elem], &t.host[t.host.size() - 1][done * elem]};
        int flags = eob && done + piece == n ? SOAPY_SDR_END_BURST : 0;
        const int r = dev.writeStream(s, ptrs, piece, flags, 0, timeoutUs);
        if (r <= 0)
        {
            fprintf(stderr, "writeStream: %d after %zu samples\n", r, done);
            CHECK(!"writeStream failed");
            break;
        }
        done += size_t(r);
    }
    return done;
}

static std::vector<uint8_t> tx_expected(const TxSignal &t, const RefWire wire,
                                        const size_t payload)
{
    std::vector<std::vector<RefIq>> w = t.wire;
    for (auto &c : w)
        c.resize((c.size() + 7) / 8 * 8, RefIq{0, 0});
    std::vector<uint8_t> out = ref_encode(wire, w);
    out.resize((out.size() + payload - 1) / payload * payload, 0);
    // the padding to 8 samples may have crossed into one more datagram of zeros
    const size_t unit = wire == REF_CS12 ? 3 : wire == REF_CS8 ? 2 : 4;
    const size_t used = t.wire[0].size() * unit * t.wire.size();
    out.resize((used + payload - 1) / payload * payload);
    return out;
}

static bool wait_for(const std::function<bool()> &cond, const double timeout = 2.0)
{
    const tclk::time_point t = tclk::now();
    while (!cond())
    {
        if (seconds_since(t) > timeout)
            return false;
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    return true;
}

static void check_bytes(const std::vector<uint8_t> &got, const std::vector<uint8_t> &want)
{
    CHECK(got.size() == want.size());
    const size_t n = std::min(got.size(), want.size());
    const size_t at = size_t(
        std::mismatch(got.begin(), got.begin() + long(n), want.begin()).first - got.begin());
    if (at != n)
    {
        fprintf(stderr, "first difference at byte %zu of %zu\n", at, n);
        CHECK(!"TX bytes differ");
    }
}

static void test_tx_udp()
{
    size_t runs = 0;
    unsigned seed = 1;
    BoardOptions o;
    FakeBoard board(o);
    for (const size_t payload : {size_t(1440), size_t(8952), size_t(24)})
        for (const RefWire wire : WIRES)
            for (const char *format : FORMATS)
                for (const unsigned mask : {1u, 2u, 3u})
                    for (const unsigned factor : {1u, 2u, 4u, 8u})
                    {
                        if (payload != 1440 && factor != 2)
                            continue;
                        context = std::string("tx udp ") + WIRE_NAMES[wire] + " " + format +
                                  " mask " + std::to_string(mask) + " payload " +
                                  std::to_string(payload) + " interp " + std::to_string(factor);
                        const std::vector<size_t> chans = channel_list(mask);
                        const Dev dev = open_device(
                            udp_args(board, std::string("tezuka_format=") + WIRE_NAMES[wire] +
                                                ",tezuka_udp_payload=" + std::to_string(payload) +
                                                ",interpolation=" + std::to_string(factor)));
                        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_TX, format, chans);
                        CHECK(dev->activateStream(s) == 0);
                        const size_t n = payload == 24 ? 3001 : 20011 + 13 * seed;
                        const TxSignal t = make_tx(format, wire, chans.size(), n, seed++);
                        CHECK(write_all(*dev, s, t, format, true) == n);
                        CHECK(dev->deactivateStream(s) == 0);

                        const std::vector<std::string> log = board.commands();
                        const std::string start = log[log.size() - 3];
                        CHECK(contains(start, "TXSTART "));
                        CHECK(contains(start, " channels=" + std::to_string(mask)) == (mask != 1));
                        CHECK(contains(start, " interp=" + std::to_string(factor)) ==
                              (factor != 1));
                        CHECK(log[log.size() - 2] == "TXSTATS" && log.back() == "TXSTOP");

                        const size_t unit = wire == REF_CS12 ? 24 * chans.size() : 24;
                        const size_t real = std::max(payload / unit * unit, unit);
                        const TxResult r = board.tx_result();
                        check_bytes(r.data, tx_expected(t, wire, real));
                        CHECK(r.sizes == std::vector<size_t>{real});
                        CHECK(r.eob_ends == std::vector<uint64_t>{r.data.size()});
                        // underflows are not checked: they depend on the load of the machine
                        CHECK(r.gaps + r.late + r.drops + r.bad == 0);
                        CHECK(r.consumed == r.data.size());  // deactivate waited for the end
                        dev->closeStream(s);
                        runs++;
                    }
    printf("tx udp: %zu combinations\n", runs);
}

struct TxSetup
{
    FakeBoard board;
    Dev dev;
    SoapySDR::Stream *s;

    TxSetup(const BoardOptions &o, const std::string &extra,
            const std::vector<size_t> &chans = {0}, const char *format = SOAPY_SDR_CS16)
        : board(o), dev(open_device(udp_args(board, extra)))
    {
        s = dev->setupStream(SOAPY_SDR_TX, format, chans);
        CHECK(dev->activateStream(s) == 0);
    }
    int status(const long timeoutUs)
    {
        size_t mask = 0;
        int flags = 0;
        long long t = 0;
        return dev->readStreamStatus(s, mask, flags, t, timeoutUs);
    }
    int write(const TxSignal &t, const size_t from, const size_t n, int flags,
              const long timeoutUs)
    {
        const void *ptrs[1] = {&t.host[0][from * 4]};
        return dev->writeStream(s, ptrs, n, flags, 0, timeoutUs);
    }
};

// the DAC is slower than the host: the window limits the data in flight
static void test_tx_flow()
{
    for (const bool bad_network : {false, true})
    {
        context = bad_network ? "tx flow, status lost and reordered" : "tx flow";
        BoardOptions o;
        o.tx_byte_rate = 8e6;  // the FIFO rides out 30 ms without the writer
        o.status_loss = bad_network ? 60 : 0;
        o.status_shuffle = bad_network;
        TxSetup x(o, "tezuka_format=CS8", {0, 1});
        const size_t n = 500000;  // 2 MB, 0.25 s
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS8, 2, n, 5);
        const tclk::time_point begin = tclk::now();
        CHECK(write_all(*x.dev, x.s, t, SOAPY_SDR_CS16, true, 100000) == n);
        const double written = seconds_since(begin);
        CHECK(x.dev->deactivateStream(x.s) == 0);
        const TxResult r = x.board.tx_result();
        check_bytes(r.data, tx_expected(t, REF_CS8, 1440));
        CHECK(r.drops == 0 && r.gaps == 0 && r.consumed == r.data.size());
        // plus one datagram: a machine under load may hold the status up for 20 ms
        CHECK(r.max_in_flight <= 262144 - 2 * (1440 + 64) + 1440);
        CHECK(r.max_in_flight > 200000);  // and uses the FIFO
        CHECK(written > 0.15);
        // none on an idle machine; a lost last status may hide one
        uint64_t reported = 0;
        while (x.status(0) == SOAPY_SDR_UNDERFLOW)
            reported++;
        CHECK(reported <= r.underflows && (bad_network || reported == r.underflows));
    }
    printf("tx flow control\n");
}

// what must not break the flow control
static void test_tx_window()
{
    {
        context = "tx status of another session";
        BoardOptions o;
        o.tx_byte_rate = 20e6;
        o.status_stale = true;
        TxSetup x(o, "tezuka_format=CS16");
        const size_t n = 500000;
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, n, 14);
        CHECK(write_all(*x.dev, x.s, t, SOAPY_SDR_CS16, true, 100000) == n);
        x.dev->deactivateStream(x.s);
        const TxResult r = x.board.tx_result();
        check_bytes(r.data, tx_expected(t, REF_CS16, 1440));
        CHECK(r.drops == 0 && r.gaps == 0);
    }
    for (const size_t payload : {size_t(24), size_t(120)})
    {
        // the board has room for 1024 datagrams, whatever their size
        context = "tx small datagrams " + std::to_string(payload);
        BoardOptions o;
        o.tx_byte_rate = 4e6;
#ifdef _WIN32
        const double idle_start = 2;  // 17000 datagrams one by one take their time
#else
        const double idle_start = 0.5;
#endif
        o.tx_idle_start = idle_start;  // a low sample rate
        TxSetup x(o, "tezuka_format=CS16,tezuka_udp_payload=" + std::to_string(payload));
        const size_t n = 100000;
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, n, 15);
        const tclk::time_point begin = tclk::now();
        CHECK(write_all(*x.dev, x.s, t, SOAPY_SDR_CS16, true, 20000) == n);
        CHECK(seconds_since(begin) < 0.9 * idle_start);
        x.dev->deactivateStream(x.s);
        const TxResult r = x.board.tx_result();
        check_bytes(r.data, tx_expected(t, REF_CS16, payload));
        CHECK(r.drops == 0 && r.gaps == 0);
    }
    {
        context = "tx start level above the window";
        BoardOptions o;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board, "tezuka_tx_start_level=262144"));
        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(s) == SOAPY_SDR_STREAM_ERROR);
        CHECK(wait_for([&] { return !board.tx_running(); }));
    }
    {
        context = "endless timeout";
        BoardOptions o;
        o.tx_byte_rate = 10e6;
        TxSetup x(o, "tezuka_format=CS16");
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, 100080, 16);
        CHECK(x.write(t, 0, 100080, 0, LONG_MAX) == 100080);
    }
    printf("tx window\n");
}

static void test_tx_loss()
{
    // datagrams lost in the middle and swapped: the board fills in zeros, nothing stops
    {
        context = "tx loss";
        BoardOptions o;
        o.tx_byte_rate = 50e6;
        o.tx_drop = {3, 50, 51};
        o.tx_swap = {100};
        TxSetup x(o, "tezuka_format=CS16");
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, 360 * 400, 6);
        write_all(*x.dev, x.s, t, SOAPY_SDR_CS16, true);
        x.dev->deactivateStream(x.s);
        std::vector<uint8_t> want = tx_expected(t, REF_CS16, 1440);
        for (const size_t k : {3, 50, 51, 100})
            std::fill_n(want.begin() + long(k * 1440), 1440, uint8_t(0));
        const TxResult r = x.board.tx_result();
        check_bytes(r.data, want);
        CHECK(r.gaps == 3 && r.late == 1 && r.drops == 0);
    }
    // the whole tail of the window is lost: one datagram every 20 ms gets the stream going
    {
        context = "tx tail loss";
        BoardOptions o;
        o.tx_byte_rate = 50e6;
        o.tx_drop_from = 100;
        o.tx_drop_n = 400;  // more than the window holds
        TxSetup x(o, "tezuka_format=CS16");
        const size_t n = 360 * 1200;
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, n, 6);
        CHECK(write_all(*x.dev, x.s, t, SOAPY_SDR_CS16, true, 9000, 10000000) == n);
        x.dev->deactivateStream(x.s);
        std::vector<uint8_t> want = tx_expected(t, REF_CS16, 1440);
        std::fill_n(want.begin() + 100 * 1440, 400 * 1440, uint8_t(0));
        check_bytes(x.board.tx_result().data, want);
    }
    printf("tx loss and reordering\n");
}

static void test_tx_stall()
{
    context = "tx stalled status";
    BoardOptions o;
    o.tx_byte_rate = 10e6;
    TxSetup x(o, "tezuka_format=CS16");
    const size_t n = 360 * 600;
    const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, n, 8);
    x.board.status_mute = true;
    // fill the window
    int got = x.write(t, 0, n, 0, 5000);
    CHECK(got > 0 && size_t(got) < n);
    size_t done = size_t(std::max(got, 0));
    const size_t window = 262144 - 2 * (1440 + 64);
    CHECK(done * 4 <= window + 1440);

    // closed: short timeouts give up, and once in 20 ms one datagram goes out anyway
    const tclk::time_point begin = tclk::now();
    int timeouts = 0;
    size_t forced = 0;
    while (seconds_since(begin) < 0.2)
    {
        got = x.write(t, done, 360, 0, 3000);
        if (got == SOAPY_SDR_TIMEOUT)
            timeouts++;
        else if (got > 0)
        {
            done += size_t(got);
            forced++;
        }
        else
            CHECK(!"unexpected error");
    }
    CHECK(timeouts > 20);
    CHECK(forced >= 5 && forced <= 22);
    CHECK(x.write(t, done, 360, 0, 0) == SOAPY_SDR_TIMEOUT ||
          x.write(t, done, 360, 0, 0) == SOAPY_SDR_TIMEOUT);

    // the board comes back
    x.board.status_mute = false;
    const TxResult before = x.board.tx_result();
    CHECK(wait_for([&] { return x.board.tx_result().consumed > before.consumed; }));
    got = x.write(t, done, 360 * 100, 0, 500000);
    CHECK(got == 360 * 100);
    CHECK(x.board.tx_result().drops == 0 || forced > 2);  // only forced ones may not fit
    x.dev->deactivateStream(x.s);
    printf("tx stalled status: %zu forced datagrams in 0.2 s\n", forced);
}

static void test_tx_bursts()
{
    context = "tx underflow";
    BoardOptions o;
    o.tx_byte_rate = 10e6;
    o.status_shuffle = true;  // an old counter again must not look like new underflows
    TxSetup x(o, "tezuka_format=CS16");
    const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, 36000, 9);

    // without end-of-burst every pause is one underflow
    for (int k = 0; k < 2; k++)
    {
        CHECK(x.write(t, 0, 3600, 0, 100000) == 3600);
        CHECK(x.status(1000000) == SOAPY_SDR_UNDERFLOW);
        CHECK(x.status(20000) == SOAPY_SDR_TIMEOUT);
    }
    // two of them while nobody looks are reported twice
    for (int k = 0; k < 2; k++)
    {
        CHECK(x.write(t, 0, 3600, 0, 100000) == 3600);
        std::this_thread::sleep_for(std::chrono::milliseconds(40));
    }
    CHECK(x.status(0) == SOAPY_SDR_UNDERFLOW);
    CHECK(x.status(0) == SOAPY_SDR_UNDERFLOW);
    CHECK(x.status(0) == SOAPY_SDR_TIMEOUT);

    context = "tx end of burst";
    const uint64_t before = x.board.tx_result().received;
    // together with the data, partial datagram
    CHECK(x.write(t, 0, 100, SOAPY_SDR_END_BURST, 100000) == 100);
    CHECK(wait_for([&] { return x.board.tx_result().received == before + 1440; }));
    // on its own, after samples that stayed in a partial datagram
    CHECK(x.write(t, 0, 100, 0, 100000) == 100);
    CHECK(x.write(t, 0, 0, SOAPY_SDR_END_BURST, 100000) == 0);
    CHECK(wait_for([&] { return x.board.tx_result().received == before + 2 * 1440; }));
    // on its own, after a full datagram has left: zeros carry it
    CHECK(x.write(t, 0, 360, 0, 100000) == 360);
    CHECK(x.write(t, 0, 0, SOAPY_SDR_END_BURST, 100000) == 0);
    CHECK(wait_for([&] { return x.board.tx_result().received == before + 4 * 1440; }));
    // nothing to end
    CHECK(x.write(t, 0, 0, SOAPY_SDR_END_BURST, 100000) == 0);
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    const TxResult r = x.board.tx_result();
    CHECK(r.received == before + 4 * 1440);
    CHECK((r.eob_ends ==
           std::vector<uint64_t>{before + 1440, before + 2 * 1440, before + 4 * 1440}));
    CHECK(std::all_of(r.data.end() - 1440, r.data.end(), [](uint8_t b) { return b == 0; }));
    CHECK(x.status(20000) == SOAPY_SDR_TIMEOUT);
    x.dev->deactivateStream(x.s);

    // a second session starts from zero
    CHECK(x.dev->activateStream(x.s) == 0);
    CHECK(x.write(t, 0, 720, SOAPY_SDR_END_BURST, 100000) == 720);
    x.dev->deactivateStream(x.s);
    CHECK(x.board.tx_result().data.size() == 2880 && x.board.tx_result().gaps == 0);
    printf("tx underflow and end of burst\n");
}

static void test_stop_while_blocked()
{
    {
        context = "stop during writeStream";
        BoardOptions o;
        o.tx_byte_rate = 1000;  // the window stays closed
        TxSetup x(o, "tezuka_format=CS16");
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, 360 * 300, 10);
        std::atomic<int> last(1);
        std::thread writer([&] {
            size_t done = 0;
            while (last > 0)
            {
                last = x.write(t, done % 1000, 100000, 0, 30000000);
                done += 1;
            }
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(60));
        x.board.status_mute = true;  // nothing from the board wakes the threads
        std::thread status([&] { CHECK(x.status(30000000) == SOAPY_SDR_TIMEOUT); });
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        const tclk::time_point begin = tclk::now();
        CHECK(x.dev->deactivateStream(x.s) == 0);
        CHECK(seconds_since(begin) < 0.3);
        writer.join();
        status.join();
        CHECK(seconds_since(begin) < 0.6);
        CHECK(last == SOAPY_SDR_STREAM_ERROR);
        CHECK(!x.board.tx_running());
        x.board.status_mute = false;
        CHECK(x.write(t, 0, 10, 0, 1000) == SOAPY_SDR_STREAM_ERROR);
        CHECK(x.dev->activateStream(x.s) == 0);
        CHECK(x.write(t, 0, 10, 0, 1000) == 10);
    }
    {
        context = "board hangs up during writeStream";
        BoardOptions o;
        o.tx_byte_rate = 1000;
        TxSetup x(o, "tezuka_format=CS16");
        const TxSignal t = make_tx(SOAPY_SDR_CS16, REF_CS16, 1, 360 * 300, 10);
        x.write(t, 0, 100000, 0, 1000);
        x.board.drop_connections();
        int r = 1;
        for (int k = 0; k < 10 && r >= 0; k++)
            r = x.write(t, 0, 100000, 0, 100000);
        CHECK(r == SOAPY_SDR_STREAM_ERROR);
        CHECK(x.dev->activateStream(x.s) == 0);
        CHECK(x.write(t, 0, 1000, 0, 1000) == 1000);
    }
    {
        context = "stop during readStream";
        BoardOptions o;  // no RX data at all
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board));
        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(s) == 0);
        std::atomic<int> last(1);
        std::thread reader([&] {
            std::vector<int16_t> b(2000);
            void *ptrs[1] = {b.data()};
            int flags = 0;
            long long t = 0;
            last = dev->readStream(s, ptrs, 1000, flags, t, 30000000);
        });
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
        const tclk::time_point begin = tclk::now();
        CHECK(dev->deactivateStream(s) == 0);
        reader.join();
        CHECK(seconds_since(begin) < 0.3);
        CHECK(last == SOAPY_SDR_TIMEOUT);

        context = "board hangs up during readStream";
        CHECK(dev->activateStream(s) == 0);
        board.drop_connections();
        std::vector<int16_t> b(2000);
        void *ptrs[1] = {b.data()};
        int flags = 0;
        long long t = 0;
        for (int k = 0; k < 3; k++)  // not only once
            CHECK(dev->readStream(s, ptrs, 1000, flags, t, 100000) == SOAPY_SDR_STREAM_ERROR);
        CHECK(dev->activateStream(s) == 0);
        CHECK(dev->readStream(s, ptrs, 1000, flags, t, 1000) == SOAPY_SDR_TIMEOUT);
        dev->closeStream(s);
    }
    printf("stop during blocking calls\n");
}

// One stream per direction; handles of closed streams stay invalid
static void test_stream_handles()
{
    BoardOptions o;
    for (const bool udp : {true, false})
    {
        FakeBoard board(o);
        fake_iio.reset();
        const Dev dev = open_device(udp ? udp_args(board) : std::string("tezuka_format=CS16"));
        for (const int dir : {SOAPY_SDR_RX, SOAPY_SDR_TX})
        {
            context = std::string("handles ") + (udp ? "udp" : "iio") + (dir ? " rx" : " tx");
            SoapySDR::Stream *a = dev->setupStream(dir, SOAPY_SDR_CS16, {0});
            CHECK(dev->activateStream(a) == 0);
            CHECK(contains(error_of([&] { dev->setupStream(dir, SOAPY_SDR_CS16, {1}); }),
                           "closeStream"));
            CHECK(dev->getStreamMTU(a) != 0 && dev->deactivateStream(a) == 0);  // not disturbed
            dev->closeStream(a);

            SoapySDR::Stream *b = dev->setupStream(dir, SOAPY_SDR_CS16, {1});
            CHECK(a != b);
            CHECK(dev->activateStream(a) == SOAPY_SDR_STREAM_ERROR);
            dev->closeStream(a);
            CHECK(dev->activateStream(b) == 0);
            dev->closeStream(b);
        }
    }
    printf("stream handles\n");
}

// The next stream gets the port and the channels although a reader still holds the old one
static void test_reopen_with_reader()
{
    BoardOptions o;
    for (const bool udp : {true, false})
    {
        context = std::string("reopen with a reader, ") + (udp ? "udp" : "iio");
        FakeBoard board(o);
        fake_iio.reset();
        const Dev dev = open_device(udp ? udp_args(board) : std::string("tezuka_format=CS16"));
        std::atomic<SoapySDR::Stream *> current(nullptr);
        std::atomic<bool> quit(false);
        std::thread reader([&] {
            std::vector<int16_t> b0(2000), b1(2000);
            void *ptrs[2] = {b0.data(), b1.data()};
            int flags = 0;
            long long t = 0;
            while (!quit)
                dev->readStream(current, ptrs, 1000, flags, t, 100);
        });
        int refused = 0, wrong = 0;
        for (int k = 0; k < 200; k++)
        {
            const unsigned mask = 1 + unsigned(k) % 3;
            try
            {
                current = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, channel_list(mask));
            }
            catch (const std::exception &)
            {
                refused++;
                continue;
            }
            if (dev->activateStream(current) != 0)
                refused++;
            if (fake_iio.rx_enabled() != (mask & 1) * 3 + (mask >> 1) * 12)
                wrong++;
            dev->closeStream(current);
        }
        quit = true;
        reader.join();
        CHECK(refused == 0);
        CHECK(wrong == 0);
    }
    printf("reopen with a reader\n");
}

static void test_duplex()
{
    context = "duplex";
    BoardOptions o;
    o.rx_stream = make_rx_stream;
    o.tx_byte_rate = 20e6;
    FakeBoard board(o);
    const Dev dev = open_device(udp_args(board, "tezuka_format=CS12"));
    SoapySDR::Stream *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, {1, 0});
    SoapySDR::Stream *tx = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CF32, {1, 0});
    const size_t n = 1000000;  // 6 MB, 0.3 s
    const TxSignal t = make_tx(SOAPY_SDR_CF32, REF_CS12, 2, n, 11);
    CHECK(dev->activateStream(tx) == 0);
    std::thread writer([&] { write_all(*dev, tx, t, SOAPY_SDR_CF32, true, 50000); });
    const size_t bytes = make_rx_stream(REF_CS12, 3).size();
    const std::vector<size_t> expected = rx_expected(REF_CS12, 2, 1440, bytes, {});
    for (int k = 0; k < 3; k++)  // RX sessions come and go while TX runs
    {
        CHECK(dev->activateStream(rx) == 0);
        const RxRun r = read_all(*dev, rx, SOAPY_SDR_CF32, 2, expected.size());
        CHECK(r.overflow_at.empty());
        check_rx(r, expected, REF_CS12, SOAPY_SDR_CF32, {1, 0});  // the caller's order
        CHECK(dev->deactivateStream(rx) == 0);
        dev->setGain(SOAPY_SDR_TX, 1, 50);
    }
    writer.join();
    CHECK(dev->deactivateStream(tx) == 0);
    TxSignal swapped = t;  // buffer 0 is channel B
    std::swap(swapped.wire[0], swapped.wire[1]);
    const TxResult r = board.tx_result();
    check_bytes(r.data, tx_expected(swapped, REF_CS12, 1440));
    CHECK(r.drops + r.gaps == 0);
    dev->closeStream(rx);
    dev->closeStream(tx);
    printf("duplex from two threads\n");
}

static void test_tx_iio()
{
    for (const char *format : FORMATS)
        for (const unsigned mask : {1u, 2u, 3u})
            for (const RefWire wire : WIRES)  // must not matter: IIO TX is always CS16
            {
                context = std::string("tx iio ") + format + " mask " + std::to_string(mask);
                fake_iio.reset();
                const std::vector<size_t> chans = channel_list(mask);
                const Dev dev = open_device(std::string("tezuka_format=") + WIRE_NAMES[wire]);
                SoapySDR::Kwargs args;
                args["bufflen"] = "4096";
                SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_TX, format, chans, args);
                std::vector<std::string> enabled;
                for (const size_t c : chans)
                    for (const size_t k : {0, 1})
                        enabled.push_back("voltage" + std::to_string(2 * c + k));
                CHECK(fake_iio.enabled == enabled);
                CHECK(dev->activateStream(s) == 0);
                const size_t n = 10000;
                const TxSignal t = make_tx(format, REF_CS16, chans.size(), n, 12);
                CHECK(write_all(*dev, s, t, format, false) == n);
                CHECK(fake_iio.tx_pushes == 2);
                CHECK(dev->deactivateStream(s) == 0);  // pushes the rest
                const size_t bytes = 4096 * 4 * chans.size();
                check_bytes(fake_iio.tx_data, tx_expected(t, REF_CS16, bytes));

                // end-of-burst pushes at once
                CHECK(dev->activateStream(s) == 0);
                fake_iio.tx_data.clear();
                const TxSignal b = make_tx(format, REF_CS16, chans.size(), 50, 13);
                CHECK(write_all(*dev, s, b, format, true) == 50);
                check_bytes(fake_iio.tx_data, tx_expected(b, REF_CS16, bytes));
                size_t m = 0;
                int f = 0;
                long long ns = 0;
                CHECK(dev->readStreamStatus(s, m, f, ns, 0) == SOAPY_SDR_NOT_SUPPORTED);
                dev->closeStream(s);
            }
    fake_iio.reset();
    printf("tx iio\n");
}

// ------------------------------------------------------------ settings

static void test_sample_rate()
{
    BoardOptions o;
    FakeBoard board(o);
    fake_iio.reset();
    {
        context = "sample rate";
        const Dev dev = open_device(udp_args(board));
        CHECK(dev->getSettingInfo(SOAPY_SDR_RX, 0).size() == 1);
        CHECK(dev->getSettingInfo(SOAPY_SDR_RX, 1)[0].key == "decimation");
        CHECK(dev->getSettingInfo(SOAPY_SDR_TX, 0)[0].key == "interpolation");
        CHECK(dev->getSettingInfo(SOAPY_SDR_TX, 0)[0].options.size() == 4);
        CHECK(dev->readSetting(SOAPY_SDR_RX, 0, "decimation") == "1");

        dev->setSampleRate(SOAPY_SDR_RX, 0, 5e6);
        CHECK(fake_iio.phy_rate == 5000000 && dev->getSampleRate(SOAPY_SDR_RX, 0) == 5e6);
        dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "8");  // the host rate stays
        CHECK(fake_iio.phy_rate == 40000000 && dev->getSampleRate(SOAPY_SDR_RX, 1) == 5e6);
        CHECK(dev->readSetting(SOAPY_SDR_RX, 1, "decimation") == "8");
        CHECK(dev->getSampleRate(SOAPY_SDR_TX, 0) == 40e6);  // one AD9361 rate

        dev->writeSetting(SOAPY_SDR_TX, 0, "interpolation", 4);  // template overload
        CHECK(fake_iio.phy_rate == 40000000 && dev->getSampleRate(SOAPY_SDR_TX, 0) == 10e6);
        dev->setSampleRate(SOAPY_SDR_TX, 0, 2e6);
        CHECK(fake_iio.phy_rate == 8000000);
        CHECK(dev->getSampleRate(SOAPY_SDR_RX, 0) == 1e6);  // the real one, not the wish

        // above 61.44 MSPS in the AD9361: refused, nothing changed
        const std::string e = error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 10e6); });
        CHECK(contains(e, "80 MSPS") && contains(e, "61.44"));
        CHECK(fake_iio.phy_rate == 8000000);
        CHECK(error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 7.68e6); }).empty());
        CHECK(fake_iio.phy_rate == 61440000);
        CHECK(!error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 60e3); }).empty());
        CHECK(!error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 0); }).empty());
        CHECK(!error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, NAN); }).empty());

        const SoapySDR::RangeList range = dev->getSampleRateRange(SOAPY_SDR_RX, 0);
        CHECK(range.size() == 1 && range[0].maximum() == 7.68e6);
        CHECK(std::fabs(range[0].minimum() - 25e6 / 384) < 1);
        CHECK(error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, range[0].minimum()); }).empty());
        CHECK(fake_iio.phy_rate == 520834);
        const std::vector<double> list = dev->listSampleRates(SOAPY_SDR_RX, 0);
        CHECK(list.front() == 0.125e6 && list.back() == 7.68e6);
        CHECK(std::is_sorted(list.begin(), list.end()));

        // both to a pair that neither old partner allows: the factor first
        for (int k = 0; k < 2; k++)
        {
            dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "1");
            dev->setSampleRate(SOAPY_SDR_RX, 0, 10e6);
            CHECK(contains(error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 100e3); }),
                           "set decimation first"));
            dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "8");
            CHECK(fake_iio.phy_rate == 10000000);  // untouched, and reported as it is
            CHECK(dev->getSampleRate(SOAPY_SDR_RX, 0) == 1.25e6);
            dev->setSampleRate(SOAPY_SDR_RX, 0, 100e3);
            CHECK(fake_iio.phy_rate == 800000 && dev->getSampleRate(SOAPY_SDR_RX, 0) == 100e3);
        }

        // a factor the requested rate does not allow
        dev->setSampleRate(SOAPY_SDR_RX, 0, 5e6);
        dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "1");
        dev->setSampleRate(SOAPY_SDR_RX, 0, 40e6);
        dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "2");
        CHECK(fake_iio.phy_rate == 40000000 && dev->getSampleRate(SOAPY_SDR_RX, 0) == 20e6);
        dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "1");
        for (const char *bad : {"3", "16", "0", "", "x2"})
            CHECK(
                !error_of([&] { dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", bad); }).empty());
        CHECK(!error_of([&] { dev->writeSetting(SOAPY_SDR_TX, 0, "decimation", "2"); }).empty());

        // not while streaming
        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        dev->setSampleRate(SOAPY_SDR_RX, 0, 5e6);
        CHECK(dev->activateStream(s) == 0);
        CHECK(contains(error_of([&] { dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "2"); }),
                       "active"));
        CHECK(error_of([&] { dev->writeSetting(SOAPY_SDR_TX, 0, "interpolation", "2"); }).empty());
        dev->deactivateStream(s);
        CHECK(error_of([&] { dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "2"); }).empty());
        dev->closeStream(s);
    }
    {
        context = "x8 of the old designs";
        fake_iio.reset();
        fake_iio.x8_offered = true;
        Dev dev = open_device("tezuka_format=CS16");
        CHECK(dev->getSettingInfo(SOAPY_SDR_RX, 0).empty());
        dev->setSampleRate(SOAPY_SDR_RX, 0, 250e3);
        CHECK(fake_iio.phy_rate == 2000000 && fake_iio.x8_rx);
        CHECK(dev->getSampleRate(SOAPY_SDR_RX, 0) == 250e3);
        CHECK(std::fabs(dev->getSampleRateRange(SOAPY_SDR_RX, 0)[0].minimum() - 25e6 / 384) < 1);
        dev->setSampleRate(SOAPY_SDR_RX, 0, 3e6);
        CHECK(fake_iio.phy_rate == 3000000 && !fake_iio.x8_rx);

        fake_iio.x8_offered = false;
        dev.reset();
        dev = open_device("tezuka_format=CS16");
        CHECK(contains(error_of([&] { dev->setSampleRate(SOAPY_SDR_RX, 0, 250e3); }), "too low"));
    }
    fake_iio.reset();
    printf("sample rates and settings\n");
}

static void test_capabilities()
{
    {
        context = "old firmware";
        BoardOptions o;
        o.old_firmware = true;
        o.rx_stream = make_rx_stream;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board, "tezuka_format=CS12"));
        SoapySDR::Stream *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(s) == 0);
        CHECK((board.commands() ==
               std::vector<std::string>{"START " + RX_PORT + " cs12 path=pl"}));  // as before
        CHECK(read_all(*dev, s, SOAPY_SDR_CS16, 1, 1000).samples >= 1000);
        dev->closeStream(s);
        CHECK(contains(error_of([&] { dev->writeSetting(SOAPY_SDR_RX, 0, "decimation", "2"); }),
                       "no decimation"));
        CHECK(contains(error_of([&] { dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, {0, 1}); }),
                       "channel 0 only"));
        CHECK(contains(error_of([&] { dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16); }),
                       "tezuka_tx_transport=iio"));
        CHECK(contains(error_of([&] { open_device(udp_args(board, "decimation=4")); }),
                       "no decimation"));
    }
    {
        context = "limits";
        BoardOptions o;
        o.decim = 2;
        FakeBoard board(o);
        CHECK(contains(error_of([&] { open_device(udp_args(board, "decimation=4")); }),
                       "limited to 2"));
        CHECK(error_of([&] { open_device(udp_args(board, "decimation=2")); }).empty());
        CHECK(contains(error_of([&] { open_device("decimation=2"); }), "tezuka_udp_path=pl"));
        CHECK(contains(error_of([&] { open_device("interpolation=2"); }),
                       "tezuka_tx_transport=udp"));
    }
    for (const char *format : {"AD8-B32", "AD6-B32"})
    {
        context = format;
        const std::string mode = format == std::string("AD8-B32") ? "ad8-b32" : "ad6-b32";
        const std::string arg = std::string("tezuka_format=") + format;
        BoardOptions o;
        o.rx_pattern = PATTERN_SAW;
        o.phy_rate = [] { return 5e6; };
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board, arg));
        SoapySDR::Stream *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, {0, 1});
        SoapySDR::Stream *tx = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(rx) == 0 && dev->activateStream(tx) == 0);
        const std::vector<std::string> sent = board.commands();
        CHECK(contains(sent[sent.size() - 2], " " + mode + " path=pl channels=3 payload=") &&
              contains(sent.back(), "TXSTART ") && contains(sent.back(), " " + mode));
        const RxRun r = read_all(*dev, rx, SOAPY_SDR_CS16, 2, 20000);
        CHECK(r.samples >= 20000);
        const int period = mode == "ad8-b32" ? 128 : 32;
        for (size_t k = 0; k < r.samples; k++)
        {
            const int i = int(k) % period - period / 2;
            if (!rx_matches(SOAPY_SDR_CS16, &r.data[0][4 * k], {i, -1 - i}) ||
                !rx_matches(SOAPY_SDR_CS16, &r.data[1][4 * k], {-1 - i, i}))
            {
                CHECK(!"RX sample mismatch");
                break;
            }
        }
        dev->closeStream(rx);
        dev->closeStream(tx);
        CHECK(contains(error_of([&] { open_device(arg); }), "tezuka_udp_path=pl"));
        CHECK(contains(
            error_of([&] { open_device(udp_args(board, arg + ",tezuka_udp_path=kernel")); }),
            "tezuka_udp_path=pl"));

        o.adlns = false;
        FakeBoard plain(o);
        const Dev old = open_device(udp_args(plain, arg));
        for (const int direction : {SOAPY_SDR_RX, SOAPY_SDR_TX})
            CHECK(contains(error_of([&] { old->setupStream(direction, SOAPY_SDR_CS16); }),
                           std::string("no ") + format));
    }
    {
        context = "busy";
        BoardOptions o;
        o.busy = true;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board));
        SoapySDR::Stream *tx = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16);
        SoapySDR::Stream *rx = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16);
        CHECK(dev->activateStream(tx) == SOAPY_SDR_STREAM_ERROR);
        CHECK(dev->activateStream(rx) == SOAPY_SDR_STREAM_ERROR);
        // the local oscillators belong to the program that streams
        dev->closeStream(tx);
        dev->closeStream(rx);
        for (const char *lo : {"altvoltage0", "altvoltage1"})
            CHECK(fake_iio.attr("ad9361-phy", lo, true, "powerdown") == "0");
    }
    {
        context = "not busy";
        BoardOptions o;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board));
        for (const int direction : {SOAPY_SDR_TX, SOAPY_SDR_RX})
        {
            SoapySDR::Stream *s = dev->setupStream(direction, SOAPY_SDR_CS16);
            CHECK(dev->activateStream(s) == 0);
            dev->closeStream(s);
        }
        for (const char *lo : {"altvoltage0", "altvoltage1"})
            CHECK(fake_iio.attr("ad9361-phy", lo, true, "powerdown") == "1");
    }
    {
        context = "no free control connection";
        BoardOptions o;
        o.refuse = 1;
        FakeBoard board(o);
        const Dev dev = open_device(udp_args(board));
        const std::string e = error_of([&] { dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16); });
        CHECK(contains(e, "ERR busy") && !contains(e, "firmware"));
        // and it is not taken for the capabilities of the board
        CHECK(error_of([&] { dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16); }).empty());
    }
    {
        context = "transports";
        BoardOptions o;
        FakeBoard board(o);
        fake_iio.reset();
        // TX over UDP with RX over IIO, and the other way round
        const Dev a = open_device("tezuka_tx_transport=udp,tezuka_udp_ctrl_port=" +
                                  std::to_string(board.port()));
        CHECK(a->activateStream(a->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16)) == 0);
        CHECK(board.tx_running());
        CHECK(a->getSettingInfo(SOAPY_SDR_RX, 0).empty());
        CHECK(a->getSettingInfo(SOAPY_SDR_TX, 0).size() == 1);
        const Dev b = open_device(udp_args(board, "tezuka_tx_transport=iio"));
        b->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16);
        CHECK(fake_iio.enabled.size() == 2);
        CHECK(!error_of([&] { open_device("tezuka_tx_transport=usb"); }).empty());
    }
    {
        context = "channels";
        fake_iio.reset();
        const Dev dev = open_device("tezuka_format=CS16");
        CHECK(dev->getNumChannels(SOAPY_SDR_RX) == 2 && dev->getNumChannels(SOAPY_SDR_TX) == 2);
        for (const std::vector<size_t> &bad :
             {std::vector<size_t>{0, 0}, std::vector<size_t>{2}, std::vector<size_t>{0, 1, 0}})
            CHECK(!error_of([&] { dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CS16, bad); }).empty());
        dev->setGain(SOAPY_SDR_RX, 0, 10);
        dev->setGain(SOAPY_SDR_RX, 1, 20);
        CHECK(dev->getGain(SOAPY_SDR_RX, 0, "PGA") == 10 &&
              dev->getGain(SOAPY_SDR_RX, 1, "PGA") == 20);
        dev->setGain(SOAPY_SDR_TX, 1, 89);
        CHECK(fake_iio.attr("ad9361-phy", "voltage1", true, "hardwaregain") == "0");
        dev->setGainMode(SOAPY_SDR_RX, 1, true);
        CHECK(!dev->getGainMode(SOAPY_SDR_RX, 0) && dev->getGainMode(SOAPY_SDR_RX, 1));
        double full = 0;
        CHECK(dev->getNativeStreamFormat(SOAPY_SDR_RX, 0, full) == SOAPY_SDR_CS16 && full == 2048);
        CHECK(dev->getNativeStreamFormat(SOAPY_SDR_TX, 0, full) == SOAPY_SDR_CS16 &&
              full == 32768);
    }
    {
        context = "one channel";
        fake_iio.two_channels = false;
        const Dev dev = open_device("tezuka_format=CS16");
        CHECK(dev->getNumChannels(SOAPY_SDR_RX) == 1);
        CHECK(!error_of([&] { dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16, {1}); }).empty());
        CHECK(!error_of([&] { dev->setGain(SOAPY_SDR_TX, 1, 5); }).empty());
        fake_iio.reset();
    }
    printf("capabilities and channels\n");
}

static void test_radio_defaults()
{
    context = "radio defaults";
    fake_iio.reset();
    const Dev dev = open_device("tezuka_format=CS16");
    const auto attr = [](const char *channel, const bool output, const char *name) {
        return fake_iio.attr("ad9361-phy", channel, output, name);
    };
    // the module sets up the radio when it is opened
    CHECK(attr("voltage0", false, "rf_port_select") == "A_BALANCED");
    CHECK(attr("voltage0", true, "rf_port_select") == "A");
    CHECK(attr("voltage0", false, "gain_control_mode") == "manual");
    CHECK(attr("voltage1", false, "gain_control_mode") == "manual");
    CHECK(attr("voltage0", false, "rf_bandwidth") == "18000000");

    // 0 = automatic: as wide as the sample rate, also after the rate has changed
    dev->setSampleRate(SOAPY_SDR_RX, 0, 5e6);
    dev->setBandwidth(SOAPY_SDR_RX, 0, 0);
    CHECK(dev->getBandwidth(SOAPY_SDR_RX, 0) == 5e6);
    dev->setSampleRate(SOAPY_SDR_RX, 0, 3e6);
    CHECK(dev->getBandwidth(SOAPY_SDR_RX, 0) == 3e6);
    CHECK(dev->getBandwidth(SOAPY_SDR_TX, 0) == 18e6);
    dev->setBandwidth(SOAPY_SDR_RX, 0, 2e6);
    dev->setSampleRate(SOAPY_SDR_RX, 0, 4e6);
    CHECK(dev->getBandwidth(SOAPY_SDR_RX, 0) == 2e6);
    dev->setBandwidth(SOAPY_SDR_RX, 0, 100e6);
    CHECK(dev->getBandwidth(SOAPY_SDR_RX, 0) == 56e6);
    printf("radio defaults and bandwidth\n");
}

// One thread closes a USB device while another opens it
static void test_shared_context()
{
    context = "shared context";
    fake_iio.reset();
    std::atomic<int> failed(0);
    const auto open_often = [&] {
        for (int k = 0; k < 100; k++)
            if (!error_of([] { Radio radio("usb:1.2.5"); }).empty())
                failed++;
    };
    std::thread other(open_often);
    open_often();
    other.join();
    CHECK(failed == 0);
    printf("shared context\n");
}

static void test_find()
{
    context = "find";
    const SoapySDR::FindFunction find = SoapySDR::Registry::listFindFunctions().at("tezuka");
    FakeBoard board((BoardOptions()));
    const std::string port = ",tezuka_udp_ctrl_port=" + std::to_string(board.port());
    const auto search = [&](const std::string &args) {
        fake_iio.reset();
        return find(SoapySDR::KwargsFromString(args + port));
    };

    // SoapySDR searches before every open: with an address that must not search the network
    for (const std::string address : {"uri=ip:127.0.0.1", "hostname=127.0.0.1"})
    {
        const auto found = search(address + ",tezuka_transport=udp,tezuka_udp_path=pl");
        CHECK(found.size() == 1 && fake_iio.scans == 0);
        CHECK(fake_iio.opened == std::vector<std::string>{"ip:127.0.0.1"});
        CHECK(search(address).size() == 2);  // libiio, and the FPGA
    }
    CHECK(search("uri=ip:127.0.0.1").at(0).at("uri") == "ip:127.0.0.1");

    // a name is looked up for libiio, but stays in the arguments
    const auto named = search("uri=ip:localhost");
    CHECK(named.size() == 2 && named.at(0).at("uri") == "ip:localhost");
    CHECK(fake_iio.opened == std::vector<std::string>{"ip:127.0.0.1"});

    CHECK(!search("").empty() && fake_iio.scans > 0);
    CHECK(ipv4_uri("ip:localhost:30431") == "ip:127.0.0.1:30431");
    CHECK(ipv4_uri("ip:[::1]") == "ip:[::1]" && ipv4_uri("usb:1.2.5") == "usb:1.2.5");
    CHECK(ipv4_uri("ip:no-such-host.invalid") == "ip:no-such-host.invalid");
    printf("find\n");
}

int main(int argc, char **argv)
{
    // the tests provoke warnings and errors on purpose
    SoapySDR_setLogLevel(argc > 1 ? SOAPY_SDR_DEBUG : SOAPY_SDR_FATAL);
    (void)argv;
    test_sample_rate();
    test_capabilities();
    test_radio_defaults();
    test_shared_context();
    test_find();
    test_tx_iio();
    test_rx_iio();
    test_rx_udp();
    test_rx_loss();
    test_rx_cs12_sync();
    test_tx_udp();
    test_tx_flow();
    test_tx_window();
    test_tx_loss();
    test_tx_stall();
    test_tx_bursts();
    test_stop_while_blocked();
    test_stream_handles();
    test_reopen_with_reader();
    test_duplex();
    printf(failures == 0 ? "PASS\n" : "FAIL: %d checks\n", failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
