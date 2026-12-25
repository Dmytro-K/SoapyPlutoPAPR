// SPDX-License-Identifier: MIT
#include "fake_board.hpp"
#include "iqnet/iqnet_proto.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <sstream>
#include <stdexcept>

// ------------------------------------------------------------ reference wire encoding

static void put16(std::vector<uint8_t> &v, const int x)
{
    v.push_back(uint8_t(x & 0xff));
    v.push_back(uint8_t((x >> 8) & 0xff));
}

// eight 12 bit samples as 12 bytes, most significant bit first, one bit at a time
static std::vector<uint8_t> bits12(const std::vector<int> &x)
{
    std::vector<uint8_t> out(12, 0);
    for (size_t n = 0; n < 96; n++)
        if ((x[n / 12] >> (11 - n % 12)) & 1)
            out[n / 8] = uint8_t(out[n / 8] | (0x80 >> (n % 8)));
    return out;
}

static bool is_adlns(const RefWire wire)
{
    return wire == REF_AD8 || wire == REF_AD6;
}

size_t ref_unit_bytes(const RefWire wire, const size_t nch)
{
    switch (wire)
    {
        case REF_CS16:
            return 4 * nch;
        case REF_CS12:
            return 24 * nch;
        case REF_CS8:
            return 2 * nch;
        case REF_AD8:
            return 2 * 33 * nch;
        case REF_AD6:
            return 2 * 25 * nch;
    }
    return 0;
}

size_t ref_unit_samples(const RefWire wire)
{
    return is_adlns(wire) ? 32 : wire == REF_CS12 ? 8 : 1;
}

// The value of an ADLNS code, from the formula instead of tables: integers up to the first
// quarter of the codes, then steps of a constant ratio, both times 2^scale
static int adlns_value(const RefWire wire, const unsigned code, const unsigned scale)
{
    const int half = wire == REF_AD8 ? 128 : 32, linear = half / 2;
    const int number = int(code) % half;
    const double resolution = wire == REF_AD8 ? 256 : 1024;
    double level = number;
    if (number > linear)
        level =
            std::floor(linear * std::pow(1 + 1.0 / linear, number - linear) * resolution + 0.5) /
            resolution;
    const int v = int(std::floor(level * double(1u << std::min(scale, 12u)) + 0.5));
    return int(code) >= half ? -v : v;
}

// one rail, without prediction, with the code that is closest
static std::vector<uint8_t> adlns_block(const RefWire wire, const std::vector<int> &x)
{
    const unsigned bits = wire == REF_AD8 ? 8 : 6, top = (1u << (bits - 1)) - 1;
    int peak = 0;
    for (const int v : x)
        peak = std::max(peak, std::abs(v));
    unsigned scale = 0;
    while (adlns_value(wire, top, scale) < peak)
        scale++;
    std::vector<uint8_t> out(1 + 4 * bits, 0);
    out[0] = uint8_t(0x80 | scale);
    for (size_t k = 0; k < x.size(); k++)
    {
        unsigned best = 0;
        for (unsigned code = 0; code < 1u << bits; code++)
            if (std::abs(adlns_value(wire, code, scale) - x[k]) <
                std::abs(adlns_value(wire, best, scale) - x[k]))
                best = code;
        for (unsigned bit = 0; bit < bits; bit++)
        {
            const size_t at = k * bits + bit;
            out[1 + at / 8] = uint8_t(out[1 + at / 8] | (best >> bit & 1) << (at % 8));
        }
    }
    return out;
}

static std::vector<int16_t> adlns_decode_all(const RefWire wire, const size_t nch,
                                             const uint8_t *d, const size_t len, int *previous)
{
    const unsigned bits = wire == REF_AD8 ? 8 : 6;
    const size_t rails = 2 * nch, bytes = 1 + 4 * bits;
    const size_t units = len / (rails * bytes);
    std::vector<int16_t> out(units * 32 * rails);
    for (size_t b = 0; b < units * rails; b++, d += bytes)
    {
        int &y = previous[b % rails];
        if (d[0] & 0x40)
            y = 0;
        for (size_t k = 0; k < 32; k++)
        {
            unsigned code = 0;
            for (unsigned bit = 0; bit < bits; bit++)
                code |= (d[1 + (k * bits + bit) / 8] >> ((k * bits + bit) % 8) & 1u) << bit;
            // 15/16 of the last value, rounded
            const int p = d[0] & 0x80 ? 0 : y - int(std::floor((y + 8) / 16.0));
            y = std::min(std::max(p + adlns_value(wire, code, d[0] & 15), -32768), 32767);
            out[(b / rails * 32 + k) * rails + b % rails] = int16_t(y);
        }
    }
    return out;
}

std::vector<uint8_t> ref_encode(const RefWire wire, const std::vector<std::vector<RefIq>> &chan)
{
    std::vector<uint8_t> out;
    const size_t n = chan[0].size();
    if (is_adlns(wire))
    {
        for (size_t k = 0; k < n; k += 32)
            for (const auto &c : chan)
                for (const bool q : {false, true})
                {
                    std::vector<int> x;
                    for (size_t j = k; j < k + 32; j++)
                        x.push_back(q ? c[j].q : c[j].i);
                    const std::vector<uint8_t> b = adlns_block(wire, x);
                    out.insert(out.end(), b.begin(), b.end());
                }
        return out;
    }
    if (wire == REF_CS12)
    {
        for (size_t k = 0; k < n; k += 8)
        {
            std::vector<std::vector<uint8_t>> rails;
            for (const auto &c : chan)
            {
                std::vector<int> i, q;
                for (size_t j = 0; j < 8; j++)
                {
                    i.push_back(c[k + j].i);
                    q.push_back(c[k + j].q);
                }
                rails.push_back(bits12(i));
                rails.push_back(bits12(q));
            }
            for (size_t w = 0; w < 6; w++)
                for (const auto &r : rails)
                {
                    out.push_back(r[2 * w]);
                    out.push_back(r[2 * w + 1]);
                }
        }
        return out;
    }
    for (size_t k = 0; k < n; k++)
        for (const auto &c : chan)
        {
            if (wire == REF_CS16)
            {
                put16(out, c[k].i);
                put16(out, c[k].q);
            }
            else
            {
                out.push_back(uint8_t(c[k].i & 0xff));
                out.push_back(uint8_t(c[k].q & 0xff));
            }
        }
    return out;
}

std::vector<uint8_t> ref_sync_burst(const size_t nch, const uint32_t counter)
{
    uint8_t one[24] = {0xA1, 0x5C, 0x1E, 0xAB, 0xD2, 0xC5, 0xEF, 0x12, 0x37, 0x9A,
                       0x4D, 0x6B, 0xE1, 0xF0, 0x8A, 0x3C, 0x56, 0x7D, 0x91, 0x24};
    for (int k = 0; k < 4; k++)
        one[20 + k] = uint8_t(counter >> (8 * k));
    std::vector<uint8_t> out;
    for (size_t w = 0; w < 6; w++)
        for (size_t c = 0; c < nch; c++)
            out.insert(out.end(), one + 4 * w, one + 4 * w + 4);
    return out;
}

std::vector<int16_t> ref_decode_tx(const RefWire wire, const size_t nch, const uint8_t *d,
                                   const size_t len, int *previous)
{
    std::vector<int16_t> out;
    if (is_adlns(wire))
    {
        int zero[4] = {0, 0, 0, 0};
        return adlns_decode_all(wire, nch, d, len, previous != nullptr ? previous : zero);
    }
    if (wire == REF_CS8)
    {
        for (size_t k = 0; k < len; k++)
            out.push_back(int16_t(d[k] << 8));
        return out;
    }
    if (wire == REF_CS16)
    {
        for (size_t k = 0; k + 1 < len; k += 2)
            out.push_back(int16_t(d[k] | d[k + 1] << 8));
        return out;
    }
    const size_t rails = 2 * nch;
    for (size_t p = 0; p + 12 * rails <= len; p += 12 * rails)
        for (size_t n = 0; n < 8; n++)
            for (size_t r = 0; r < rails; r++)
            {
                // the bytes of a rail come in pairs, the bits most significant first
                int v = 0;
                for (size_t bit = 12 * n; bit < 12 * n + 12; bit++)
                {
                    const size_t byte = bit / 8;
                    v = v << 1 |
                        (d[p + (byte / 2 * rails + r) * 2 + byte % 2] >> (7 - bit % 8) & 1);
                }
                out.push_back(int16_t(v << 4));
            }
    return out;
}

// ------------------------------------------------------------ helpers

static void le(uint8_t *p, uint64_t v, const int bytes)
{
    for (int i = 0; i < bytes; i++, v >>= 8)
        p[i] = uint8_t(v);
}

static uint64_t le(const uint8_t *p, const int bytes)
{
    uint64_t v = 0;
    for (int i = bytes; i-- > 0;)
        v = v << 8 | p[i];
    return v;
}

static bool has(const std::vector<size_t> &v, const size_t x)
{
    return std::find(v.begin(), v.end(), x) != v.end();
}

static std::string option(const std::string &line, const std::string &key, const std::string &def)
{
    std::istringstream s(line);
    std::string t;
    while (s >> t)
        if (t.compare(0, key.size() + 1, key + "=") == 0)
            return t.substr(key.size() + 1);
    return def;
}

// ------------------------------------------------------------ control

FakeBoard::FakeBoard(const BoardOptions &options) : opt(options)
{
    listener = tcp_listen(opt.port);
    ctrl_port = local_port(listener);
    server = std::thread(&FakeBoard::serve, this);
}

FakeBoard::~FakeBoard()
{
    quit = true;
    server.join();
    stop_rx();
    stop_tx();
    close_socket(listener);
}

std::vector<std::string> FakeBoard::commands()
{
    std::lock_guard<std::mutex> lock(mutex);
    return log;
}

void FakeBoard::drop_connections()
{
    kick = true;
    while (kick)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
}

void FakeBoard::serve()
{
    struct Conn
    {
        Socket socket;
        std::string in;
    };
    std::vector<Conn> conns;
    int refused = 0;
    auto hang_up = [&](const size_t k) {
        if (rx_owner == conns[k].socket)
            stop_rx();
        if (tx_owner == conns[k].socket)
            stop_tx();
        close_socket(conns[k].socket);
        conns.erase(conns.begin() + ptrdiff_t(k));
    };
    while (!quit)
    {
        std::vector<Socket> list(1, listener);
        for (const Conn &c : conns)
            list.push_back(c.socket);
        const std::vector<bool> ready = wait_readable(list, 2000);
        if (kick)
        {
            while (!conns.empty())
                hang_up(0);
            kick = false;
            continue;
        }
        if (silent)
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
            continue;
        }
        for (size_t k = conns.size(); k-- > 0;)
        {
            if (!ready[k + 1])
                continue;
            char tmp[256];
            const ptrdiff_t n = tcp_receive(conns[k].socket, tmp, sizeof(tmp));
            if (n <= 0)
            {
                hang_up(k);
                continue;
            }
            conns[k].in.append(tmp, size_t(n));
            size_t nl;
            while ((nl = conns[k].in.find('\n')) != std::string::npos)
            {
                const std::string line = conns[k].in.substr(0, nl);
                conns[k].in.erase(0, nl + 1);
                const std::string reply = handle(line, conns[k].socket) + "\n";
                if (!tcp_send(conns[k].socket, reply.data(), reply.size()))
                    break;
            }
        }
        if (ready[0])
        {
            const Socket conn = tcp_accept(listener);
            if (conn != NO_SOCKET && refused < opt.refuse)
            {
                refused++;
                if (!tcp_send(conn, "ERR busy\n", 9))
                    throw std::runtime_error("fake board: send");
                close_socket(conn);
            }
            else if (conn != NO_SOCKET)
                conns.push_back(Conn{conn, ""});
        }
    }
    while (!conns.empty())
        hang_up(0);
}

// Faults on demand; the board does not know this command.
std::string FakeBoard::fake_command(const std::string &line)
{
    std::istringstream s(line);
    std::string fake, what;
    uint64_t n = 0;
    s >> fake >> what >> n;
    if (what == "GAP")
        lose_rx(n);
    else if (what == "SKIP")
        skip_rx(n);
    else if (what == "MUTE")
        status_mute = n != 0;
    else if (what == "HANGUP")
        kick = true;
    else
        return "ERR GAP <datagrams>, SKIP <payloads>, MUTE <0|1> or HANGUP";
    return "OK";
}

std::string FakeBoard::handle(const std::string &line, const Socket conn)
{
    if (opt.on_command)
        opt.on_command(line);
    if (line.compare(0, 5, "FAKE ") == 0)
        return fake_command(line);
    {
        std::lock_guard<std::mutex> lock(mutex);
        log.push_back(line);
    }
    std::istringstream s(line);
    std::string cmd, mode;
    unsigned udp_port = 0;
    s >> cmd;
    if (cmd == "START" || cmd == "TXSTART")
        s >> udp_port >> mode;
    const RefWire wire = mode == "cs12"      ? REF_CS12
                         : mode == "cs8"     ? REF_CS8
                         : mode == "ad8-b32" ? REF_AD8
                         : mode == "ad6-b32" ? REF_AD6
                                             : REF_CS16;
    const unsigned mask = unsigned(std::stoul(option(line, "channels", "1")));

    if (cmd == "CAPS" && !opt.old_firmware)
        return "CAPS pl=1 tx=" + std::to_string(opt.tx) + " decim=" + std::to_string(opt.decim) +
               " interp=" + std::to_string(opt.interp) +
               " channels=" + std::to_string(opt.channels) + (opt.adlns ? " adlns=1" : "");
    if (is_adlns(wire) && (!opt.adlns || (cmd == "START" && option(line, "path", "") != "pl")))
        return "ERR no ADLNS";
    if (cmd == "START")
    {
        const size_t payload = std::stoul(option(line, "payload", "1440"));
        const bool extra =
            !option(line, "channels", "").empty() || !option(line, "decim", "").empty();
        if (opt.old_firmware && extra)
            return "ERR unknown option";
        if (opt.busy || rx_on)
            return "ERR busy";
        const size_t unit = wire == REF_AD8                 ? 264
                            : wire == REF_AD6               ? 600
                            : wire == REF_CS12 && mask == 3 ? 48
                                                            : 24;
        if (payload % unit != 0)
            return "ERR bad payload";
        if (opt.rx_stream)
            opt.rx_stream(wire, mask);  // let it be made before the stream starts
        rx_owner = conn;
        rx_on = true;
        rx_lose = rx_skip = rx_bytes = 0;
        if (opt.rx_pattern != PATTERN_NONE)
            rx_thread = std::thread(&FakeBoard::rx_run_pattern, this, uint16_t(udp_port), payload,
                                    wire, mask, unsigned(std::stoul(option(line, "decim", "1"))));
        else
            rx_thread =
                std::thread(&FakeBoard::rx_run, this, uint16_t(udp_port), payload, wire, mask);
        return "OK " + std::to_string(payload) + " 0";
    }
    if (cmd == "STOP")
    {
        stop_rx();
        return "OK";
    }
    if (cmd == "STATS")
        return "STATS datagrams=0 overflows=0 new_key=x";
    if (!opt.old_firmware && cmd == "TXSTART")
    {
        if (opt.busy || tx_on)
            return "ERR busy";
        tx_socket = udp_socket();
        set_receive_buffer(tx_socket, 4 << 20);
        const uint16_t port = local_port(tx_socket);
        {
            std::lock_guard<std::mutex> lock(mutex);
            tx = TxResult();
            if (opt.keep_data)
                tx.data.reserve(8 << 20);  // growing it would stall the player
        }
        tx_running_state = tx_eob = false;
        tx_credit = tx_idle = 0;
        tx_desc.clear();
        tx_fifo.clear();
        tx_fifo_pos = 0;
        tx_sample_bytes = double(ref_unit_bytes(wire, mask == 3 ? 2 : 1)) /
                          double(ref_unit_samples(wire)) / std::stod(option(line, "interp", "1"));
        if (opt.tx_begin)
            opt.tx_begin(wire, mask);
        tx_host_port = uint16_t(udp_port);
        tx_start_level =
            uint32_t(std::stoul(option(line, "start_level", std::to_string(opt.fifo_bytes / 2))));
        tx_owner = conn;
        tx_on = true;
        tx_thread = std::thread(&FakeBoard::tx_run, this);
        return "OK " + std::to_string(port) + " " + std::to_string(opt.fifo_bytes) + " " +
               std::to_string(opt.max_payload);
    }
    if (!opt.old_firmware && cmd == "TXSTOP")
    {
        stop_tx();
        return "OK";
    }
    if (!opt.old_firmware && cmd == "TXSTATS")
    {
        const TxResult r = tx_result();
        return "TXSTATS datagrams=" + std::to_string(r.datagrams) +
               " consumed=" + std::to_string(r.consumed) +
               " received=" + std::to_string(r.received) +
               " underflows=" + std::to_string(r.underflows) + " gaps=" + std::to_string(r.gaps) +
               " late=" + std::to_string(r.late) + " drops=" + std::to_string(r.drops) +
               " bad=" + std::to_string(r.bad);
    }
    return "ERR unknown command";
}

// ------------------------------------------------------------ RX

void FakeBoard::stop_rx()
{
    rx_on = false;
    if (rx_thread.joinable())
        rx_thread.join();
    rx_owner = NO_SOCKET;
}

void FakeBoard::rx_run(const uint16_t port, const size_t payload, const RefWire wire,
                       const unsigned mask)
{
    const Socket s = udp_socket();
    for (size_t k = 0; k < opt.rx_raw.size() && rx_on; k++)
    {
        const std::vector<uint8_t> &r = opt.rx_raw[k];
        udp_send(s, port, r.data(), r.size());
        if (k % 128 == 127)
            pause_us(250);
    }
    if (!opt.rx_stream)
    {
        close_socket(s);
        return;
    }
    const std::vector<uint8_t> stream = opt.rx_stream(wire, mask);
    const size_t n = stream.size() / payload;
    std::vector<size_t> order;
    for (size_t k = 0; k < n; k++)
    {
        if (has(opt.rx_drop, k))
            continue;
        if (has(opt.rx_swap, k) && k + 1 < n)
        {
            order.push_back(k + 1);
            order.push_back(k);
            k++;
            continue;
        }
        order.push_back(k);
    }
    std::vector<uint8_t> d(16 + payload);
    size_t burst = 0;
    for (const size_t k : order)
    {
        if (!rx_on)
            break;
        le(&d[0], 0x31514e49, 4);
        le(&d[4], k, 4);
        le(&d[8], k * payload, 8);
        memcpy(&d[16], &stream[k * payload], payload);
        udp_send(s, port, d.data(), d.size());
        burst += d.size();
        if (burst > (256 << 10))  // about 1 GB/s: the receive buffer may be small
        {
            burst = 0;
            pause_us(250);
        }
    }
    close_socket(s);
}

namespace
{

// The byte stream of a pattern, made of units of 8 samples (ADLNS: 32)
class PatternStream
{
public:
    PatternStream(const RxPattern pattern, const RefWire wire, const size_t nch_)
        : sync(wire == REF_CS12), nch(nch_)
    {
        std::vector<std::vector<RefIq>> s(nch);
        for (int n = 0; n < PERIOD; n++)
        {
            RefIq v;
            const int period = wire == REF_CS8   ? 256
                               : wire == REF_AD8 ? 128
                               : wire == REF_AD6 ? 32
                                                 : PERIOD;
            if (pattern == PATTERN_TONE)
            {
                const double full = wire == REF_CS8 ? 63.5 : 1023.5, w = 2 * M_PI * (n % 16) / 16;
                v = {int(std::lround(full * std::cos(w))), int(std::lround(full * std::sin(w)))};
            }
            else
            {
                v.i = n % period - period / 2;
                v.q = ~v.i;
            }
            s[0].push_back(v);
            if (nch == 2)
                s[1].push_back({v.q, v.i});
        }
        table = ref_encode(wire, s);
        units = PERIOD / (sync ? 8 : std::max<size_t>(8, ref_unit_samples(wire)));
        unit = table.size() / units;
        next();
    }
    void fill(uint8_t *dst, size_t len)
    {
        while (len != 0)
        {
            const size_t n = std::min(len, unit - used);
            memcpy(dst, now + used, n);
            dst += n;
            len -= n;
            used += n;
            if (used == unit)
                next();
        }
    }

private:
    static constexpr int PERIOD = 4096;

    void next()
    {
        used = 0;
        if (sync && count % 32768 == 0)
        {
            burst = ref_sync_burst(nch, uint32_t(count / 32768));
            now = burst.data();
        }
        else
        {
            now = &table[data_units++ % units * unit];
        }
        count++;
    }

    const bool sync;
    const size_t nch;
    std::vector<uint8_t> table, burst;
    size_t units = 0, unit = 0, used = 0;
    const uint8_t *now = nullptr;
    uint64_t count = 0, data_units = 0;
};

}  // namespace

void FakeBoard::rx_run_pattern(const uint16_t port, const size_t payload, const RefWire wire,
                               const unsigned mask, const unsigned decim)
{
    typedef std::chrono::steady_clock clk;
    const Socket s = udp_socket();
    const size_t stride = 16 + payload;
    const size_t batch = std::min<size_t>(64, 65000 / stride);
    std::vector<uint8_t> slab(batch * stride);
    PatternStream stream(opt.rx_pattern, wire, mask == 3 ? 2 : 1);
    const double sample_bytes =
        double(ref_unit_bytes(wire, mask == 3 ? 2 : 1)) / double(ref_unit_samples(wire));
    const uint64_t last = opt.rx_samples != 0
                              ? uint64_t(double(opt.rx_samples) * sample_bytes) / payload
                              : UINT64_MAX;
    uint64_t number = 0, offset = 0;
    uint32_t seq = 0;
#ifdef _WIN32
    constexpr unsigned BATCHES = 4;  // the shortest pause is 0.5 ms, and a socket buffer is large
#else
    constexpr unsigned BATCHES = 1;
#endif
    unsigned burst = 0;
    double due = 0;  // bytes that should have left already
    clk::time_point before = clk::now();
    while (rx_on && number < last)
    {
        const clk::time_point now = clk::now();
        due += std::chrono::duration<double>(now - before).count() * sample_bytes *
               (opt.phy_rate ? opt.phy_rate() : 1e6) / decim;
        before = now;

        size_t n = 0, made = 0;
        for (; made < batch && due >= double(payload) && number < last; made++, number++)
        {
            uint8_t *const d = &slab[n * stride];
            stream.fill(d + 16, payload);
            due -= double(payload);
            const uint64_t at = offset;
            offset += payload;
            if (rx_skip != 0)
            {
                rx_skip--;
                continue;
            }
            const uint32_t this_seq = seq++;
            const uint64_t cycle = opt.rx_gap_every + opt.rx_gap_n;
            if (rx_lose != 0)
            {
                rx_lose--;
                continue;
            }
            if ((opt.rx_gap_every != 0 && number % cycle >= opt.rx_gap_every) ||
                has(opt.rx_drop, size_t(number)))
                continue;
            le(d, 0x31514e49, 4);
            le(d + 4, this_seq, 4);
            le(d + 8, at, 8);
            n++;
        }
        if (n < 2 || !opt.rx_gso || !udp_send_split(s, port, slab.data(), n * stride, stride))
            for (size_t k = 0; k < n; k++)
                udp_send(s, port, &slab[k * stride], stride);
        rx_bytes += n * stride;
        // also after a full batch: what was missed is caught up with, but not in one burst
        // that no socket buffer can hold
        burst = made == batch ? burst + 1 : 0;
        if (burst == BATCHES)
            burst = 0;
        if (burst == 0)
            pause_us(made == batch ? 50 : 200);
    }
    close_socket(s);
}

// ------------------------------------------------------------ TX

double FakeBoard::tx_byte_rate() const
{
    return opt.phy_rate ? opt.phy_rate() * tx_sample_bytes : opt.tx_byte_rate;
}

TxResult FakeBoard::tx_result()
{
    std::lock_guard<std::mutex> lock(mutex);
    return tx;
}

void FakeBoard::stop_tx()
{
    tx_on = false;
    if (tx_thread.joinable())
    {
        tx_thread.join();
        if (opt.tx_end)
            opt.tx_end(tx_result());
    }
    close_socket(tx_socket);
    tx_socket = NO_SOCKET;
    tx_owner = NO_SOCKET;
}

// docs/design.md of pluto-direct, section 3, "Reception"
void FakeBoard::tx_accept(const uint8_t *d, const size_t len)
{
    if (len < 16 + 24 || (len - 16) % 24 != 0 || len > 16 + 8952 || le(d, 4) != 0x31544e49)
    {
        tx.bad++;
        return;
    }
    const size_t n = len - 16;
    const uint64_t word = le(d + 8, 8);
    const uint64_t offset = word & ((1ull << 48) - 1);
    const bool eob = (word >> 48 & 1) != 0;
    if (offset < tx.received)
    {
        tx.late++;
        return;
    }
    tx.max_in_flight = std::max(tx.max_in_flight, offset + n - tx.consumed);
    // the zeros of a gap are not stored in the FIFO of the PL
    if (tx.received - tx.consumed + n > opt.fifo_bytes || tx_desc.size() == 1024)
    {
        tx.drops++;
        return;
    }
    if (offset > tx.received)
        tx.gaps++;
    if (opt.keep_data)
    {
        tx.data.resize(size_t(offset), 0);
        tx.data.insert(tx.data.end(), d + 16, d + len);
    }
    if (opt.tx_played)
    {
        tx_fifo.resize(tx_fifo.size() + size_t(offset - tx.received), 0);
        tx_fifo.insert(tx_fifo.end(), d + 16, d + len);
    }
    tx.received = offset + n;
    tx_desc.push_back(tx.received);
    tx.datagrams++;
    if (!has(tx.sizes, n))
        tx.sizes.push_back(n);
    tx_idle = 0;
    tx_eob = eob;
    if (eob)
    {
        tx_eob_end = tx.received;
        tx.eob_ends.push_back(tx.received);
    }
}

void FakeBoard::tx_play(const double dt)
{
    const uint64_t fill = tx.received - tx.consumed;
    tx_idle += dt;
    if (!tx_running_state)
    {
        tx_running_state =
            fill != 0 && (fill >= tx_start_level || tx_eob || tx_idle > opt.tx_idle_start);
        tx_credit = 0;
        if (!tx_running_state)
            return;
    }
    const double byte_rate = tx_byte_rate();
    tx_credit += dt * byte_rate;
    const uint64_t want = byte_rate > 0 ? uint64_t(tx_credit) & ~7ull : fill;
    const uint64_t n = std::min(want, fill);
    tx.consumed += n;
    if (opt.tx_played && n != 0)
    {
        opt.tx_played(&tx_fifo[tx_fifo_pos], size_t(n));
        tx_fifo_pos += size_t(n);
        if (tx_fifo_pos > (1 << 20) || tx_fifo_pos == tx_fifo.size())
        {
            tx_fifo.erase(tx_fifo.begin(), tx_fifo.begin() + ptrdiff_t(tx_fifo_pos));
            tx_fifo_pos = 0;
        }
    }
    while (!tx_desc.empty() && tx_desc.front() <= tx.consumed)
        tx_desc.pop_front();
    tx_credit -= double(n);
    if (tx.consumed == tx.received && (byte_rate > 0 || tx_idle > 0.008))
    {
        if (!(tx_eob && tx_eob_end == tx.received))
            tx.underflows++;
        tx_running_state = false;
    }
}

void FakeBoard::tx_run()
{
    typedef std::chrono::steady_clock clk;
    std::vector<uint8_t> buf(16384), held;
    std::vector<std::vector<uint8_t>> old;
    std::mt19937 rng(1);
    clk::time_point last = clk::now(), next_status = last;
    uint32_t seq = 0;
    if (opt.status_stale)
    {
        std::vector<uint8_t> s(64, 0);
        le(&s[0], 0x31534e49, 4);
        le(&s[4], 18000000, 4);
        le(&s[8], 1ull << 38, 8);
        le(&s[16], 1ull << 38, 8);
        udp_send(tx_socket, tx_host_port, s.data(), s.size());
    }
    while (tx_on)
    {
        wait_readable({tx_socket}, 50);

        std::lock_guard<std::mutex> lock(mutex);
        ptrdiff_t n;
        while ((n = udp_receive(tx_socket, buf.data(), buf.size())) > 0)
        {
            const size_t k = n >= 16 ? size_t(le(&buf[4], 4)) : 0;
            if (has(opt.tx_drop, k) ||
                (k >= opt.tx_drop_from && k < opt.tx_drop_from + opt.tx_drop_n))
                continue;
            if (has(opt.tx_swap, k))
            {
                held.assign(buf.begin(), buf.begin() + n);
                continue;
            }
            tx_accept(buf.data(), size_t(n));
            if (!held.empty())
            {
                tx_accept(held.data(), held.size());
                held.clear();
            }
        }
        const clk::time_point now = clk::now();
        const double dt = std::chrono::duration<double>(now - last).count();
        last = now;
        if (status_mute)
            continue;
        tx_play(dt);

        if (now < next_status)
            continue;
        next_status = now + std::chrono::microseconds(200);
        std::vector<uint8_t> s(64, 0);
        le(&s[0], 0x31534e49, 4);
        le(&s[4], seq++, 4);
        le(&s[8], tx.consumed, 8);
        le(&s[16], tx.received, 8);
        le(&s[24], tx.received - tx.consumed, 4);
        le(&s[28], tx.underflows, 4);
        le(&s[32], tx.gaps, 4);
        le(&s[36], tx.late, 4);
        le(&s[40], tx.drops, 4);
        le(&s[44], tx.bad, 4);
        le(&s[48], opt.fifo_bytes, 4);
        le(&s[52], tx_running_state ? 1 : 0, 4);
        if (rng() % 100 >= opt.status_loss)
            udp_send(tx_socket, tx_host_port, s.data(), s.size());
        if (opt.status_shuffle)
        {
            old.push_back(s);
            if (old.size() > 5)
            {
                udp_send(tx_socket, tx_host_port, old.front().data(), 64);
                udp_send(tx_socket, tx_host_port, "junk", 4);
                old.erase(old.begin());
            }
        }
    }
}
