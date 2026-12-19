// SPDX-License-Identifier: MIT
#include "fake_board.hpp"
#include "iqnet_proto.h"

#include <algorithm>
#include <arpa/inet.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <random>
#include <sstream>
#include <stdexcept>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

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

std::vector<uint8_t> ref_encode(const RefWire wire, const std::vector<std::vector<RefIq>> &chan)
{
    std::vector<uint8_t> out;
    const size_t n = chan[0].size();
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

static sockaddr_in loopback(const uint16_t port)
{
    sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    a.sin_port = htons(port);
    return a;
}

static uint16_t bind_loopback(const int fd)
{
    sockaddr_in a = loopback(0);
    socklen_t len = sizeof(a);
    if (bind(fd, (sockaddr *)&a, sizeof(a)) != 0 || getsockname(fd, (sockaddr *)&a, &len) != 0)
        throw std::runtime_error("fake board: bind");
    return ntohs(a.sin_port);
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
    listen_fd = socket(AF_INET, SOCK_STREAM, 0);
    ctrl_port = bind_loopback(listen_fd);
    if (listen(listen_fd, 4) != 0)
        throw std::runtime_error("fake board: listen");
    server = std::thread(&FakeBoard::serve, this);
}

FakeBoard::~FakeBoard()
{
    quit = true;
    server.join();
    stop_rx();
    stop_tx();
    close(listen_fd);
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
        int fd;
        std::string in;
    };
    std::vector<Conn> conns;
    int refused = 0;
    auto hang_up = [&](const size_t k) {
        if (rx_owner == conns[k].fd)
            stop_rx();
        if (tx_owner == conns[k].fd)
            stop_tx();
        close(conns[k].fd);
        conns.erase(conns.begin() + long(k));
    };
    while (!quit)
    {
        std::vector<pollfd> fds(1, pollfd{listen_fd, POLLIN, 0});
        for (const Conn &c : conns)
            fds.push_back(pollfd{c.fd, POLLIN, 0});
        poll(fds.data(), fds.size(), 2);
        if (kick)
        {
            while (!conns.empty())
                hang_up(0);
            kick = false;
            continue;
        }
        for (size_t k = conns.size(); k-- > 0;)
        {
            if (fds[k + 1].revents == 0)
                continue;
            char tmp[256];
            const ssize_t n = recv(conns[k].fd, tmp, sizeof(tmp), 0);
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
                const std::string reply = handle(line, conns[k].fd) + "\n";
                if (send(conns[k].fd, reply.data(), reply.size(), MSG_NOSIGNAL) < 0)
                    break;
            }
        }
        if (fds[0].revents != 0)
        {
            const int fd = accept(listen_fd, nullptr, nullptr);
            if (fd >= 0 && refused < opt.refuse)
            {
                refused++;
                if (send(fd, "ERR busy\n", 9, MSG_NOSIGNAL) != 9)
                    throw std::runtime_error("fake board: send");
                close(fd);
            }
            else if (fd >= 0)
                conns.push_back(Conn{fd, ""});
        }
    }
    while (!conns.empty())
        hang_up(0);
}

std::string FakeBoard::handle(const std::string &line, const int conn)
{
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
    const RefWire wire = mode == "cs12" ? REF_CS12 : mode == "cs8" ? REF_CS8 : REF_CS16;
    const unsigned mask = unsigned(std::stoul(option(line, "channels", "1")));

    if (cmd == "CAPS" && !opt.old_firmware)
        return "CAPS pl=1 tx=" + std::to_string(opt.tx) + " decim=" + std::to_string(opt.decim) +
               " interp=" + std::to_string(opt.interp) +
               " channels=" + std::to_string(opt.channels);
    if (cmd == "START")
    {
        const size_t payload = std::stoul(option(line, "payload", "1440"));
        const bool extra =
            !option(line, "channels", "").empty() || !option(line, "decim", "").empty();
        if (opt.old_firmware && extra)
            return "ERR unknown option";
        if (opt.busy || rx_on)
            return "ERR busy";
        if (payload % (wire == REF_CS12 && mask == 3 ? 48 : 24) != 0)
            return "ERR bad payload";
        if (opt.rx_stream)
            opt.rx_stream(wire, mask);  // let it be made before the stream starts
        rx_owner = conn;
        rx_on = true;
        rx_thread = std::thread(&FakeBoard::rx_run, this, uint16_t(udp_port), payload, wire, mask);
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
        tx_fd = socket(AF_INET, SOCK_DGRAM, 0);
        const int buf = 4 << 20;
        setsockopt(tx_fd, SOL_SOCKET, SO_RCVBUF, &buf, sizeof(buf));
        const uint16_t port = bind_loopback(tx_fd);
        {
            std::lock_guard<std::mutex> lock(mutex);
            tx = TxResult();
            tx.data.reserve(8 << 20);  // growing it would stall the player
        }
        tx_running_state = tx_eob = false;
        tx_credit = tx_idle = 0;
        tx_desc.clear();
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
               " gaps=" + std::to_string(r.gaps) + " drops=" + std::to_string(r.drops);
    }
    return "ERR unknown command";
}

// ------------------------------------------------------------ RX

void FakeBoard::stop_rx()
{
    rx_on = false;
    if (rx_thread.joinable())
        rx_thread.join();
    rx_owner = -1;
}

void FakeBoard::rx_run(const uint16_t port, const size_t payload, const RefWire wire,
                       const unsigned mask)
{
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    const sockaddr_in to = loopback(port);
    for (size_t k = 0; k < opt.rx_raw.size() && rx_on; k++)
    {
        const std::vector<uint8_t> &r = opt.rx_raw[k];
        sendto(fd, r.data(), r.size(), 0, (const sockaddr *)&to, sizeof(to));
        if (k % 128 == 127)
            std::this_thread::sleep_for(std::chrono::microseconds(250));
    }
    if (!opt.rx_stream)
    {
        close(fd);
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
        sendto(fd, d.data(), d.size(), 0, (const sockaddr *)&to, sizeof(to));
        burst += d.size();
        if (burst > (256 << 10))  // about 1 GB/s: the receive buffer may be small
        {
            burst = 0;
            std::this_thread::sleep_for(std::chrono::microseconds(250));
        }
    }
    close(fd);
}

// ------------------------------------------------------------ TX

TxResult FakeBoard::tx_result()
{
    std::lock_guard<std::mutex> lock(mutex);
    return tx;
}

void FakeBoard::stop_tx()
{
    tx_on = false;
    if (tx_thread.joinable())
        tx_thread.join();
    if (tx_fd >= 0)
        close(tx_fd);
    tx_fd = -1;
    tx_owner = -1;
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
    tx_credit += dt * opt.tx_byte_rate;
    const uint64_t want = opt.tx_byte_rate > 0 ? uint64_t(tx_credit) & ~7ull : fill;
    const uint64_t n = std::min(want, fill);
    tx.consumed += n;
    while (!tx_desc.empty() && tx_desc.front() <= tx.consumed)
        tx_desc.pop_front();
    tx_credit -= double(n);
    if (tx.consumed == tx.received && (opt.tx_byte_rate > 0 || tx_idle > 0.008))
    {
        if (!(tx_eob && tx_eob_end == tx.received))
            tx.underflows++;
        tx_running_state = false;
    }
}

void FakeBoard::tx_run()
{
    typedef std::chrono::steady_clock clk;
    const sockaddr_in host = loopback(tx_host_port);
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
        sendto(tx_fd, s.data(), s.size(), 0, (const sockaddr *)&host, sizeof(host));
    }
    while (tx_on)
    {
        pollfd p = {tx_fd, POLLIN, 0};
        const timespec ts = {0, 50000};
        ppoll(&p, 1, &ts, nullptr);

        std::lock_guard<std::mutex> lock(mutex);
        ssize_t n;
        while ((n = recv(tx_fd, buf.data(), buf.size(), MSG_DONTWAIT)) > 0)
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
            sendto(tx_fd, s.data(), s.size(), 0, (const sockaddr *)&host, sizeof(host));
        if (opt.status_shuffle)
        {
            old.push_back(s);
            if (old.size() > 5)
            {
                sendto(tx_fd, old.front().data(), 64, 0, (const sockaddr *)&host, sizeof(host));
                sendto(tx_fd, "junk", 4, 0, (const sockaddr *)&host, sizeof(host));
                old.erase(old.begin());
            }
        }
    }
}
