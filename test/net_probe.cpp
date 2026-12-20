// SPDX-License-Identifier: MIT
// What the network code can do on this computer, on the loopback interface: joined and split
// datagrams, timers, and streams at the full rate of 1 Gbit/s against the fake board. The
// simulated board runs in the same process, so the CPU load includes it.
#include "fake_board.hpp"
#include "rx.hpp"
#include "tx.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <thread>
#include <uv.h>

using namespace iqnet;

// 58 MSPS as CS8 with 1440 bytes: the most 1 Gbit/s can carry is 59.1
static constexpr double RATE = 58e6;
static constexpr size_t PAYLOAD = 1440;

static double seconds_since(const clk::time_point t)
{
    return std::chrono::duration<double>(clk::now() - t).count();
}

static double cpu_seconds()
{
    uv_rusage_t u = uv_rusage_t();
    uv_getrusage(&u);
    return double(u.ru_utime.tv_sec + u.ru_stime.tv_sec) +
           1e-6 * double(u.ru_utime.tv_usec + u.ru_stime.tv_usec);
}

// ------------------------------------------------------------ system

static void print_system()
{
    uv_utsname_t name;
    if (uv_os_uname(&name) == 0)
        printf("system          %s %s (%s)\n", name.sysname, name.release, name.machine);
    uv_cpu_info_t *cpus = nullptr;
    int n = 0;
    if (uv_cpu_info(&cpus, &n) == 0 && n > 0)
    {
        printf("processor       %s, %d threads\n", cpus[0].model, n);
        uv_free_cpu_info(cpus, n);
    }
    printf("libuv           %s\n", uv_version_string());
}

// ------------------------------------------------------------ joined datagrams

struct Counter final : UdpSocket::Handler
{
    uint8_t *receive_buffer(size_t &size) override
    {
        size = buffer.size();
        return buffer.data();
    }
    void received(const size_t len, const uint32_t, const bool) override
    {
        calls++;
        bytes += len;
        largest = std::max(largest, len);
    }
    std::vector<uint8_t> buffer = std::vector<uint8_t>(UdpSocket::RECV_MAX);
    size_t calls = 0, bytes = 0, largest = 0;
};

static void probe_offload()
{
    IoLoop io;
    Counter counter;
    UdpSocket receiver(io, counter), sender(io, counter);
    receiver.open();
    receiver.bind(LOOPBACK, 0);
    const size_t given = receiver.set_receive_buffer(32 << 20);
    const bool join = receiver.join_received(true);
    receiver.start_receiving();
    sender.open();
    sender.bind(LOOPBACK, 0);
    sender.connect(LOOPBACK, receiver.port());
    const size_t mtu = sender.mtu();
    const size_t stride = IQNET_HDR_LEN + PAYLOAD, n = 44;
    const bool split = sender.split_sent(stride);
    const std::vector<uint8_t> data(n * stride);
    int r = 0;
    if (split)
        r = sender.send(data.data(), data.size());
    else
        for (size_t k = 0; k < n && r == 0; k++)
            r = sender.send(&data[k * stride], stride);
    io.pump(clk::now() + std::chrono::milliseconds(500),
            [&] { return counter.bytes == data.size(); });

    printf("receive buffer  %zu KiB of 32768 requested\n", given >> 10);
    if (mtu != 0)
        printf("loopback MTU    %zu\n", mtu);
    printf("split sends     %s%s%s\n", split ? "accepted" : "not supported",
           r < 0 ? ", but sending failed: " : "", r < 0 ? UdpSocket::error_text(r) : "");
    printf("joined receives %s\n", join ? "accepted" : "not supported");
    printf("                %zu datagrams of %zu B came in %zu receives, the largest %zu B%s\n", n,
           stride, counter.calls, counter.largest,
           counter.bytes == data.size() ? "" : ", SOME ARE MISSING");
}

// ------------------------------------------------------------ timers

static void print_wait(const char *what, const std::function<void()> &wait)
{
    double sum = 0, longest = 0;
    constexpr int N = 60;
    for (int k = 0; k < N; k++)
    {
        const clk::time_point t = clk::now();
        wait();
        const double s = seconds_since(t);
        sum += s;
        longest = std::max(longest, s);
    }
    printf("  %-38s %6.2f ms on average, %6.2f ms at most\n", what, 1e3 * sum / N, 1e3 * longest);
}

static void probe_timers()
{
    const auto sleep = [] { std::this_thread::sleep_for(std::chrono::milliseconds(1)); };
    IoLoop io;
    const auto loop = [&] {
        io.pump(clk::now() + std::chrono::milliseconds(1), [] { return false; });
    };
    printf("timers, waiting for 1 ms\n");
    print_wait("sleep", sleep);
    print_wait("event loop", loop);
    {
        const FineTimer fine;
        print_wait("sleep, fine timer (as during TX)", sleep);
        print_wait("event loop, fine timer", loop);
    }
    print_wait("waiting for 0.2 ms, as the fake board", [] { pause_us(200); });
}

// ------------------------------------------------------------ streams

static void probe_streams(const bool rx_on, const bool tx_on, const bool offload,
                          const double seconds)
{
    BoardOptions o;
    o.rx_pattern = PATTERN_SAW;
    o.phy_rate = [] { return RATE; };
    o.rx_gso = offload;
    o.keep_data = false;
    FakeBoard board(o);
    NetConfig cfg;
    cfg.host = "127.0.0.1";
    cfg.udp_port = 0;
    cfg.ctrl_port = board.port();
    cfg.pl = true;
    cfg.payload = PAYLOAD;
    UdpRx rx(cfg, HOST_CS8, WIRE_CS8, 1);
    UdpTx tx(cfg, HOST_CS8, WIRE_CS8, 1);

    const double cpu = cpu_seconds();
    const clk::time_point begin = clk::now();
    double rx_rate = 0, tx_rate = 0;
    std::thread reader([&] {
        if (!rx_on)
            return;
        rx.start(1);
        std::vector<int8_t> x(2 * 65536);
        void *const ptrs[2] = {x.data(), nullptr};
        uint64_t samples = 0;
        const clk::time_point t = clk::now();
        while (seconds_since(t) < seconds)
        {
            const int r = rx.recv(ptrs, 65536, 65536, 1000000);
            if (r > 0)
                samples += uint64_t(r);
            else if (r != IQNET_ERR_OVERFLOW)
                break;
        }
        rx_rate = double(samples) / seconds_since(t);
    });
    if (tx_on)
    {
        tx.start(1);
        const std::vector<int8_t> x(2 * 65536, 1);
        const void *const ptrs[2] = {x.data(), nullptr};
        uint64_t samples = 0;
        const clk::time_point t = clk::now();
        while (seconds_since(t) < seconds)
        {
            const int r = tx.send(ptrs, 65536, false, 1000000);
            if (r <= 0)
                break;
            samples += uint64_t(r);
        }
        tx_rate = double(samples) / seconds_since(t);
    }
    reader.join();
    const double load = 100 * (cpu_seconds() - cpu) / seconds_since(begin);
    const TxResult played = board.tx_result();
    rx.stop();
    tx.stop(false);

    if (rx_on)
    {
        const RxStats s = rx.stats();
        printf("  RX %5.1f MSPS %6.0f datagrams/s, lost %llu, bad %llu%s\n", rx_rate / 1e6,
               rx_rate * 2 / double(PAYLOAD), (unsigned long long)s.lost_datagrams,
               (unsigned long long)(s.bad + s.restarts + s.late),
               rx_rate < 0.98 * RATE   ? "  TOO SLOW"
               : s.lost_datagrams != 0 ? "  LOSS"
                                       : "");
    }
    if (tx_on)
        printf("  TX %5.1f MSPS %6.0f datagrams/s, underflows %llu, lost %llu%s\n", tx_rate / 1e6,
               tx_rate * 2 / double(PAYLOAD), (unsigned long long)played.underflows,
               (unsigned long long)(played.gaps + played.drops + played.bad),
               tx_rate < 0.98 * RATE    ? "  TOO SLOW"
               : played.underflows != 0 ? "  UNDERFLOWS"
                                        : "");
    printf("     CPU load %.0f %% of one thread\n", load);
}

int main(int argc, char **argv)
{
    const double seconds = argc > 1 ? std::max(atof(argv[1]), 0.1) : 3;
    print_system();
    probe_offload();
    probe_timers();
    for (const bool offload : {true, false})
    {
        uv_os_setenv("IQNET_UDP_OFFLOAD", offload ? "1" : "0");
        printf("streams of 58 MSPS CS8, %d B per datagram, %s\n", int(PAYLOAD),
               offload ? "split and joined if the system can" : "one by one");
        probe_streams(true, false, offload, seconds);
        probe_streams(false, true, offload, seconds);
        probe_streams(true, true, offload, seconds);
    }
    return EXIT_SUCCESS;
}
