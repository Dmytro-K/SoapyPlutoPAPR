// SPDX-License-Identifier: MIT
// Throughput on one core, to compare with the 61.44 MSPS of the AD9361: the converters
// alone, and writeStream() down to the loopback interface.

#include "SoapyPlutoSDR.hpp"
#include "fake_board.hpp"

#include <cmath>
#include <cstdio>
#ifdef _WIN32
#include <windows.h>
#else
#include <time.h>
#endif

static double wall_time()
{
    return std::chrono::duration<double>(clk::now().time_since_epoch()).count();
}

static double cpu_time()  // of this thread
{
#ifdef _WIN32
    FILETIME unused, kernel, user;  // 100 ns, but only counted every 15.6 ms
    GetThreadTimes(GetCurrentThread(), &unused, &unused, &kernel, &user);
    return 1e-7 * (double(kernel.dwLowDateTime) + double(user.dwLowDateTime) +
                   4294967296.0 * (double(kernel.dwHighDateTime) + double(user.dwHighDateTime)));
#else
    timespec t;
    clock_gettime(CLOCK_THREAD_CPUTIME_ID, &t);
    return double(t.tv_sec) + double(t.tv_nsec) * 1e-9;
#endif
}

// the compiler must not leave out work whose result nobody reads
const void *volatile bench_sink;
static void keep(const void *data)
{
    bench_sink = data;
    std::atomic_signal_fence(std::memory_order_seq_cst);
}

static const char *const FORMATS[] = {SOAPY_SDR_CF32, SOAPY_SDR_CS16, SOAPY_SDR_CS12,
                                      SOAPY_SDR_CS8};
static const WireFormat WIRES[] = {WIRE_CS16, WIRE_CS12, WIRE_CS8, WIRE_AD8, WIRE_AD6};
static const char *const WIRE_NAMES[] = {"CS16", "CS12", "CS8", "AD8-B32", "AD6-B32"};
static constexpr size_t WIRES_N = sizeof(WIRES) / sizeof(WIRES[0]);

static void bench_convert()
{
    const size_t block = 960;
    std::vector<uint8_t> host(block * 8), wire(block * 8);
    std::vector<float> f(block * 2);
    for (size_t k = 0; k < f.size(); k++)
        f[k] = float(std::sin(double(k)));
    std::vector<int16_t> a(block * 2), b(block * 2);
    printf("conversion, MSPS per channel on one core\n%-22s", "");
    for (const char *w : WIRE_NAMES)
        printf("%10s", w);
    printf("\n");
    for (size_t k = 0; k < 4; k++)
    {
        const HostFormat format = HostFormat(k);
        for (const bool tx : {true, false})
        {
            printf("%-4s%-18s", FORMATS[k], tx ? " -> wire (TX)" : " <- wire (RX)");
            for (const WireFormat w : WIRES)
            {
                const double begin = cpu_time();
                double t = 0;
                size_t i = 0;
                for (; i % 1000 != 0 || (t = cpu_time() - begin) < 0.2; i++)
                {
                    if (tx)
                    {
                        const void *src = k == 0 ? (const void *)f.data() : host.data();
                        const int16_t *rails[2] = {a.data(), b.data()};
                        tx_from_host(w, format, src, a.data(), block);
                        tx_pack(w, rails, 1, wire.data(), block);
                    }
                    else
                    {
                        int16_t *rails[2] = {a.data(), b.data()};
                        if (wire_adlns(w))
                            rx_unpack_adlns(w, wire.data(), 1, rails, block);
                        else
                            rx_unpack(w, wire.data(), 1, 0, a.data(), block);
                        rx_to_host(format, a.data(), host.data(), block);
                    }
                    keep(tx ? wire.data() : host.data());
                }
                printf("%10.0f", double(block * i) / t / 1e6);
            }
            printf("\n");
        }
    }
}

static void bench_transmit()
{
    printf("\nwriteStream() to a board on the loopback interface, MSPS per channel\n"
           "%-33s%12s%12s\n",
           "", "wall clock", "thread CPU");
    for (const size_t payload : {size_t(1440), size_t(8928)})
        for (size_t w = 1; w < WIRES_N; w++)
            for (size_t k = 0; k < 2; k++)
                for (const size_t nch : {size_t(1), size_t(2)})
                {
                    BoardOptions options;
                    options.keep_data = false;
                    FakeBoard board(options);
                    SoapyPlutoSDR dev(SoapySDR::KwargsFromString(
                        "uri=ip:127.0.0.1,tezuka_transport=udp,tezuka_udp_path=pl,"
                        "tezuka_udp_ctrl_port=" +
                        std::to_string(board.port()) + ",tezuka_format=" + WIRE_NAMES[w] +
                        ",tezuka_udp_payload=" + std::to_string(payload)));
                    SoapySDR::Stream *s = dev.setupStream(SOAPY_SDR_TX, FORMATS[k],
                                                          nch == 1 ? std::vector<size_t>{0}
                                                                   : std::vector<size_t>{0, 1});
                    dev.activateStream(s);
                    const size_t n = dev.getStreamMTU(s), total = 40000000;
                    const std::vector<float> f(n * 2, 0.5f);
                    const void *ptrs[2] = {f.data(), f.data()};
                    const double wall = wall_time(), cpu = cpu_time();
                    size_t done = 0;
                    while (done < total)
                    {
                        int flags = 0;
                        const int r = dev.writeStream(s, ptrs, n, flags, 0, 1000000);
                        if (r < 0)
                        {
                            printf("writeStream: %d\n", r);
                            return;
                        }
                        done += size_t(r);
                    }
                    printf("%s -> %-7s x%zu, %4zu B       %12.0f%12.0f\n", FORMATS[k],
                           WIRE_NAMES[w], nch, payload, double(done) / (wall_time() - wall) / 1e6,
                           double(done) / (cpu_time() - cpu) / 1e6);
                    dev.deactivateStream(s);
                    dev.closeStream(s);
                }
}

int main()
{
    SoapySDR_setLogLevel(SOAPY_SDR_WARNING);
    bench_convert();
    bench_transmit();
    return 0;
}
