// SPDX-License-Identifier: MIT
// Tests of UdpRx and UdpTx for what test_streams.cpp cannot cause from outside: joined
// receives, a full ring, and a system that refuses to send. test_try_send() and
// test_recv_start() stand between udp.cpp and libuv, see CMakeLists.txt.
#include "fake_board.hpp"
#include "rx.hpp"
#include "tx.hpp"

#include <atomic>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <uv.h>
#ifdef __linux__
#include <sched.h>
#endif

using namespace iqnet;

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

// ------------------------------------------------------------ between the core and libuv

// an error instead of sending so many bytes, 0 = send them. Change it only without a stream
static std::function<int(size_t)> send_fault;
static std::atomic<unsigned> sends(0);
static std::atomic<size_t> largest_receive(0);
static std::atomic<uv_udp_recv_cb> receive_cb(nullptr);
static std::atomic<int> receive_faults(0);  // so many datagrams are replaced by an error

extern "C" int test_try_send(uv_udp_t *, const uv_buf_t *, unsigned, const struct sockaddr *);
extern "C" int test_recv_start(uv_udp_t *, uv_alloc_cb, uv_udp_recv_cb);

int test_try_send(uv_udp_t *h, const uv_buf_t *b, unsigned n, const struct sockaddr *a)
{
    sends++;
    const int error = send_fault ? send_fault(b->len) : 0;
    return error != 0 ? error : uv_udp_try_send(h, b, n, a);
}

static void count_receive(uv_udp_t *h, ssize_t n, const uv_buf_t *b, const struct sockaddr *from,
                          unsigned flags)
{
    if (n > 0 && receive_faults > 0)
    {
        receive_faults--;
#ifdef _WIN32
        uv_udp_recv_stop(h);  // as libuv does it there
#endif
        receive_cb.load()(h, UV_ENETDOWN, b, nullptr, 0);
        return;
    }
    if (n > 0 && size_t(n) > largest_receive)
        largest_receive = size_t(n);
    receive_cb.load()(h, n, b, from, flags);
}

int test_recv_start(uv_udp_t *h, uv_alloc_cb alloc, uv_udp_recv_cb cb)
{
    receive_cb = cb;  // the core has only one
    return uv_udp_recv_start(h, alloc, count_receive);
}

// ------------------------------------------------------------ helpers

static double seconds_since(const clk::time_point t)
{
    return std::chrono::duration<double>(clk::now() - t).count();
}

static void sleep_ms(const int ms)
{
    std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

static bool wait_for(const std::function<bool()> &cond, const double timeout = 5.0)
{
    const clk::time_point t = clk::now();
    while (!cond() && seconds_since(t) < timeout)
        sleep_ms(1);
    return cond();
}

static std::mutex log_mutex;
static std::vector<std::string> log_lines;

static void IQNET_CALL keep_log(int level, const char *text, void *verbose)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    log_lines.push_back(text);
    if (verbose != nullptr)
        fprintf(stderr, "%d %s\n", level, text);
}

static size_t logged(const std::string &part)
{
    std::lock_guard<std::mutex> lock(log_mutex);
    size_t n = 0;
    for (const std::string &line : log_lines)
        n += line.find(part) != std::string::npos;
    return n;
}

static void begin(const std::string &name)
{
    context = name;
    send_fault = nullptr;
    sends = 0;
    largest_receive = 0;
    std::lock_guard<std::mutex> lock(log_mutex);
    log_lines.clear();
}

static NetConfig net_config(const FakeBoard &board, const size_t payload = 1440,
                            const size_t rcvbuf = 4 << 20)
{
    NetConfig cfg;
    cfg.host = "127.0.0.1";
    cfg.udp_port = 0;
    cfg.ctrl_port = board.port();
    cfg.pl = true;
    cfg.payload = payload;
    cfg.rcvbuf = rcvbuf;
    return cfg;
}

// ------------------------------------------------------------ RX

// Reads the saw pattern of the fake board in CS16 and checks it, across gaps as well
class SawReader
{
public:
    SawReader(UdpRx &rx_, const unsigned mask, const size_t block) : rx(rx_), two(mask == 3)
    {
        for (std::vector<int16_t> &b : buffers)
            b.resize(2 * block);
    }
    int read(const size_t least, const int64_t timeoutUs)
    {
        void *ptrs[2] = {buffers[0].data(), buffers[1].data()};
        const int r = rx.recv(ptrs, buffers[0].size() / 2, least, timeoutUs);
        if (r == IQNET_ERR_OVERFLOW)
        {
            overflows++;
            position += rx.stats().last_gap;
        }
        for (int k = 0; k < r; k++, position++)
        {
            const WireFormat wire = rx.wire_format();
            const bool cs8 = wire == WIRE_CS8;
            const int period = cs8 ? 256 : wire == WIRE_AD8 ? 128 : wire == WIRE_AD6 ? 32 : 4096;
            const int i = (int(position % uint64_t(period)) - period / 2) * (cs8 ? 16 : 1);
            const int q = cs8 ? -i - 16 : -i - 1;
            const int16_t *const a = &buffers[0][size_t(2 * k)], *const b =
                                                                     &buffers[1][size_t(2 * k)];
            if (a[0] != i || a[1] != q || (two && (b[0] != q || b[1] != i)))
            {
                if (wrong++ == 0)
                    fprintf(stderr, "sample %llu: %d %d instead of %d %d\n",
                            (unsigned long long)position, a[0], a[1], i, q);
            }
        }
        if (r > 0)
            samples += size_t(r);
        return r;
    }

    uint64_t position = 0;  // in the stream
    size_t samples = 0, overflows = 0, wrong = 0;

private:
    UdpRx &rx;
    const bool two;
    std::vector<int16_t> buffers[2];
};

static BoardOptions saw_options(const double rate)
{
    BoardOptions o;
    o.rx_pattern = PATTERN_SAW;
    o.phy_rate = [rate] { return rate; };
    return o;
}

// A sender that gives the system many datagrams at once, and a system that joins them
static void test_joined()
{
    for (const bool offload : {true, false})
        for (const size_t payload : {size_t(1440), size_t(8928)})
            for (const WireFormat wire : {WIRE_CS16, WIRE_CS8, WIRE_AD8, WIRE_AD6})
                for (const unsigned mask : {1u, 3u})
                {
                    begin(std::string(offload ? "joined receives " : "no offload ") +
                          wire_mode(wire) + " mask " + std::to_string(mask) + " payload " +
                          std::to_string(payload));
                    uv_os_setenv("IQNET_UDP_OFFLOAD", offload ? "1" : "0");
                    const size_t nch = mask == 3 ? 2 : 1;
                    BoardOptions o = saw_options(80e6 * double(wire_unit_samples(wire, nch)) /
                                                 double(wire_unit_bytes(wire, nch)));
                    o.rx_gso = true;
                    o.rx_gap_every = 200;
                    o.rx_gap_n = 2;
                    FakeBoard board(o);
                    UdpRx rx(net_config(board, payload), HOST_CS16, wire, mask);
                    rx.start(1);
                    SawReader r(rx, mask, 100000);
                    while (r.samples < 1500000)
                        if (r.read(1, 2000000) == IQNET_ERR_TIMEOUT)
                            break;
                    CHECK(r.samples >= 1500000 && r.wrong == 0);
                    const RxStats s = rx.stats();
                    CHECK(s.bad + s.late + s.foreign + s.restarts == 0);
                    CHECK(s.lost_datagrams >= 2 * r.overflows && r.overflows > 0);
                    rx.stop();
#ifdef __linux__
                    // rounded down for ADLNS
                    const size_t real = wire_adlns(wire) ? payload / wire_unit_bytes(wire, nch) *
                                                               wire_unit_bytes(wire, nch)
                                                         : payload;
                    CHECK((largest_receive > 16 + real) == offload);
#endif
                }
    uv_os_unsetenv("IQNET_UDP_OFFLOAD");
    printf("joined receives\n");
}

static void put_le(uint8_t *p, uint64_t v, const int bytes)
{
    for (int k = 0; k < bytes; k++, v >>= 8)
        p[k] = uint8_t(v);
}

static std::vector<uint8_t> datagram(const uint32_t seq, const uint64_t offset, const size_t len)
{
    std::vector<uint8_t> d(16 + len, uint8_t(seq + 1));
    put_le(&d[0], IQNET_MAGIC, 4);
    put_le(&d[4], seq, 4);
    put_le(&d[8], offset, 8);
    return d;
}

// Any bytes are a valid ADLNS datagram, and it does not depend on the one before it
static void test_adlns()
{
    std::mt19937 rng(3);
    for (const RefWire ref : {REF_AD8, REF_AD6})
        for (const unsigned mask : {1u, 3u})
        {
            const WireFormat wire = ref == REF_AD8 ? WIRE_AD8 : WIRE_AD6;
            begin(std::string("any ") + wire_mode(wire) + " mask " + std::to_string(mask));
            const size_t nch = mask == 3 ? 2 : 1, unit = ref == REF_AD8 ? 264 : 600;
            BoardOptions o;
            std::vector<int16_t> want;
            uint64_t offset = 0;
            for (uint32_t k = 0; k < 60; k++)
            {
                std::vector<uint8_t> d = datagram(k, offset, (1 + rng() % (8952 / unit)) * unit);
                for (size_t b = 16; b < d.size(); b++)
                    d[b] = uint8_t(rng());
                const std::vector<int16_t> x =
                    ref_decode_tx(ref, nch, d.data() + 16, d.size() - 16);
                want.insert(want.end(), x.begin(), x.end());
                offset += d.size() - 16;
                o.rx_raw.push_back(d);
                if (k == 30)  // half of a group: not of this stream
                    o.rx_raw.push_back(datagram(k + 1, offset, unit / 2));
            }
            FakeBoard board(o);
            UdpRx rx(net_config(board, 8952), HOST_CS16, wire, mask);
            rx.start(1);
            std::vector<int16_t> got, a(2 * 3000), b(2 * 3000);
            void *ptrs[2] = {a.data(), b.data()};
            int n;
            while ((n = rx.recv(ptrs, 1 + rng() % 3000, 1, 200000)) > 0)
                for (size_t k = 0; k < size_t(n); k++)
                    for (const std::vector<int16_t> *const s : {&a, &b})
                        if (s == &a || nch == 2)
                            got.insert(got.end(), {(*s)[2 * k], (*s)[2 * k + 1]});
            CHECK(n == IQNET_ERR_TIMEOUT);
            CHECK(got.size() == want.size() && got == want);
            CHECK(rx.stats().bad == 1 && rx.stats().gaps == 0 && rx.stats().datagrams == 60);
        }
    printf("ADLNS datagrams\n");
}

// The first byte of every sample pair tells the datagram it is from
static std::vector<int> read_tags(UdpRx &rx)
{
    std::vector<int8_t> b(2 * 1440);
    void *ptrs[2] = {b.data(), nullptr};
    std::vector<int> tags;
    int n;
    while ((n = rx.recv(ptrs, 720, 1, 100000)) > 0)
        for (int k = 0; k < n; k++)
            if (tags.empty() || tags.back() != b[size_t(2 * k)])
                tags.push_back(b[size_t(2 * k)]);
    return tags;
}

// A datagram that is too long looks like joined ones. As the first one of a stream it must not
// take the place of datagram 0, or the real one would count as a new stream.
static void test_too_long()
{
    for (const size_t extra : {size_t(1), size_t(16), size_t(24), size_t(1440), size_t(4000)})
    {
        begin("first datagram too long by " + std::to_string(extra));
        BoardOptions o;
        o.rx_raw.push_back(datagram(0, 0, 1440 + extra));
        for (uint32_t k = 0; k < 5; k++)
            o.rx_raw.push_back(datagram(k, k * 1440, 1440));
        FakeBoard board(o);
        UdpRx rx(net_config(board), HOST_CS8, WIRE_CS8, 1);
        rx.start(1);
        CHECK((read_tags(rx) == std::vector<int>{1, 2, 3, 4, 5}));
        const RxStats s = rx.stats();
        CHECK(s.bad == 1 && s.datagrams == 5 && s.gaps + s.restarts + s.late == 0);
    }
    begin("joined with another length");
    BoardOptions o;
    FakeBoard board(o);
    NetConfig cfg = net_config(board);
    cfg.udp_port = free_udp_port();
    UdpRx rx(cfg, HOST_CS8, WIRE_CS8, 1);
    rx.start(1);
    const Socket s = udp_socket();
    const auto send_joined = [&](const std::vector<std::vector<uint8_t>> &list) {
        std::vector<uint8_t> all;
        for (const std::vector<uint8_t> &d : list)
            all.insert(all.end(), d.begin(), d.end());
        return udp_send_split(s, cfg.udp_port, all.data(), all.size(), list[0].size());
    };
    // the end of a block of path=kernel: the last one is shorter
    if (send_joined({datagram(0, 0, 1440), datagram(1, 1440, 1440), datagram(2, 2880, 480)}))
    {
        // of another stream
        CHECK(send_joined(
            {datagram(3, 3360, 1464), datagram(4, 4824, 1464), datagram(5, 6288, 1464)}));
#ifdef __linux__  // one by one they would be valid, and only here they are sure to be joined
        CHECK(
            send_joined({datagram(6, 3360, 720), datagram(7, 4080, 720), datagram(8, 4800, 720)}));
#endif
        CHECK(send_joined({datagram(3, 3360, 1440), datagram(4, 4800, 24)}));
        CHECK((read_tags(rx) == std::vector<int>{1, 2, 3, 4, 5}));
        const RxStats st = rx.stats();
        CHECK(st.datagrams == 5 && st.gaps + st.restarts + st.late == 0);
#ifdef __linux__
        CHECK(st.bad == 2 && largest_receive == 3 * (16 + 1464));
#else
        CHECK(st.bad >= 1);
#endif
    }
    else
    {
        printf("skipped: %s: this system does not split sends\n", context.c_str());
    }
    close_socket(s);
    printf("datagrams of a wrong length\n");
}

// The board hangs up while more waits than the ring holds: everything is delivered, then the end
static void test_hang_up_with_data()
{
    for (const bool gso : {false, true})
    {
        begin(gso ? "hang-up with data, joined" : "hang-up with data");
        BoardOptions o = saw_options(40e6);
        o.rx_gso = gso;
        o.rx_samples = 1200000 / 4;  // bytes: the ring and what any socket buffer holds
        FakeBoard board(o);
        UdpRx rx(net_config(board, 1440, 1 << 20), HOST_CS16, WIRE_CS16, 1);
        rx.start(1);
        sleep_ms(100);
        board.drop_connections();
        sleep_ms(50);
        CHECK(!rx.is_ended());  // there is something to read
        SawReader r(rx, 1, 10000);
        int n;
        while ((n = r.read(1, 1000000)) > 0)
        {
        }
        CHECK(n == IQNET_ERR_STREAM && r.wrong == 0);
        CHECK(r.samples == o.rx_samples / 360 * 360);
        for (const int64_t timeout : {0, 1000000})
            CHECK(r.read(1, timeout) == IQNET_ERR_STREAM);
        CHECK(rx.is_ended());
        rx.start(1);
        CHECK(!rx.is_ended());
        SawReader again(rx, 1, 10000);
        CHECK(again.read(1000, 1000000) >= 1000 && again.wrong == 0);
    }
    printf("hang-up with data that waits\n");
}

static void test_stop_with_full_ring()
{
    begin("stop with a full ring");
    FakeBoard board(saw_options(40e6));
    UdpRx rx(net_config(board, 1440, 1 << 20), HOST_CS16, WIRE_CS16, 1);
    for (int k = 0; k < 5; k++)
    {
        rx.start(1);
        CHECK(wait_for([&] { return board.rx_sent() > 9000000; }));
        const clk::time_point t = clk::now();
        if (k % 2 == 0)
        {
            rx.stop();
            CHECK(seconds_since(t) < 0.5);
            continue;
        }
        // go on instead: the ring, one gap, and then the stream as it is now
        SawReader r(rx, 1, 50000);
        while (r.samples < 2000000)
            if (r.read(50000, 2000000) == IQNET_ERR_TIMEOUT)
                break;
        CHECK(r.samples >= 2000000 && r.wrong == 0 && r.overflows >= 1);
        CHECK(rx.stats().bad == 0);
    }
    printf("stop with a full ring\n");
}

// The socket buffer holds at most 80 ms here, the ring 200 ms
static void test_slow_reader()
{
    begin("slow reader");
    FakeBoard board(saw_options(1.25e6));  // 5 MB/s
    UdpRx rx(net_config(board, 1440, 300000), HOST_CS16, WIRE_CS16, 1);
    rx.start(1);
    SawReader r(rx, 1, 20000);
    for (int k = 0; k < 5; k++)
    {
        sleep_ms(140);
        const clk::time_point t = clk::now();
        while (seconds_since(t) < 0.05)
            CHECK(r.read(1, 1000000) > 0);
    }
    CHECK(r.overflows == 0 && r.wrong == 0 && r.samples > 900000);

    // A little at a time, for longer than the ring lasts: the room has to come back while there
    // is still data
    SawReader small(rx, 1, 2500);  // 2 ms
    small.position = r.position;
    sleep_ms(140);
    const clk::time_point t = clk::now();
    while (seconds_since(t) < 0.8)
    {
        CHECK(small.read(2500, 1000000) == 2500);
        pause_us(1400);
    }
    CHECK(small.overflows == 0 && small.wrong == 0);
    printf("slow reader\n");
}

// An error of the system costs data, but not the stream
static void test_receive_errors()
{
    begin("receive errors");
    FakeBoard board(saw_options(10e6));
    UdpRx rx(net_config(board), HOST_CS16, WIRE_CS16, 1);
    rx.start(1);
    SawReader r(rx, 1, 10000);
    for (const int faults : {1, 3})
    {
        CHECK(r.read(1000, 1000000) >= 1000);
        const size_t overflows = r.overflows;
        receive_faults = faults;
        CHECK(wait_for([&] {
            return r.read(1, 1000000) != IQNET_ERR_TIMEOUT && r.overflows > overflows &&
                   receive_faults == 0;
        }));
        const size_t samples = r.samples;
        while (r.samples < samples + 500000)
            if (r.read(1000, 1000000) == IQNET_ERR_TIMEOUT)
                break;
        CHECK(r.samples >= samples + 500000 && r.wrong == 0);
    }
    CHECK(logged("UDP receive: ") >= 2);
    rx.stop();
    printf("receive errors\n");
}

// A read during close() gets samples or an error, never 0
static void test_close_with_reader()
{
    begin("close with a reader");
    FakeBoard board(saw_options(2e6));
#ifdef __linux__
    // Threads that share two processors get in between two locks of close() in every tenth round,
    // others almost never
    cpu_set_t before, two;
    CHECK(sched_getaffinity(0, sizeof(before), &before) == 0);
    CPU_ZERO(&two);
    for (int cpu = 0; cpu < CPU_SETSIZE && CPU_COUNT(&two) < 2; cpu++)
        if (CPU_ISSET(cpu, &before))
            CPU_SET(cpu, &two);
    CHECK(sched_setaffinity(0, sizeof(two), &two) == 0);
#endif
    std::atomic<int> zeros(0);
    for (int k = 0; k < 300; k++)
    {
        UdpRx rx(net_config(board, 1440, 1 << 20), HOST_CS16, WIRE_CS16, 1);
        rx.start(1);
        std::vector<std::thread> readers;
        for (int n = 0; n < 8; n++)
            readers.emplace_back([&] {
                std::vector<int16_t> x(2 * 10000);
                void *ptrs[2] = {x.data(), nullptr};
                int r;
                while ((r = rx.recv(ptrs, 10000, 10000, 100000)) != IQNET_ERR_STREAM)
                    zeros += r == 0;
            });
        sleep_ms(2);
        rx.close();
        for (std::thread &t : readers)
            t.join();
    }
#ifdef __linux__
    CHECK(sched_setaffinity(0, sizeof(before), &before) == 0);
#endif
    CHECK(zeros == 0);
    printf("close with a reader\n");
}

static void test_port_in_use()
{
    begin("port in use");
    FakeBoard board((BoardOptions()));
    NetConfig cfg = net_config(board);
    cfg.udp_port = free_udp_port();
    const UdpRx first(cfg, HOST_CS16, WIRE_CS16, 1);
    int code = 0;
    try
    {
        const UdpRx second(cfg, HOST_CS16, WIRE_CS16, 1);
    }
    catch (const Error &e)
    {
        code = e.code;
        CHECK(std::string(e.what()).find(std::to_string(cfg.udp_port)) != std::string::npos);
    }
    CHECK(code == IQNET_ERR_BUSY);
    printf("port in use\n");
}

static void test_no_data_hint()
{
    begin("no data");
    BoardOptions o;
    FakeBoard silent(o);
    FakeBoard board(saw_options(1e6));
    UdpRx a(net_config(silent), HOST_CS16, WIRE_CS16, 1);
    UdpRx b(net_config(board), HOST_CS16, WIRE_CS16, 1);
    a.start(1);
    b.start(1);
    CHECK(wait_for([] { return logged("no data from 127.0.0.1") != 0; }));
    sleep_ms(200);
    CHECK(logged("no data from 127.0.0.1") == 1 && logged("firewall") == 1);
    printf("hint about the firewall\n");
}

// ------------------------------------------------------------ TX

struct Tx
{
    static BoardOptions options()
    {
        BoardOptions o;
        o.tx_byte_rate = 40e6;
        return o;
    }
    explicit Tx(const BoardOptions &o = options())
        : board(o), tx(net_config(board), HOST_CS16, WIRE_CS16, 1)
    {
        tx.start(1);
    }
    int write(const size_t samples, const int64_t timeoutUs = 5000000)
    {
        std::vector<int16_t> x(2 * samples);
        for (int16_t &v : x)
        {
            v = int16_t(number++ * 7);
            want.push_back(uint8_t(v));
            want.push_back(uint8_t(v >> 8));
        }
        const void *ptrs[2] = {x.data(), nullptr};
        return tx.send(ptrs, samples, true, timeoutUs);
    }
    void check_data()
    {
        tx.stop(true);
        const TxResult r = board.tx_result();
        want.resize(r.data.size());  // the last datagram is filled up with zeros
        CHECK(r.data == want && !want.empty());
        CHECK(r.gaps + r.late + r.drops + r.bad == 0);
    }

    FakeBoard board;
    UdpTx tx;
    unsigned number = 1;
    std::vector<uint8_t> want;
};

// Without help of the system, and with a system that only finds out when it has to send
static void test_tx_single_datagrams()
{
    begin("tx without offload");
    uv_os_setenv("IQNET_UDP_OFFLOAD", "0");
    {
        Tx t;
        CHECK(t.write(360 * 1000 - 10) == 360 * 1000 - 10);
        t.check_data();
        CHECK(sends == 1000);
    }
    uv_os_unsetenv("IQNET_UDP_OFFLOAD");
    for (const int error : {UV_EIO, UV_EINVAL, UV_ENOTSUP, UV_EMSGSIZE})
    {
        begin(std::string("tx split refused: ") + uv_strerror(error));
        send_fault = [error](const size_t len) { return len > 1456 ? error : 0; };
        Tx t;
        for (int k = 0; k < 3; k++)
            CHECK(t.write(360 * 500) == 360 * 500);
        t.check_data();
        CHECK(logged("one by one") <= 1);  // none where the system cannot split at all
        CHECK(sends >= 1500 && sends <= 1501);
    }
    printf("tx datagram by datagram\n");
}

static void test_tx_errors()
{
    begin("tx full");
    {
        std::atomic<int> calls(0);
        send_fault = [&](size_t) { return calls++ % 5 < 3 ? UV_EAGAIN : 0; };
        Tx t;
        CHECK(t.write(360 * 1000) == 360 * 1000);
        t.check_data();
        CHECK(calls > 40);
    }
    begin("tx refused");
    {
        std::atomic<int> calls(0);
        send_fault = [&](size_t) { return calls++ % 2 == 0 ? UV_ECONNREFUSED : 0; };
        Tx t;
        CHECK(t.write(360 * 1000) == 360 * 1000);
        t.check_data();
        CHECK(logged("refuses the data") == 1);
    }
    begin("tx above the MTU");
    {
        send_fault = [](size_t) { return UV_EMSGSIZE; };
        Tx t;
        CHECK(t.write(3600) == IQNET_ERR_STREAM);
        CHECK(logged("exceeds the MTU") == 1);
        CHECK(!t.tx.is_ended());
    }
#ifndef _WIN32  // there the system takes the data and reports the end
    begin("tx full for good");
    {
        send_fault = [](size_t) { return UV_EAGAIN; };
        Tx t;
        clk::time_point begin_time = clk::now();
        CHECK(t.write(3600) == IQNET_ERR_STREAM);
        CHECK(seconds_since(begin_time) > 0.9 && seconds_since(begin_time) < 3);
        std::thread writer([&] { CHECK(t.write(3600) == IQNET_ERR_STREAM); });
        sleep_ms(50);
        begin_time = clk::now();
        t.tx.stop(false);
        writer.join();
        CHECK(seconds_since(begin_time) < 0.5);
    }
#endif
    begin("tx ended by the board");
    {
        Tx t;
        CHECK(t.write(3600) == 3600);
        std::thread status([&] { CHECK(t.tx.wait_status(20000000) == IQNET_ERR_TIMEOUT); });
        sleep_ms(20);
        const clk::time_point begin_time = clk::now();
        t.board.drop_connections();
        status.join();  // nobody writes, and it hears of it all the same
        CHECK(seconds_since(begin_time) < 5 && t.tx.is_ended());
        CHECK(t.write(3600, 0) == IQNET_ERR_STREAM);
        t.tx.start(1);
        CHECK(!t.tx.is_ended() && t.write(3600) == 3600);
    }
    printf("tx errors\n");
}

// The board has gone without a word, as when the cable is pulled out
static void test_silent_board()
{
    begin("silent board");
    FakeBoard board((BoardOptions()));
    UdpRx rx(net_config(board), HOST_CS16, WIRE_CS16, 1);
    UdpTx tx(net_config(board), HOST_CS16, WIRE_CS16, 1);
    rx.start(1);
    tx.start(1);
    board.silent = true;
    std::atomic<bool> quit(false);
    double longest = 0;
    std::thread reader([&] {
        int16_t x[2];
        void *ptrs[2] = {x, nullptr};
        while (!quit)
        {
            const clk::time_point t = clk::now();
            CHECK(rx.recv(ptrs, 1, 1, 10000) <= 0);
            longest = std::max(longest, seconds_since(t));
            sleep_ms(1);
        }
    });
    sleep_ms(20);
    clk::time_point t = clk::now();
    rx.stop();
    CHECK(seconds_since(t) < 3);
    t = clk::now();
    tx.stop(false);
    CHECK(seconds_since(t) < 3);
    quit = true;
    reader.join();
    CHECK(longest < 3);
    CHECK(logged("does not answer") == 2);

    // It was not asked to stop, and does it when it finds the connections closed
    board.silent = false;
    CHECK(wait_for([&] { return !board.rx_running() && !board.tx_running(); }));
    rx.start(1);
    tx.start(1);
    rx.stop();
    tx.stop(false);
    CHECK(logged("does not answer") == 2 && logged("not confirmed") == 0);
    printf("silent board\n");
}

int main(int argc, char **)
{
    set_log(IQNET_LOG_DEBUG, keep_log, argc > 1 ? &failures : nullptr);
    test_joined();
    test_adlns();
    test_too_long();
    test_hang_up_with_data();
    test_stop_with_full_ring();
    test_slow_reader();
    test_receive_errors();
    test_close_with_reader();
    test_port_in_use();
    test_no_data_hint();
    test_tx_single_datagrams();
    test_tx_errors();
    test_silent_board();
    set_log(IQNET_LOG_WARNING, nullptr, nullptr);
    printf(failures == 0 ? "PASS\n" : "FAIL: %d checks\n", failures);
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
