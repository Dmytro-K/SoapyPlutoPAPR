// SPDX-License-Identifier: MIT
// UDP RX.
//
// The board's iqnet service streams the raw IIO DMA bytes (CS12/CS8/CS16 exactly
// as the PL wrote them, or with path=pl what its ADLNS encoder makes of them) as UDP datagrams to
// this host, see iqnet_proto.h:
//   [struct iqnet_hdr: magic, seq, u64 stream offset][payload, multiple of 24 bytes]
// A TCP connection to IQNET_CTRL_PORT starts the stream (START), stops it (STOP,
// or by closing it) and reports board statistics (STATS). With path=pl the
// board's PL streamer sends the same datagrams instead of iqnet.ko, with payloads up to
// IQNET_MAX_PAYLOAD (jumbo frames); the START reply gives the actual payload_len.
//
// Loss handling: the stream offset in every header tells exactly how many bytes
// were lost. Datagrams lost in the network or the socket buffer show up as a seq
// and offset jump; bytes the board itself skipped (DMA overflow, dropped short
// block) as an offset jump with contiguous seq. Both are handled the same way:
// each gap is reported once as IQNET_ERR_OVERFLOW, at the point of the stream
// where it happened (data received before the gap is delivered first).
// seq == 0 && offset == 0 after data was received marks a new stream started by
// the board: it is reported as an overflow too, and the decoder starts over.
// For CS12 the decoder does not have to search the sync magic again after a gap:
// payload_len is a multiple of the 24 byte burst, so every datagram starts at the
// same burst phase and the lost byte count is a whole number of bursts. The
// decoder position inside the 32768 burst sync period is advanced by that count
// (and the expected sync counter by the number of skipped sync bursts); the next
// sync burst is still checked, so an inconsistency falls back to the magic search.
//
// Threads: between start() and stop() an I/O thread owns the loop and moves what arrives into
// a ring. It looks at nothing but the source address: checking, decoding and the statistics
// are done by the thread that calls recv(). When the ring is full the I/O thread stops reading,
// and the socket buffer fills. So data is lost only where it always was, in the system or on
// the way, and every loss shows as a gap in the offsets.

#include "rx.hpp"

#include <algorithm>
#include <condition_variable>
#include <cstdio>
#include <cstring>

static_assert(sizeof(iqnet_hdr) == IQNET_HDR_LEN, "iqnet_hdr must be 16 bytes");
static_assert(IQNET_BURST == iqnet::CS12_BURST, "payload granularity must be one CS12 burst");

// Where to look when datagrams were lost: the counters of the system tell whether this computer
// dropped them (then a larger socket buffer helps) or they never arrived.
#if defined(__linux__)
#define LOST_DATAGRAMS_HINT                                                                       \
    " (if 'receive buffer errors' of 'netstat -su' grew, the socket buffer was full: raise "      \
    "net.core.rmem_max)"
#elif defined(_WIN32)
#define LOST_DATAGRAMS_HINT                                                                       \
    " (if 'Receive Errors' of 'netstat -s -p udp' grew, this computer dropped them; if not, "     \
    "they did not arrive: the network adapter, a switch, or the host of a virtual machine)"
#else
#define LOST_DATAGRAMS_HINT ""
#endif

namespace iqnet
{

namespace
{

constexpr unsigned UDP_BATCH = 64;  // datagrams, see mtu()
constexpr size_t MIN_RING = 1 << 20;
// The caller takes at most so much from the ring at once: it is freed in pieces of this size
constexpr size_t TAKE_MAX = 256 << 10;
// and is woken at the latest when so much waits
constexpr size_t WAKE_MAX = 1 << 20;
constexpr int NO_DATA_MS = 1000;
constexpr int CTRL_START_MS = 10000;  // the board allocates and enables the IIO DMA blocks
constexpr int CTRL_STOP_MS = 12000;   // STOP returns after every in-flight block is back
                                      // (the board may take up to 10 s)
constexpr int CTRL_STATS_MS = 1000;
// a datagram older than this (bytes before the expected offset) is not reordering but a
// different stream (e.g. stale datagrams of the previous START): resynchronise to it
constexpr uint64_t REORDER_WINDOW = 4u << 20;

}  // namespace

struct UdpRx::Net final : UdpSocket::Handler
{
    uint16_t port = 0;
    bool started = false;
    size_t payload_len = 0;

    // ---------------------------------------------------- between the I/O thread and recv()

    // One receive of the system: a datagram, or several joined ones
    struct Received
    {
        size_t pos;  // in the ring
        size_t len;  // 0: cut
        uint32_t from;
    };
    static size_t room_for(const size_t len)  // every receive begins a new cache line
    {
        return (std::max<size_t>(len, 1) + 63) & ~size_t(63);
    }

    std::unique_ptr<uint8_t[]> ring;  // memory the system provides when it is first used
    size_t ring_size = 0;

    std::mutex mutex;  // guards down to `ended`
    std::condition_variable ready;
    std::vector<Received> queue;  // in order, from `head` on
    size_t head = 0;
    size_t queued = 0;        // bytes in it
    size_t oldest = 0;        // start of what the caller has not released yet
    bool in_use = false;      // there is such data
    size_t wake_at = 0;       // the caller sleeps until so many bytes are queued; 0 = it does not
    bool want_space = false;  // reading is paused: wake the loop when there is room again
    bool ended = false;       // the board has hung up and everything it has sent is queued

    // ---------------------------------------------------- of the loop

    std::vector<Received> fresh;  // received in this round, not queued yet
    size_t wpos = 0;              // where the next receive goes
    bool paused = false;
    bool hung_up = false;
    unsigned quiet = 0;  // rounds without data since then
    bool heard = false;  // anything at all
    bool discard = false;
    unsigned discarded = 0;

    // Make room for one receive at wpos, at the start of the ring if necessary; mutex is held.
    bool make_room()
    {
        if (!in_use && fresh.empty())
        {
            wpos = 0;  // all consumed: stay in the part of the ring that is in the cache
            return true;
        }
        const size_t first = in_use ? oldest : fresh.front().pos;
        if (wpos > first && ring_size - wpos < UdpSocket::RECV_MAX)
        {
            if (first <= UdpSocket::RECV_MAX)
                return false;
            wpos = 0;
        }
        return wpos > first || first - wpos > UdpSocket::RECV_MAX;
    }

    uint8_t *receive_buffer(size_t &size) override
    {
        if (fresh.empty())
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!in_use)
                wpos = 0;
        }
        size = UdpSocket::RECV_MAX;
        return ring.get() + wpos;
    }

    void received(const size_t len, const uint32_t from, const bool cut) override
    {
        quiet = 0;
        if (discard)
        {
            discarded++;
            return;
        }
        heard = true;
        fresh.push_back({wpos, cut ? 0 : len, from});
        wpos += room_for(cut ? 0 : len);
        std::lock_guard<std::mutex> lock(mutex);
        if (!make_room())
        {
            paused = want_space = true;
            sock.stop_receiving();
            io.spin(false);
        }
    }

    // end of a round: hand over what it has brought
    void publish()
    {
        // The round in which the connection closed may not have looked at the socket
        const bool last = hung_up && !paused && ++quiet == 3;
        if (fresh.empty() && !last)
            return;
        bool notify;
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!fresh.empty() && !in_use)
            {
                in_use = true;
                oldest = fresh.front().pos;
            }
            for (const Received &r : fresh)
                queued += r.len;
            queue.insert(queue.end(), fresh.begin(), fresh.end());
            ended = ended || last;
            notify = wake_at != 0 && (queued >= wake_at || want_space || ended);
        }
        fresh.clear();
        if (last)
            io.spin(false);
        if (notify)
            ready.notify_one();
    }

    void resume()
    {
        {
            std::lock_guard<std::mutex> lock(mutex);
            if (!paused || !make_room())
                return;
            paused = want_space = false;
        }
        quiet = 0;
        sock.start_receiving();
        if (hung_up)
            io.spin(true);
    }

    // ---------------------------------------------------- of the caller

    std::vector<Received> batch;  // the ring memory `pkts` points into

    // accepted datagrams of the batch, consumed in order by recv()
    struct Packet
    {
        const uint8_t *data;
        size_t len;
        uint64_t lost;  // bytes missing before this datagram
        bool gap;       // report IQNET_ERR_OVERFLOW before this datagram
        bool restart;   // discontinuity of unknown size (new stream)
    };
    std::vector<Packet> pkts;
    size_t pkt_idx = 0;
    size_t pkt_pos = 0;  // bytes of pkts[pkt_idx] already delivered (CS16/CS8)

    // ADLNS: the last datagram, which can only be decoded as a whole
    std::vector<int16_t> plain[MAX_CHANNELS];
    size_t plain_n = 0, plain_pos = 0;  // samples in it and those already delivered

    // stream position: offset/seq expected in the next datagram
    uint64_t next_offset = 0;
    uint32_t next_seq = 0;

    RxStats st;  // since START

    /**
     * The batch is consumed: give its memory back and take the next one.
     * @param least wait until so many bytes are there or the deadline has passed, 0 = do not wait
     * @return false if there is nothing more and the board has ended the stream
     */
    bool take(const size_t least, const clk::time_point &deadline,
              const std::atomic<bool> &interrupted)
    {
        std::unique_lock<std::mutex> lock(mutex);
        batch.clear();
        in_use = head < queue.size();
        if (in_use)
            oldest = queue[head].pos;
        if (want_space)
            io.wake();
        if (least != 0)
        {
            wake_at = std::min(least, std::min(WAKE_MAX, ring_size / 4));
            ready.wait_until(lock, deadline, [&] {
                return queued >= wake_at || (want_space && head < queue.size()) || ended ||
                       interrupted;
            });
            wake_at = 0;
        }
        for (size_t n = 0; head < queue.size() && n < TAKE_MAX; head++)
        {
            batch.push_back(queue[head]);
            n += queue[head].len;
            queued -= queue[head].len;
        }
        if (2 * head >= queue.size())
        {
            queue.erase(queue.begin(), queue.begin() + ptrdiff_t(head));
            head = 0;
        }
        return !batch.empty() || !ended;
    }

    // ---------------------------------------------------- start and stop

    Net()
    {
        io.on_iteration = [this] { publish(); };
        io.on_wake = [this] { resume(); };
        io.on_timer = [this] {
            if (!heard && !hung_up)
                logmsg(IQNET_LOG_WARNING,
                       "iqnet: no data from %s in the first second: does a firewall block UDP "
                       "to port %u?",
                       addr_str(ctrl.peer).c_str(), (unsigned)port);
        };
    }

    ~Net()
    {
        stop_receiving();
    }

    void drain()
    {
        const clk::time_point deadline = clk::now() + std::chrono::milliseconds(500);
        discard = true;
        discarded = 0;
        sock.start_receiving();
        // libuv for Windows before 1.45 hands over in one round what the last one has found
        for (unsigned idle = 0; idle < 2 && clk::now() < deadline;)
        {
            const unsigned before = discarded;
            io.poll_once();
            idle = discarded == before ? idle + 1 : 0;
        }
        sock.stop_receiving();
        discard = false;
        if (discarded != 0)
            logmsg(IQNET_LOG_DEBUG, "iqnet: dropped %u stale datagrams", discarded);
    }

    // After the reply to START: splitting needs the length of the datagrams. What has arrived
    // before waits in the socket buffer, one by one.
    void start_receiving()
    {
        sock.join_received(true);
        sock.start_receiving();
        ctrl.monitor([this] {
            // nothing more will be sent, but what the socket holds still counts
            hung_up = true;
            if (!paused)
                io.spin(true);
        });
        io.set_timer(NO_DATA_MS);
        io.start_thread();
    }

    // The caller owns the loop again, and everything is as before start_receiving()
    void stop_receiving()
    {
        io.stop_thread();
        ctrl.monitor(nullptr);
        io.set_timer(0);
        io.spin(false);
        if (sock.is_open())
        {
            sock.stop_receiving();
            sock.join_received(false);  // what comes until the next start has any length
        }
        std::lock_guard<std::mutex> lock(mutex);
        queue.clear();
        fresh.clear();
        batch.clear();
        pkts.clear();
        head = queued = oldest = wpos = pkt_idx = pkt_pos = plain_n = plain_pos = 0;
        quiet = 0;
        in_use = want_space = ended = paused = hung_up = heard = false;
    }

    void reset_stream()
    {
        next_offset = 0;
        next_seq = 0;
        st = RxStats();
    }

    IoLoop io;      // the last members: the loop ends before what it uses
    Ctrl ctrl{io};  // its peer address is the expected UDP source address
    UdpSocket sock{io, *this};
};

UdpRx::UdpRx(const NetConfig &_cfg, const HostFormat _format, const WireFormat _wire,
             const unsigned _chan_mask)
    : cfg(_cfg), format(_format), wire(_wire), chan_mask(_chan_mask),
      nch(mask_channels(_chan_mask)), net(new Net), cs12(nch)
{
    Net &u = *net;
    u.sock.open();
    const size_t got = u.sock.set_receive_buffer(cfg.rcvbuf);
    if (got < cfg.rcvbuf)
        logmsg(IQNET_LOG_WARNING,
               "iqnet: UDP receive buffer is %lu bytes, %lu requested"
#ifdef __linux__
               "; raise net.core.rmem_max with sysctl to avoid drops"
#endif
               ,
               (unsigned long)got, (unsigned long)cfg.rcvbuf);
    u.sock.bind(0, cfg.udp_port);
    u.port = u.sock.port();
    u.ring_size = std::max(cfg.rcvbuf, MIN_RING);
    u.ring.reset(new uint8_t[u.ring_size]);
    logmsg(IQNET_LOG_INFO, "iqnet: UDP port %u, receive buffer %lu bytes", (unsigned)u.port,
           (unsigned long)got);
}

UdpRx::~UdpRx()
{
    close();
}

size_t UdpRx::mtu() const
{
    // the payload of the START reply once streaming, the requested one before
    const size_t len = payload_len != 0 ? size_t(payload_len) : want_payload();
    return UDP_BATCH * len / wire_unit_bytes(wire, nch) * wire_unit_samples(wire, nch);
}

size_t UdpRx::want_payload() const
{
    return stream_payload(cfg, wire, nch, cfg.pl ? IQNET_MAX_PAYLOAD : IQNET_STD_PAYLOAD);
}

uint64_t UdpRx::bytes_to_samples(const uint64_t n) const
{
    return n / wire_unit_bytes(wire, nch) * wire_unit_samples(wire, nch);
}

RxStats UdpRx::stats() const
{
    std::lock_guard<std::mutex> lock(stats_mutex);
    return published;
}

void UdpRx::start(const unsigned decim)
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait(false);
    std::lock_guard<std::mutex> lock(io_mutex);
    if (!net->sock.is_open())
        throw Error(IQNET_ERR_STREAM, "the stream is closed");
    try
    {
        start_locked(decim);
    }
    catch (...)
    {
        stop_locked();
        throw;
    }
    active = true;
}

void UdpRx::stop()
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait(false);
}

// control_mutex is held. recv() may be blocked in another thread: get it out first.
void UdpRx::stop_and_wait(const bool and_close)
{
    {
        std::lock_guard<std::mutex> lock(net->mutex);  // recv() looks at the flag under it
        interrupted = true;
    }
    net->ready.notify_all();
    std::lock_guard<std::mutex> lock(io_mutex);
    stop_locked();
    if (and_close)
        net->sock.close();
    cs12.reset();
    interrupted = false;
    active = false;
}

// frees the port; the rest stays, a late recv() still looks at it
void UdpRx::close()
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait(true);
}

void UdpRx::start_locked(const unsigned decim)
{
    Net &u = *net;
    u.reset_stream();
    ended = false;

    // datagrams of a previous stream must not be taken for this one
    u.drain();

    std::string err;
    if (!u.ctrl.open(cfg, err))
    {
        throw Error(IQNET_ERR_CONNECT, err + " (is iqnetd running on the board?)");
    }

    // options only when they differ from the board defaults, so a default request is the
    // same START line the board accepted before they existed
    const size_t want = want_payload();
    if (cfg.payload != 0 && want != cfg.payload)
        logmsg(IQNET_LOG_INFO, "iqnet: RX payload rounded down to %lu bytes for %s",
               (unsigned long)want, wire_mode(wire));
    std::string opts;
    if (cfg.pl)
        opts += " path=pl";
    if (chan_mask != 1)
        opts += " channels=" + std::to_string(chan_mask);
    if (decim != 1)
        opts += " decim=" + std::to_string(decim);
    if (want != IQNET_DEFAULT_PAYLOAD)
        opts += " payload=" + std::to_string(want);
    opts += cfg.start_options;
    if (cfg.pl)
        u.sock.open_firewall(u.ctrl.peer, IQNET_PL_SRC_PORT);
    const std::string cmd =
        "START " + std::to_string(u.port) + " " + wire_mode(wire) + opts + "\n";
    std::string reply;
    if (!u.ctrl.send_all(cmd) || !u.ctrl.read_line(CTRL_START_MS, reply))
    {
        u.ctrl.close();  // do not ask for anything else
        throw Error(IQNET_ERR_CONNECT, "no reply to START from " + addr_str(u.ctrl.peer));
    }

    unsigned long len = 0, block_size = 0;
    if (sscanf(reply.c_str(), "OK %lu %lu", &len, &block_size) != 2 || len == 0 ||
        len % IQNET_BURST != 0 || len > IQNET_MAX_PAYLOAD ||
        ((wire == WIRE_CS12 || wire_adlns(wire)) && len % wire_unit_bytes(wire, nch) != 0))
    {
        u.ctrl.close();
        throw Error(refusal_code(reply),
                    "START refused by " + addr_str(u.ctrl.peer) + ": " + reply);
    }

    // the reply is authoritative for the datagram size; block_size is 0 for path=pl
    if (len != want)
        logmsg(IQNET_LOG_WARNING, "iqnet: requested %lu B/datagram, the board sends %lu",
               (unsigned long)want, len);
    payload_len = len;
    u.payload_len = len;
    u.started = true;
    u.start_receiving();

    if (cfg.pl)
        logmsg(IQNET_LOG_INFO,
               "iqnet: streaming %s from the PL streamer of %s to UDP port %u, "
               "%lu B/datagram",
               wire_mode(wire), addr_str(u.ctrl.peer).c_str(), (unsigned)u.port, len);
    else
        logmsg(IQNET_LOG_INFO,
               "iqnet: streaming %s from %s to UDP port %u, %lu B/datagram, %lu B/block",
               wire_mode(wire), addr_str(u.ctrl.peer).c_str(), (unsigned)u.port, len, block_size);
}

// control_mutex and io_mutex are held
void UdpRx::stop_locked()
{
    Net &u = *net;

    u.stop_receiving();
    if (u.ctrl.is_open())
    {
        std::string line;
        const bool answers = u.ctrl.send_all("STATS\n") && u.ctrl.read_line(CTRL_STATS_MS, line);
        if (answers)
        {
            logmsg(IQNET_LOG_INFO, "iqnet board: %s", line.c_str());
            unsigned long long ovf = 0, shrt = 0, serr = 0, ldrop = 0;
            const bool h_ovf = stats_value(line, "overflows", ovf);
            const bool h_shrt = stats_value(line, "short_blocks", shrt);
            const bool h_serr = stats_value(line, "send_errors", serr);
            if ((h_ovf && ovf != 0) || (h_shrt && shrt != 0) || (h_serr && serr != 0))
                logmsg(IQNET_LOG_WARNING,
                       "iqnet board lost data: overflows=%llu short_blocks=%llu "
                       "send_errors=%llu",
                       ovf, shrt, serr);
            // path=pl: Linux frames the PL streamer dropped while it owned the MAC (a defect)
            if (stats_value(line, "linux_drops", ldrop) && ldrop != 0)
                logmsg(IQNET_LOG_WARNING, "iqnet board: PL streamer dropped %llu Linux frames",
                       ldrop);
        }
        if (!answers)  // closing the connection stops the stream as well
            logmsg(IQNET_LOG_WARNING, "iqnet: %s does not answer, closing the connection",
                   addr_str(u.ctrl.peer).c_str());
        else if (!u.ctrl.send_all("STOP\n") || !u.ctrl.read_line(CTRL_STOP_MS, line) ||
                 line.compare(0, 2, "OK") != 0)
            logmsg(IQNET_LOG_WARNING, "iqnet: STOP not confirmed (%s)", line.c_str());
    }
    u.ctrl.close();

    if (u.started)
    {
        logmsg(IQNET_LOG_INFO,
               "iqnet host: datagrams=%llu bytes=%llu gaps=%llu lost_datagrams=%llu "
               "lost_bytes=%llu board_gaps=%llu board_lost_bytes=%llu late=%llu bad=%llu "
               "foreign=%llu restarts=%llu",
               (unsigned long long)u.st.datagrams, (unsigned long long)u.st.bytes,
               (unsigned long long)u.st.gaps, (unsigned long long)u.st.lost_datagrams,
               (unsigned long long)u.st.lost_bytes, (unsigned long long)u.st.board_gaps,
               (unsigned long long)u.st.board_lost_bytes, (unsigned long long)u.st.late,
               (unsigned long long)u.st.bad, (unsigned long long)u.st.foreign,
               (unsigned long long)u.st.restarts);
        u.started = false;
    }
}

// Take what the I/O thread has received, and check and place it into net->pkts.
// `wanted`: wait for so many I/Q bytes, at the latest until the deadline. 0 = do not wait.
// Returns the number of accepted datagrams, 0 if none, or a IQNET_ERR_* error.
int UdpRx::fill(const size_t wanted, const clk::time_point &deadline)
{
    Net &u = *net;
    u.pkts.clear();
    u.pkt_idx = 0;
    u.pkt_pos = 0;
    const size_t headers = (wanted + u.payload_len - 1) / u.payload_len * IQNET_HDR_LEN;
    if (!u.take(wanted == 0 ? 0 : wanted + headers, deadline, interrupted))
    {
        ended = true;
        return IQNET_ERR_STREAM;
    }
    if (u.batch.empty())
        return 0;

    const size_t stride = IQNET_HDR_LEN + u.payload_len;
    for (const Net::Received &r : u.batch)
    {
        if (r.from != u.ctrl.peer)
        {
            if (u.st.foreign++ == 0)
                logmsg(IQNET_LOG_WARNING, "iqnet: ignoring datagrams from %s (expected source %s)",
                       addr_str(r.from).c_str(), addr_str(u.ctrl.peer).c_str());
            continue;
        }
        // All datagrams of a joined receive but the last one have the same length. Without a
        // header at every such distance this is one datagram that is too long, or they are of
        // another stream.
        const uint8_t *const d = u.ring.get() + r.pos;
        size_t at = stride;
        while (at < r.len && r.len - at > IQNET_HDR_LEN && get_le32(d + at) == IQNET_MAGIC)
            at += stride;
        if (r.len == 0 || at < r.len)
        {
            u.st.bad++;
            continue;
        }
        for (at = 0; at < r.len; at += stride)
            accept(d + at, std::min(stride, r.len - at));
    }
    {
        std::lock_guard<std::mutex> lock(stats_mutex);
        const uint64_t last_gap = published.last_gap;
        published = u.st;
        published.last_gap = last_gap;
    }
    return int(u.pkts.size());
}

// Check one datagram and place it in the stream.
void UdpRx::accept(const uint8_t *d, const size_t len)
{
    Net &u = *net;
    if (len < IQNET_HDR_LEN || get_le32(d) != IQNET_MAGIC)
    {
        u.st.bad++;
        return;
    }
    const size_t plen = len - IQNET_HDR_LEN;
    // never longer than the payload_len of the START reply (path=kernel may send a
    // shorter last datagram of a short block)
    if (plen == 0 || plen % IQNET_BURST != 0 ||
        (wire_adlns(wire) && plen % wire_unit_bytes(wire, nch) != 0))
    {
        u.st.bad++;
        return;
    }
    const uint32_t seq = get_le32(d + 4);
    const uint64_t offset = get_le64(d + 8);

    Net::Packet p = {d + IQNET_HDR_LEN, plen, 0, false, false};
    if (seq == 0 && offset == 0 && u.next_offset != 0)
    {
        // first datagram of a new stream (the board restarted it): unknown distance
        p.gap = true;
        p.restart = true;
        u.st.restarts++;
        logmsg(IQNET_LOG_WARNING,
               "iqnet: new stream from the board (seq 0, offset 0; expected seq %u, "
               "offset %llu), resync",
               (unsigned)u.next_seq, (unsigned long long)u.next_offset);
    }
    else if (offset > u.next_offset && (offset - u.next_offset) % IQNET_BURST == 0)
    {
        // datagrams lost in the network / socket buffer (seq jump) and/or bytes the
        // board skipped (DMA overflow, dropped short block: offset jump only)
        p.gap = true;
        p.lost = offset - u.next_offset;
        u.st.gaps++;
        u.st.lost_bytes += p.lost;
        const int32_t dseq = int32_t(seq - u.next_seq);
        const uint64_t net_dgrams = dseq > 0 ? uint64_t(dseq) : 0;
        const uint64_t net_bytes = std::min<uint64_t>(p.lost, net_dgrams * payload_len);
        const uint64_t board_bytes = p.lost - net_bytes;
        u.st.lost_datagrams += net_dgrams;
        if (board_bytes != 0)
        {
            u.st.board_gaps++;
            u.st.board_lost_bytes += board_bytes;
        }
        const bool first = u.st.gaps == 1;
        logmsg(first ? IQNET_LOG_WARNING : IQNET_LOG_DEBUG,
               "iqnet: %llu bytes lost at offset %llu (%llu datagrams in the network "
               "or socket buffer, %llu bytes dropped on the board)%s",
               (unsigned long long)p.lost, (unsigned long long)u.next_offset,
               (unsigned long long)net_dgrams, (unsigned long long)board_bytes,
               first && net_dgrams != 0 ? LOST_DATAGRAMS_HINT : "");
    }
    else if (offset < u.next_offset && u.next_offset - offset <= REORDER_WINDOW)
    {
        u.st.late++;  // duplicate or reordered behind a newer datagram: already skipped
        return;
    }
    else if (offset != u.next_offset)
    {
        p.gap = true;
        p.restart = true;
        u.st.restarts++;
        logmsg(IQNET_LOG_WARNING,
               "iqnet: stream discontinuity (offset %llu, expected %llu), resync",
               (unsigned long long)offset, (unsigned long long)u.next_offset);
    }

    u.next_offset = offset + plen;
    u.next_seq = seq + 1;
    u.st.datagrams++;
    u.st.bytes += plen;
    u.pkts.push_back(p);
}

int UdpRx::recv(void *const *buffs, const size_t num, const size_t least_wanted,
                const int64_t timeoutUs)
{
    const size_t least = std::min(std::max<size_t>(least_wanted, 1), num);
    const clk::time_point deadline = deadline_in(timeoutUs);
    std::lock_guard<std::mutex> lock(io_mutex);
    Net &u = *net;
    if (!u.sock.is_open())
        return IQNET_ERR_STREAM;
    if (!u.started || num == 0)
        return 0;

    const size_t item = wire_unit_bytes(wire, nch);  // one sample of every channel
    size_t done = 0;
    for (;;)
    {
        // 1. hand out what is already decoded / received
        if (wire == WIRE_CS12)
        {
            if (done != 0 && cs12.overflowed())
                return int(done);
            if (cs12.take_overflow())  // sync burst missing or counter jump in the received data
                return report_gap(0);
            done += cs12.take(format, buffs, done, num - done);
        }
        else if (wire_adlns(wire))
        {
            const size_t n = std::min(num - done, u.plain_n - u.plain_pos);
            for (size_t ch = 0; ch < nch; ch++)
                rx_to_host(format, u.plain[ch].data() + 2 * u.plain_pos,
                           static_cast<uint8_t *>(buffs[ch]) + done * host_elem_size(format), n);
            done += n;
            u.plain_pos += n;
        }
        else if (u.pkt_idx < u.pkts.size() && !u.pkts[u.pkt_idx].gap)
        {
            const Net::Packet &p = u.pkts[u.pkt_idx];
            const size_t n = std::min(num - done, (p.len - u.pkt_pos) / item);
            void *dst[MAX_CHANNELS] = {nullptr, nullptr};
            for (size_t ch = 0; ch < nch; ch++)
                dst[ch] = static_cast<uint8_t *>(buffs[ch]) + done * host_elem_size(format);
            rx_convert(wire, format, p.data + u.pkt_pos, nch, dst, n);
            done += n;
            u.pkt_pos += n * item;
            if (u.pkt_pos >= p.len)
            {
                u.pkt_idx++;
                u.pkt_pos = 0;
            }
        }
        if (done == num)
            return int(done);

        // 2. nothing queued: receive, blocking only while too little was delivered
        if (u.pkt_idx >= u.pkts.size())
        {
            const bool hurry = interrupted;  // stop() is waiting for this thread
            size_t wanted = 0;
            if (done < least && !hurry)
            {
                const size_t unit = wire_unit_samples(wire, nch);
                wanted = (std::min(least - done, WAKE_MAX) + unit - 1) / unit * item;
            }
            const int r = fill(wanted, deadline);
            if (r < 0)
                return done != 0 ? int(done) : r;
            if (r == 0)
            {
                if (done >= least)
                    return int(done);
                if (hurry || clk::now() >= deadline)
                    return done != 0 ? int(done) : IQNET_ERR_TIMEOUT;
                continue;
            }
        }

        // 3. next datagram
        Net::Packet &p = u.pkts[u.pkt_idx];
        if (p.gap)
        {
            if (done != 0)
                return int(done);  // data from before the gap goes out first
            p.gap = false;
            if (wire == WIRE_CS12)
                cs12.gap(p.data, p.len, p.lost, p.restart);
            return report_gap(p.restart ? 0 : bytes_to_samples(p.lost));
        }
        if (wire == WIRE_CS12)
        {
            cs12.decode(p.data, p.len);
            u.pkt_idx++;
        }
        else if (wire_adlns(wire))
        {
            u.plain_n = size_t(bytes_to_samples(p.len));
            u.plain_pos = 0;
            int16_t *rails[MAX_CHANNELS] = {nullptr, nullptr};
            for (size_t ch = 0; ch < nch; ch++)
            {
                u.plain[ch].resize(2 * u.plain_n);
                rails[ch] = u.plain[ch].data();
            }
            rx_unpack_adlns(wire, p.data, nch, rails, u.plain_n);
            u.pkt_idx++;
        }
    }
}

int UdpRx::report_gap(const uint64_t samples)
{
    std::lock_guard<std::mutex> lock(stats_mutex);
    published.last_gap = samples;
    return IQNET_ERR_OVERFLOW;
}

}  // namespace iqnet
