// SPDX-License-Identifier: MIT
// UDP RX.
//
// The board's iqnet service streams the raw IIO DMA bytes (CS12/CS8/CS16 exactly
// as the PL wrote them) as UDP datagrams to this host, see iqnet_proto.h:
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

#include "rx.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdio>
#include <cstring>
#include <poll.h>
#include <sys/socket.h>
#include <sys/uio.h>
#include <unistd.h>

static_assert(sizeof(iqnet_hdr) == IQNET_HDR_LEN, "iqnet_hdr must be 16 bytes");
static_assert(IQNET_BURST == iqnet::CS12_BURST, "payload granularity must be one CS12 burst");

namespace iqnet
{

namespace
{

constexpr unsigned UDP_BATCH = 64;  // datagrams per recvmmsg()
// one receive slot holds the largest datagram of either path (jumbo with path=pl), rounded
// up to a cache line; anything bigger arrives with MSG_TRUNC and is rejected
constexpr size_t UDP_SLOT = (IQNET_HDR_LEN + IQNET_MAX_PAYLOAD + 63) & ~size_t(63);
constexpr int CTRL_START_MS = 10000;  // the board allocates and enables the IIO DMA blocks
constexpr int CTRL_STOP_MS = 12000;   // STOP returns after every in-flight block is back
                                      // (the board may take up to 10 s)
constexpr int CTRL_STATS_MS = 1000;
// a datagram older than this (bytes before the expected offset) is not reordering but a
// different stream (e.g. stale datagrams of the previous START): resynchronise to it
constexpr uint64_t REORDER_WINDOW = 4u << 20;

#ifdef __linux__
typedef struct mmsghdr udp_mmsg;
#else
struct udp_mmsg
{
    struct msghdr msg_hdr;
    unsigned int msg_len;
};
#endif

}  // namespace

struct UdpRx::Net
{
    int udp_fd = -1;
    uint16_t port = 0;
    Ctrl ctrl;  // its peer address is the expected UDP source address
    Wake wake;
    bool started = false;
    size_t payload_len = 0;
    size_t block_size = 0;

    // one recvmmsg() batch
    std::vector<uint8_t> slab;
    std::vector<udp_mmsg> msgs;
    std::vector<struct iovec> iov;
    std::vector<struct sockaddr_in> from;

    // accepted datagrams of the current batch, consumed in order by udp_recv()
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

    // stream position: offset/seq expected in the next datagram
    uint64_t next_offset = 0;
    uint32_t next_seq = 0;

    RxStats st;  // since START

    int recv_batch()
    {
        for (unsigned i = 0; i < UDP_BATCH; i++)
        {
            msgs[i].msg_hdr.msg_namelen = sizeof(from[i]);
            msgs[i].msg_hdr.msg_flags = 0;
            msgs[i].msg_len = 0;
        }
#ifdef __linux__
        return recvmmsg(udp_fd, msgs.data(), UDP_BATCH, MSG_DONTWAIT, nullptr);
#else
        unsigned n = 0;
        for (; n < UDP_BATCH; n++)
        {
            const ssize_t r = recvmsg(udp_fd, &msgs[n].msg_hdr, MSG_DONTWAIT);
            if (r < 0)
            {
                if (n == 0)
                    return -1;
                break;
            }
            msgs[n].msg_len = unsigned(r);
        }
        return int(n);
#endif
    }

    void drain()
    {
        uint8_t tmp[UDP_SLOT];
        unsigned n = 0;
        while (::recv(udp_fd, tmp, sizeof(tmp), MSG_DONTWAIT) >= 0)
            n++;
        if (n != 0)
            logmsg(IQNET_LOG_DEBUG, "iqnet: dropped %u stale datagrams", n);
    }

    void reset_stream()
    {
        pkts.clear();
        pkt_idx = pkt_pos = 0;
        next_offset = 0;
        next_seq = 0;
        st = RxStats();
    }

    ~Net()
    {
        if (udp_fd >= 0)
            ::close(udp_fd);
    }
};

UdpRx::UdpRx(const NetConfig &_cfg, const HostFormat _format, const WireFormat _wire,
             const unsigned _chan_mask)
    : cfg(_cfg), format(_format), wire(_wire), chan_mask(_chan_mask),
      nch(mask_channels(_chan_mask)), net(new Net), cs12(nch)
{
    Net &u = *net;
    u.udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (u.udp_fd < 0)
        throw Error(IQNET_ERR_STREAM, std::string("iqnet: UDP socket: ") + strerror(errno));
    set_cloexec(u.udp_fd);

    // A large receive buffer absorbs scheduling hiccups of the reading thread.
    // SO_RCVBUFFORCE ignores net.core.rmem_max but needs CAP_NET_ADMIN.
    const int want = int(std::min<size_t>(cfg.rcvbuf, INT_MAX / 2));
#ifdef SO_RCVBUFFORCE
    if (setsockopt(u.udp_fd, SOL_SOCKET, SO_RCVBUFFORCE, &want, sizeof(want)) != 0)
#endif
        setsockopt(u.udp_fd, SOL_SOCKET, SO_RCVBUF, &want, sizeof(want));
    int got = 0;
    socklen_t got_len = sizeof(got);
    getsockopt(u.udp_fd, SOL_SOCKET, SO_RCVBUF, &got, &got_len);
#ifdef __linux__
    got /= 2;  // Linux reports twice the requested size (bookkeeping overhead)
#endif
    if (got < want)
        logmsg(IQNET_LOG_WARNING,
               "iqnet: UDP receive buffer is %d bytes, %d requested; raise it with "
               "'sysctl -w net.core.rmem_max=%d' to avoid drops",
               got, want, want);

    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    a.sin_port = htons(cfg.udp_port);
    if (bind(u.udp_fd, (const struct sockaddr *)&a, sizeof(a)) != 0)
        throw Error(IQNET_ERR_STREAM, "iqnet: cannot bind UDP port " +
                                          std::to_string(cfg.udp_port) + ": " + strerror(errno));
    socklen_t addr_len = sizeof(a);
    if (getsockname(u.udp_fd, (struct sockaddr *)&a, &addr_len) == 0)
        u.port = ntohs(a.sin_port);

    u.slab.assign(size_t(UDP_BATCH) * UDP_SLOT, 0);
    u.msgs.resize(UDP_BATCH);
    u.iov.resize(UDP_BATCH);
    u.from.resize(UDP_BATCH);
    for (unsigned i = 0; i < UDP_BATCH; i++)
    {
        u.iov[i].iov_base = u.slab.data() + size_t(i) * UDP_SLOT;
        u.iov[i].iov_len = UDP_SLOT;
        memset(&u.msgs[i], 0, sizeof(u.msgs[i]));
        u.msgs[i].msg_hdr.msg_name = &u.from[i];
        u.msgs[i].msg_hdr.msg_namelen = sizeof(u.from[i]);
        u.msgs[i].msg_hdr.msg_iov = &u.iov[i];
        u.msgs[i].msg_hdr.msg_iovlen = 1;
    }

    logmsg(IQNET_LOG_INFO, "iqnet: UDP port %u, receive buffer %d bytes", (unsigned)u.port, got);
}

UdpRx::~UdpRx()
{
    close();
}

size_t UdpRx::mtu() const
{
    // the payload of the START reply once streaming, the requested one before
    const size_t len = payload_len != 0 ? size_t(payload_len) : want_payload();
    return UDP_BATCH * len / wire_unit_bytes(wire, nch) * wire_unit_samples(wire);
}

size_t UdpRx::want_payload() const
{
    return stream_payload(cfg, wire, nch, cfg.pl ? IQNET_MAX_PAYLOAD : IQNET_STD_PAYLOAD);
}

uint64_t UdpRx::bytes_to_samples(const uint64_t n) const
{
    return n / wire_unit_bytes(wire, nch) * wire_unit_samples(wire);
}

RxStats UdpRx::stats() const
{
    std::lock_guard<std::mutex> lock(stats_mutex);
    return published;
}

void UdpRx::start(const unsigned decim)
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait();
    std::lock_guard<std::mutex> lock(io_mutex);
    if (net->udp_fd < 0)
        throw Error(IQNET_ERR_STREAM, "the stream is closed");
    start_locked(decim);
    active = true;
}

void UdpRx::stop()
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait();
}

// control_mutex is held. recv() may be blocked in another thread: get it out first.
void UdpRx::stop_and_wait()
{
    interrupted = true;
    net->wake.set();
    std::lock_guard<std::mutex> lock(io_mutex);
    stop_locked();
    cs12.reset();
    net->wake.clear();
    interrupted = false;
    active = false;
}

// frees the port; the rest stays, a late recv() still looks at it
void UdpRx::close()
{
    std::lock_guard<std::mutex> control(control_mutex);
    stop_and_wait();
    std::lock_guard<std::mutex> lock(io_mutex);
    if (net->udp_fd >= 0)
        ::close(net->udp_fd);
    net->udp_fd = -1;
}

void UdpRx::start_locked(const unsigned decim)
{
    Net &u = *net;
    u.ctrl.close();
    u.reset_stream();
    u.started = false;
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
    const std::string cmd =
        "START " + std::to_string(u.port) + " " + wire_mode(wire) + opts + "\n";
    std::string reply;
    if (!u.ctrl.send_all(cmd) || !u.ctrl.read_line(CTRL_START_MS, reply))
    {
        u.ctrl.close();
        throw Error(IQNET_ERR_CONNECT, "no reply to START from " + addr_str(u.ctrl.peer));
    }

    unsigned long len = 0, block_size = 0;
    if (sscanf(reply.c_str(), "OK %lu %lu", &len, &block_size) != 2 || len == 0 ||
        len % IQNET_BURST != 0 || len > IQNET_MAX_PAYLOAD ||
        (wire == WIRE_CS12 && len % wire_unit_bytes(wire, nch) != 0))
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
    u.block_size = block_size;
    u.started = true;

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

    if (u.ctrl.fd >= 0)
    {
        std::string line;
        if (u.ctrl.send_all("STATS\n") && u.ctrl.read_line(CTRL_STATS_MS, line))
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
        if (!u.ctrl.send_all("STOP\n") || !u.ctrl.read_line(CTRL_STOP_MS, line) ||
            line.compare(0, 2, "OK") != 0)
            logmsg(IQNET_LOG_WARNING, "iqnet: STOP not confirmed (%s)", line.c_str());
        u.ctrl.close();
    }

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
    u.pkts.clear();
    u.pkt_idx = u.pkt_pos = 0;
}

// Looks at the control connection without waiting.
bool UdpRx::board_alive()
{
    Ctrl &ctrl = net->ctrl;
    struct pollfd p = {ctrl.fd, POLLIN, 0};
    if (ctrl.fd >= 0 && (poll(&p, 1, 0) <= 0 || ctrl.service()))
        return true;
    ended = true;
    return false;
}

// Receive and validate the next batch of datagrams into net->pkts.
// Waits up to waitUs for the first one (0 = poll only).
// Returns the number of accepted datagrams, 0 if none, or a IQNET_ERR_* error.
int UdpRx::fill(const long long waitUs)
{
    Net &u = *net;
    u.pkts.clear();
    u.pkt_idx = 0;
    u.pkt_pos = 0;

    if (waitUs > 0)
    {
        struct pollfd fds[3] = {
            {u.udp_fd, POLLIN, 0}, {u.ctrl.fd, POLLIN, 0}, {u.wake.fd(), POLLIN, 0}};
        // nothing more will come once the board has hung up; what is queued still counts
        const bool hung_up = u.ctrl.fd < 0;
        const int ms = hung_up ? 0 : int(std::min<long long>((waitUs + 999) / 1000, INT_MAX));
        const int r = poll(fds, 3, ms);
        if (r < 0)
        {
            if (errno == EINTR)
                return 0;
            logmsg(IQNET_LOG_ERROR, "iqnet: poll: %s", strerror(errno));
            return IQNET_ERR_STREAM;
        }
        if ((fds[0].revents & POLLIN) == 0)
        {
            // control socket readable while no data is queued
            return hung_up || (fds[1].revents != 0 && !board_alive()) ? IQNET_ERR_STREAM : 0;
        }
    }

    const int n = u.recv_batch();
    if (n < 0)
    {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)
            return 0;
        logmsg(IQNET_LOG_ERROR, "iqnet: recvmmsg: %s", strerror(errno));
        return IQNET_ERR_STREAM;
    }

    for (int i = 0; i < n; i++)
    {
        const udp_mmsg &m = u.msgs[i];
        const uint8_t *d = u.slab.data() + size_t(i) * UDP_SLOT;
        const size_t len = m.msg_len;

        if (u.from[i].sin_addr.s_addr != u.ctrl.peer.s_addr)
        {
            if (u.st.foreign++ == 0)
                logmsg(IQNET_LOG_WARNING, "iqnet: ignoring datagrams from %s (expected source %s)",
                       addr_str(u.from[i].sin_addr).c_str(), addr_str(u.ctrl.peer).c_str());
            continue;
        }
        if ((m.msg_hdr.msg_flags & MSG_TRUNC) != 0 || len < IQNET_HDR_LEN ||
            get_le32(d) != IQNET_MAGIC)
        {
            u.st.bad++;
            continue;
        }
        const size_t plen = len - IQNET_HDR_LEN;
        // never longer than the payload_len of the START reply (path=kernel may send a
        // shorter last datagram of a short block)
        if (plen == 0 || plen % IQNET_BURST != 0 || plen > payload_len)
        {
            u.st.bad++;
            continue;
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
                   first && net_dgrams != 0
                       ? " (a larger receive buffer may help, see net.core.rmem_max)"
                       : "");
        }
        else if (offset < u.next_offset && u.next_offset - offset <= REORDER_WINDOW)
        {
            u.st.late++;  // duplicate or reordered behind a newer datagram: already skipped
            continue;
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
    {
        std::lock_guard<std::mutex> lock(stats_mutex);
        const uint64_t last_gap = published.last_gap;
        published = u.st;
        published.last_gap = last_gap;
    }
    return int(u.pkts.size());
}

int UdpRx::recv(void *const *buffs, const size_t num, const size_t least_wanted,
                const int64_t timeoutUs)
{
    const size_t least = std::min(std::max<size_t>(least_wanted, 1), num);
    const clk::time_point deadline = deadline_in(timeoutUs);
    std::lock_guard<std::mutex> lock(io_mutex);
    Net &u = *net;
    if (u.udp_fd < 0)
        return IQNET_ERR_STREAM;
    if (!u.started || num == 0)
        return 0;

    const size_t item = wire_unit_bytes(wire, nch);  // one sample of every channel
    size_t done = 0;
    for (;;)
    {
        if (interrupted)  // stop() is waiting for this thread
            return done != 0 ? int(done) : IQNET_ERR_TIMEOUT;

        // 1. hand out what is already decoded / received
        if (wire == WIRE_CS12)
        {
            if (done != 0 && cs12.overflowed())
                return int(done);
            if (cs12.take_overflow())  // sync burst missing or counter jump in the received data
                return report_gap(0);
            done += cs12.take(format, buffs, done, num - done);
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
            long long waitUs = 0;
            if (done < least)
                waitUs =
                    std::chrono::duration_cast<std::chrono::microseconds>(deadline - clk::now())
                        .count();
            const int r = fill(waitUs);
            if (r < 0)
                return done != 0 ? int(done) : r;
            if (r == 0)
            {
                if (done >= least)
                    return int(done);
                if (clk::now() >= deadline)
                {
                    if (done != 0)
                        return int(done);
                    // a caller that never waits has to hear of the end as well
                    return board_alive() ? IQNET_ERR_TIMEOUT : IQNET_ERR_STREAM;
                }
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
    }
}

int UdpRx::report_gap(const uint64_t samples)
{
    std::lock_guard<std::mutex> lock(stats_mutex);
    published.last_gap = samples;
    return IQNET_ERR_OVERFLOW;
}

}  // namespace iqnet
