// SPDX-License-Identifier: MIT
// UDP TX transport (device arg tezuka_tx_transport=udp).
//
// The host sends I/Q straight to the FPGA: the PL takes the datagrams off the Ethernet
// receive path, buffers them in a FIFO and plays them on the DAC, see iqnet_proto.h.
// A control connection of its own (TCP IQNET_CTRL_PORT) starts the session (TXSTART) and
// stops it (TXSTOP, or by closing it), so RX and TX are independent.
//
// Flow control: the PL reports every 200 us how far it has played (consumed). The host keeps
// the bytes in flight below the FIFO size, so the FIFO cannot overflow and writeStream()
// runs at the DAC rate. Nothing is retransmitted: the PL plays lost data as zeros. If the
// last datagrams in the window are lost, consumed stops short of sent and the window never
// opens again; after STALL without movement one datagram is sent regardless, which lets the
// PL see the gap and go on.
//
// Samples are collected per channel until they fill a datagram, converted to the resolution
// of the wire format on the way. A datagram is only completed when there is credit for it,
// so everything writeStream() reports as taken has left the host when it returns, except
// for less than one datagram.

#include "PlutoSDR_IqNet.hpp"

#include <SoapySDR/Constants.h>
#include <SoapySDR/Errors.h>
#include <SoapySDR/Logger.hpp>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <fcntl.h>
#include <netinet/udp.h>
#include <poll.h>
#include <stdexcept>
#include <sys/socket.h>
#include <sys/uio.h>
#include <thread>
#include <unistd.h>

#if defined(__linux__) && !defined(UDP_SEGMENT)
#define UDP_SEGMENT 103
#endif

static_assert(sizeof(iqnet_tx_hdr) == IQNET_TX_HDR_LEN, "iqnet_tx_hdr must be 16 bytes");
static_assert(sizeof(iqnet_tx_status) == IQNET_STATUS_LEN, "iqnet_tx_status must be 64 bytes");
static_assert(CS12_BURST * MAX_CHANNELS * 186 == IQNET_MAX_PAYLOAD_CS12_2CH, "CS12 payload limit");

namespace iqnet
{

namespace
{

constexpr int CTRL_START_MS = 10000;
constexpr int CTRL_STOP_MS = 12000;
constexpr int CTRL_STATS_MS = 1000;
constexpr std::chrono::milliseconds STALL(20);
constexpr std::chrono::milliseconds DRAIN_STALL(50);
constexpr size_t MAX_SEGMENTS = 64;      // UDP_MAX_SEGMENTS of every kernel with UDP GSO
constexpr size_t MAX_GSO_BYTES = 65000;  // one GSO send is limited like one IP packet
constexpr size_t IP_UDP_HDR_LEN = 28;
constexpr uint64_t MAX_IN_FLIGHT = 1000;        // datagrams; the PL has 1024 descriptors
constexpr size_t DEFAULT_START_LEVEL = 131072;  // half of the FIFO of the PL
constexpr int SOCKET_BUFFER = 1 << 20;          // well above the FIFO of the board

// distance from b to a on the 48 bit offset scale
int64_t offset_diff(const uint64_t a, const uint64_t b)
{
    return int64_t((a - b) << 16) >> 16;
}

unsigned mask_channels(const unsigned mask)
{
    return (mask & 1) + (mask >> 1 & 1);
}

}  // namespace

UdpTx::UdpTx(const IqNetConfig &_cfg, const plutosdrStreamFormat _format, const WireFormat _wire,
             const unsigned _chan_mask)
    : cfg(_cfg), format(_format), wire(_wire), chan_mask(_chan_mask),
      nch(mask_channels(_chan_mask))
{
}

UdpTx::~UdpTx()
{
    stop(false);
}

size_t UdpTx::mtu() const
{
    // before TXSTART the limit of the board is not known yet; assume the protocol's
    const size_t len = payload != 0 ? payload : stream_payload(cfg, wire, nch, IQNET_MAX_PAYLOAD);
    const size_t n = std::min(MAX_SEGMENTS, MAX_GSO_BYTES / (IQNET_TX_HDR_LEN + len));
    return n * len / wire_unit_bytes(wire, nch) * wire_unit_samples(wire);
}

int UdpTx::start(const unsigned interp)
{
    stop(false);

    std::lock_guard<std::mutex> session(session_mutex);
    std::lock_guard<std::mutex> io(io_mutex);
    std::lock_guard<std::mutex> reader(reader_mutex);
    const int r = start_session(interp);
    if (r != 0)
        end_session();
    return r;
}

int UdpTx::start_session(const unsigned interp)
{
    std::string err;
    if (!ctrl.open(cfg.host, cfg.ctrl_port, err))
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: %s (is iqnetd running on the board?)",
                      err.c_str());
        return SOAPY_SDR_STREAM_ERROR;
    }

    udp_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (udp_fd < 0)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: UDP socket: %s", strerror(errno));
        return SOAPY_SDR_STREAM_ERROR;
    }
    set_cloexec(udp_fd);
    fcntl(udp_fd, F_SETFL, fcntl(udp_fd, F_GETFL) | O_NONBLOCK);
    setsockopt(udp_fd, SOL_SOCKET, SO_SNDBUF, &SOCKET_BUFFER, sizeof(SOCKET_BUFFER));
    setsockopt(udp_fd, SOL_SOCKET, SO_RCVBUF, &SOCKET_BUFFER, sizeof(SOCKET_BUFFER));
#ifdef __linux__
    // the PL does not reassemble IP fragments: too long datagrams must fail instead
    const int discover = IP_PMTUDISC_DO;
    setsockopt(udp_fd, IPPROTO_IP, IP_MTU_DISCOVER, &discover, sizeof(discover));
#endif

    // the PL compares the source address with the peer of the control connection
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    socklen_t len = sizeof(a);
    if (getsockname(ctrl.fd, (struct sockaddr *)&a, &len) == 0)
        a.sin_port = 0;
    len = sizeof(a);
    if (bind(udp_fd, (const struct sockaddr *)&a, sizeof(a)) != 0 ||
        getsockname(udp_fd, (struct sockaddr *)&a, &len) != 0)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: bind: %s", strerror(errno));
        return SOAPY_SDR_STREAM_ERROR;
    }

    std::string cmd = "TXSTART " + std::to_string(ntohs(a.sin_port)) + " " + wire_mode(wire);
    if (chan_mask != 1)
        cmd += " channels=" + std::to_string(chan_mask);
    if (interp != 1)
        cmd += " interp=" + std::to_string(interp);
    // small datagrams: the descriptors run out before the default start level is there
    size_t start_level = cfg.tx_start_level;
    const size_t reachable = MAX_IN_FLIGHT * stream_payload(cfg, wire, nch, IQNET_MAX_PAYLOAD);
    if (start_level == 0 && reachable < DEFAULT_START_LEVEL)
        start_level = reachable / 2;
    if (start_level != 0)
        cmd += " start_level=" + std::to_string(start_level);

    std::string reply;
    if (!ctrl.send_all(cmd + "\n") || !ctrl.read_line(CTRL_START_MS, reply))
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: no reply to TXSTART from %s",
                      addr_str(ctrl.peer).c_str());
        return SOAPY_SDR_STREAM_ERROR;
    }
    unsigned long port = 0, fifo = 0, max_payload = 0;
    if (sscanf(reply.c_str(), "OK %lu %lu %lu", &port, &fifo, &max_payload) != 3 || port == 0 ||
        port > 65535 || max_payload < wire_unit_bytes(wire, nch) ||
        max_payload > IQNET_MAX_PAYLOAD)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: TXSTART refused by %s: %s",
                      addr_str(ctrl.peer).c_str(), reply.c_str());
        return SOAPY_SDR_STREAM_ERROR;
    }

    payload = stream_payload(cfg, wire, nch, max_payload);
    if (cfg.payload != 0 && payload != cfg.payload)
        SoapySDR_logf(SOAPY_SDR_INFO, "iqnet: TX payload rounded down to %lu bytes for %s",
                      (unsigned long)payload, wire_mode(wire));
    const uint64_t reserve = 2 * (payload + 64);
    if (fifo < reserve + payload)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: the FIFO of the board is too small: %lu bytes",
                      fifo);
        return SOAPY_SDR_STREAM_ERROR;
    }
    window = std::min<uint64_t>(fifo - reserve, MAX_IN_FLIGHT * payload);
    if (start_level > window)
    {
        // The player would wait for data that the flow control holds back, at low sample
        // rates for ever
        SoapySDR_logf(SOAPY_SDR_ERROR,
                      "iqnet TX: tezuka_tx_start_level=%lu is too high, at most %llu bytes are "
                      "in flight with %lu B/datagram",
                      (unsigned long)start_level, (unsigned long long)window,
                      (unsigned long)payload);
        return SOAPY_SDR_STREAM_ERROR;
    }

    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr = ctrl.peer;
    a.sin_port = htons(uint16_t(port));
    if (connect(udp_fd, (const struct sockaddr *)&a, sizeof(a)) != 0)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: connect: %s", strerror(errno));
        return SOAPY_SDR_STREAM_ERROR;
    }
#ifdef __linux__
    int mtu = 0;
    len = sizeof(mtu);
    const size_t packet = IP_UDP_HDR_LEN + IQNET_TX_HDR_LEN + payload;
    if (getsockopt(udp_fd, IPPROTO_IP, IP_MTU, &mtu, &len) == 0 && size_t(mtu) < packet)
    {
        SoapySDR_logf(SOAPY_SDR_ERROR,
                      "iqnet TX: tezuka_udp_payload=%lu needs MTU %lu on the interface to %s, "
                      "it has %d",
                      (unsigned long)payload, (unsigned long)packet, addr_str(ctrl.peer).c_str(),
                      mtu);
        return SOAPY_SDR_STREAM_ERROR;
    }
#endif

    samples = payload / wire_unit_bytes(wire, nch) * wire_unit_samples(wire);
    for (size_t ch = 0; ch < nch; ch++)
        work[ch].assign(2 * samples, 0);
    batch = std::min(MAX_SEGMENTS, MAX_GSO_BYTES / (IQNET_TX_HDR_LEN + payload));
    slab.assign(batch * (IQNET_TX_HDR_LEN + payload), 0);
    fill = queued = 0;
    gso = true;
    sent = 0;
    seq = 0;
    burst_open = closed = silence_reported = false;
    refused = forced = 0;

    std::lock_guard<std::mutex> status(status_mutex);
    have_status = false;
    status_seq = 0;
    consumed = 0;
    last_status = last_move = clk::now();
    underflows_seen = 0;
    underflows_pending = 0;
    started = true;

    SoapySDR_logf(SOAPY_SDR_INFO,
                  "iqnet: transmitting %s, channel mask %u, interpolation %u, to %s:%lu, "
                  "%lu B/datagram, FIFO %lu B",
                  wire_mode(wire), chan_mask, interp, addr_str(ctrl.peer).c_str(), port,
                  (unsigned long)payload, fifo);
    return 0;
}

void UdpTx::end_session()
{
    if (ctrl.fd >= 0 && started)
    {
        std::string line;
        if (ctrl.send_all("TXSTATS\n") && ctrl.read_line(CTRL_STATS_MS, line))
        {
            SoapySDR_logf(SOAPY_SDR_INFO, "iqnet board: %s", line.c_str());
            unsigned long long gaps = 0, late = 0, drops = 0, bad = 0;
            stats_value(line, "gaps", gaps);
            stats_value(line, "late", late);
            stats_value(line, "drops", drops);
            stats_value(line, "bad", bad);
            if ((gaps | late | drops | bad) != 0)
                SoapySDR_logf(SOAPY_SDR_WARNING,
                              "iqnet board: TX data was lost: gaps=%llu late=%llu drops=%llu "
                              "bad=%llu",
                              gaps, late, drops, bad);
        }
        if (!ctrl.send_all("TXSTOP\n") || !ctrl.read_line(CTRL_STOP_MS, line) ||
            line.compare(0, 2, "OK") != 0)
            SoapySDR_logf(SOAPY_SDR_WARNING, "iqnet: TXSTOP not confirmed (%s)", line.c_str());
    }
    ctrl.close();
    if (udp_fd >= 0)
        close(udp_fd);
    udp_fd = -1;

    if (started)
        SoapySDR_logf(SOAPY_SDR_INFO,
                      "iqnet host: TX datagrams=%lu bytes=%llu played=%llu forced=%llu "
                      "refused=%llu",
                      (unsigned long)seq, (unsigned long long)sent, (unsigned long long)consumed,
                      (unsigned long long)forced, (unsigned long long)refused);
    started = false;
}

void UdpTx::stop(const bool drain)
{
    std::lock_guard<std::mutex> session(session_mutex);
    if (!started)
        return;

    if (drain)
    {
        // a writer that still runs in another thread means the burst is not over
        std::unique_lock<std::mutex> io(io_mutex, std::try_to_lock);
        if (io.owns_lock() && !burst_open && fill == 0)
            drain_burst();
    }

    stopping = true;
    wake.set();
    std::lock_guard<std::mutex> io(io_mutex);
    std::lock_guard<std::mutex> reader(reader_mutex);
    end_session();
    wake.clear();
    stopping = false;
}

uint64_t UdpTx::in_flight() const
{
    const int64_t d = offset_diff(sent, consumed);
    return d > 0 ? uint64_t(d) : 0;
}

// TXSTOP discards the FIFO: wait until the board has played everything
void UdpTx::drain_burst()
{
    const clk::time_point begin = clk::now();
    for (;;)
    {
        poll_status();
        clk::time_point deadline;
        {
            std::lock_guard<std::mutex> status(status_mutex);
            if (in_flight() == 0)
                break;
            deadline = std::max(begin, last_move) + DRAIN_STALL;
        }
        if (clk::now() >= deadline)
        {
            SoapySDR_logf(SOAPY_SDR_WARNING, "iqnet TX: the board did not play the whole burst");
            return;
        }
        struct pollfd fds[2] = {{udp_fd, POLLIN, 0}, {ctrl.fd, POLLIN, 0}};
        if (poll(fds, 2, ms_until(deadline)) > 0 && fds[1].revents != 0 && !ctrl.service())
            return;
    }
    if (sent != 0)  // consumed counts at the FIFO; let the filters and the DAC FIFO run out
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
}

// Take every status datagram queued on the socket; never blocks.
void UdpTx::poll_status()
{
    std::lock_guard<std::mutex> status(status_mutex);
    for (;;)
    {
        uint8_t b[2 * IQNET_STATUS_LEN];
        const ssize_t n = recv(udp_fd, b, sizeof(b), MSG_DONTWAIT);
        if (n < 0)
        {
            if (errno == ECONNREFUSED)
                note_refused();
            else if (errno != EINTR)
                return;
            continue;
        }
        if (n < IQNET_STATUS_LEN || get_le32(b) != IQNET_STATUS_MAGIC)
            continue;
        // The board cannot have played what was never sent: a leftover of another session.
        // Believing it would switch the flow control off for good.
        const uint64_t played = get_le64(b + 8) & IQNET_TX_OFFSET_MASK;
        if (offset_diff(played, sent) > 0)
            continue;
        const uint32_t s = get_le32(b + 4);
        if (have_status && int32_t(s - status_seq) <= 0)
            continue;  // reordered or duplicate
        have_status = true;
        status_seq = s;
        last_status = clk::now();

        if (offset_diff(played, consumed) > 0)
        {
            consumed = played;
            last_move = last_status;
        }
        const uint32_t underflows = get_le32(b + 28);
        underflows_pending += underflows - underflows_seen;
        underflows_seen = underflows;
    }
}

// ECONNREFUSED: the ICMP answer of the board's Linux to a datagram the PL did not take.
// The socket reports every ICMP message once.
void UdpTx::note_refused()
{
    if (refused++ == 0)
        SoapySDR_logf(SOAPY_SDR_WARNING,
                      "iqnet TX: %s refuses the data: the PL does not take it off the network "
                      "(is the link 1 Gbit/s?)",
                      addr_str(ctrl.peer).c_str());
}

bool UdpTx::have_credit()
{
    std::lock_guard<std::mutex> status(status_mutex);
    return in_flight() + payload <= window;
}

// Wait until one more datagram may be sent.
// Returns 1 if it may, 0 on timeout, or a SOAPY_SDR_* error.
int UdpTx::wait_credit(const clk::time_point &deadline)
{
    for (;;)
    {
        if (stopping || ctrl.fd < 0)
            return SOAPY_SDR_STREAM_ERROR;

        poll_status();
        const clk::time_point now = clk::now();
        if (have_credit())
        {
            closed = false;
            return 1;
        }
        if (!closed)
        {
            closed = true;
            closed_since = now;
        }

        clk::time_point stall_end;
        clk::time_point heard;
        {
            std::lock_guard<std::mutex> status(status_mutex);
            stall_end = std::max(closed_since, last_move) + STALL;
            heard = last_status;
        }
        if (now >= stall_end)
        {
            closed_since = now;
            forced++;
            return 1;
        }
        if (!silence_reported && now - heard > std::chrono::seconds(1))
        {
            silence_reported = true;
            SoapySDR_logf(SOAPY_SDR_WARNING,
                          "iqnet TX: no status datagrams from %s: is UDP from the board blocked "
                          "by a firewall?",
                          addr_str(ctrl.peer).c_str());
        }
        if (now >= deadline)
            return 0;

        struct pollfd fds[3] = {{udp_fd, POLLIN, 0}, {ctrl.fd, POLLIN, 0}, {wake.fd(), POLLIN, 0}};
        const int r = poll(fds, 3, ms_until(std::min(deadline, stall_end)));
        if (r < 0 && errno != EINTR)
        {
            SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: poll: %s", strerror(errno));
            return SOAPY_SDR_STREAM_ERROR;
        }
        if (r > 0 && fds[1].revents != 0 && !ctrl.service())
            return SOAPY_SDR_STREAM_ERROR;
    }
}

// Move the collected samples into the next datagram of the slab.
void UdpTx::pack_datagram(const bool eob)
{
    uint8_t *d = slab.data() + queued * (IQNET_TX_HDR_LEN + payload);
    const uint64_t offset = sent;
    put_le32(d, IQNET_TX_MAGIC);
    put_le32(d + 4, seq);
    put_le64(d + 8, offset | (eob ? IQNET_TX_F_EOB : 0));
    const int16_t *const rails[MAX_CHANNELS] = {work[0].data(), work[1].data()};
    tx_pack(wire, rails, nch, d + IQNET_TX_HDR_LEN, samples);
    sent = (offset + payload) & IQNET_TX_OFFSET_MASK;
    seq++;
    queued++;
    fill = 0;
    burst_open = !eob;
}

// Hand datagrams first..queued-1 to the kernel, as many as it takes in one call.
// Returns their number or -1 with errno.
ssize_t UdpTx::transmit(const size_t first)
{
    const size_t stride = IQNET_TX_HDR_LEN + payload;
    uint8_t *const data = slab.data() + first * stride;
    const size_t n = queued - first;
#ifdef __linux__
    if (gso && n > 1)
    {
        struct iovec iov = {data, n * stride};
        union
        {
            struct cmsghdr align;
            char buf[CMSG_SPACE(sizeof(uint16_t))];
        } control;
        memset(&control, 0, sizeof(control));
        struct msghdr msg;
        memset(&msg, 0, sizeof(msg));
        msg.msg_iov = &iov;
        msg.msg_iovlen = 1;
        msg.msg_control = control.buf;
        msg.msg_controllen = sizeof(control.buf);
        struct cmsghdr *c = CMSG_FIRSTHDR(&msg);
        c->cmsg_level = IPPROTO_UDP;
        c->cmsg_type = UDP_SEGMENT;
        c->cmsg_len = CMSG_LEN(sizeof(uint16_t));
        const uint16_t segment = uint16_t(stride);
        memcpy(CMSG_DATA(c), &segment, sizeof(segment));

        const ssize_t r = sendmsg(udp_fd, &msg, MSG_DONTWAIT);
        if (r >= 0)
            return ssize_t(n);
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS ||
            errno == ECONNREFUSED)
            return -1;
        // the kernel or the interface cannot segment; sendmmsg() reports real errors
        gso = false;
        SoapySDR_logf(SOAPY_SDR_DEBUG, "iqnet TX: no UDP GSO (%s), using sendmmsg",
                      strerror(errno));
    }

    struct mmsghdr msgs[MAX_SEGMENTS];
    struct iovec iov[MAX_SEGMENTS];
    memset(msgs, 0, n * sizeof(msgs[0]));
    for (size_t i = 0; i < n; i++)
    {
        iov[i].iov_base = data + i * stride;
        iov[i].iov_len = stride;
        msgs[i].msg_hdr.msg_iov = &iov[i];
        msgs[i].msg_hdr.msg_iovlen = 1;
    }
    return sendmmsg(udp_fd, msgs, unsigned(n), MSG_DONTWAIT);
#else
    return ::send(udp_fd, data, stride, MSG_DONTWAIT) < 0 ? -1 : 1;
#endif
}

// Send the packed datagrams. Returns 0 or a SOAPY_SDR_* error.
int UdpTx::flush()
{
    const clk::time_point deadline = clk::now() + std::chrono::seconds(1);
    size_t done = 0;
    int result = 0;
    while (done < queued)
    {
        const ssize_t r = transmit(done);
        if (r > 0)
        {
            done += size_t(r);
            continue;
        }
        if (errno == EINTR)
            continue;
        if (errno == ECONNREFUSED)
        {
            note_refused();  // about an earlier datagram; this one was not sent
            continue;
        }
        if ((errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS) && !stopping &&
            clk::now() < deadline)
        {
            // a full interface queue (ENOBUFS) does not show in poll(), hence the short wait
            struct pollfd p = {udp_fd, POLLOUT, 0};
            if (errno == ENOBUFS)
                std::this_thread::sleep_for(std::chrono::microseconds(100));
            else
                poll(&p, 1, 10);
            continue;
        }
        if (!stopping)
            SoapySDR_logf(SOAPY_SDR_ERROR, "iqnet TX: send: %s%s", strerror(errno),
                          errno == EMSGSIZE ? " (tezuka_udp_payload exceeds the MTU)" : "");
        result = SOAPY_SDR_STREAM_ERROR;
        break;
    }
    queued = 0;
    return result;
}

int UdpTx::send(const void *const *buffs, const size_t num, const bool eob, const long timeoutUs)
{
    std::lock_guard<std::mutex> io(io_mutex);
    if (!started || stopping || ctrl.fd < 0)
        return SOAPY_SDR_STREAM_ERROR;

    const clk::time_point deadline = deadline_in(timeoutUs);
    const size_t elem = host_elem_size(format);
    size_t done = 0;
    poll_status();  // keeps the socket queue short even if the window never closes

    for (;;)
    {
        const size_t n = std::min(num - done, samples - fill);
        const bool last = done + n == num;
        // end-of-burst goes into the last datagram of the burst; if that one has left
        // already, a datagram of zeros carries it
        const bool finish = eob && last && (burst_open || fill + n != 0);

        if (finish || fill + n == samples)
        {
            if (!have_credit())
            {
                int r = flush();
                if (r == 0)
                    r = wait_credit(deadline);
                if (r <= 0)
                    return done != 0 ? int(done) : r == 0 ? SOAPY_SDR_TIMEOUT : r;
            }
        }

        for (size_t ch = 0; ch < nch; ch++)
            if (n != 0)
                tx_from_host(wire, format, (const uint8_t *)buffs[ch] + done * elem,
                             work[ch].data() + 2 * fill, n);
        fill += n;
        done += n;

        if (finish)
        {
            for (size_t ch = 0; ch < nch; ch++)
                std::fill(work[ch].begin() + ptrdiff_t(2 * fill), work[ch].end(), int16_t(0));
            fill = samples;
        }
        if (fill == samples)
        {
            pack_datagram(finish);
            if (queued == batch)
            {
                const int r = flush();
                if (r != 0)
                    return r;
            }
        }
        if (done == num)
            break;
    }
    const int r = flush();
    return r != 0 ? r : int(done);
}

int UdpTx::wait_status(const long timeoutUs)
{
    const clk::time_point deadline = deadline_in(timeoutUs);
    {
        std::lock_guard<std::mutex> reader(reader_mutex);
        for (;;)
        {
            if (started)
                poll_status();
            {
                std::lock_guard<std::mutex> status(status_mutex);
                if (underflows_pending != 0)
                {
                    underflows_pending--;
                    return SOAPY_SDR_UNDERFLOW;
                }
            }
            if (clk::now() >= deadline)
                return SOAPY_SDR_TIMEOUT;
            if (!started || stopping)
                break;
            struct pollfd fds[2] = {{udp_fd, POLLIN, 0}, {wake.fd(), POLLIN, 0}};
            poll(fds, 2, ms_until(deadline));
        }
    }
    // nothing to wait for: keep a status thread from spinning, but let start() proceed
    std::this_thread::sleep_until(std::min(deadline, clk::now() + std::chrono::milliseconds(100)));
    return SOAPY_SDR_TIMEOUT;
}

}  // namespace iqnet
