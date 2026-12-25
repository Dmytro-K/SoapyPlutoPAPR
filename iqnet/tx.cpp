// SPDX-License-Identifier: MIT
// UDP TX.
//
// The host sends I/Q straight to the FPGA: the PL takes the datagrams off the Ethernet
// receive path, buffers them in a FIFO and plays them on the DAC, see iqnet_proto.h.
// A control connection of its own (TCP IQNET_CTRL_PORT) starts the session (TXSTART) and
// stops it (TXSTOP, or by closing it), so RX and TX are independent.
//
// Flow control: the PL reports every 200 us how far it has played (consumed). The host keeps
// the bytes in flight below the FIFO size, so the FIFO cannot overflow and send()
// runs at the DAC rate. Nothing is retransmitted: the PL plays lost data as zeros. If the
// last datagrams in the window are lost, consumed stops short of sent and the window never
// opens again; after STALL without movement one datagram is sent regardless, which lets the
// PL see the gap and go on.
//
// Samples are collected per channel until they fill a datagram, converted to the resolution
// of the wire format on the way. A datagram is only completed when there is credit for it,
// so everything send() reports as taken has left the host when it returns, except
// for less than one datagram.
//
// Threads: between start() and stop() an I/O thread owns the loop. It takes the status
// datagrams, notices when the board hangs up, and hands the packed datagrams to the system on
// behalf of the writer, who waits for that.

#include "tx.hpp"

#include "iqnet_proto.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <thread>

static_assert(sizeof(iqnet_tx_hdr) == IQNET_TX_HDR_LEN, "iqnet_tx_hdr must be 16 bytes");
static_assert(sizeof(iqnet_tx_status) == IQNET_STATUS_LEN, "iqnet_tx_status must be 64 bytes");
static_assert(iqnet::CS12_BURST * iqnet::MAX_CHANNELS * 186 == IQNET_MAX_PAYLOAD_CS12_2CH,
              "CS12 payload limit");

namespace iqnet
{

namespace
{

constexpr int CTRL_START_MS = 10000;
constexpr int CTRL_STOP_MS = 12000;
constexpr int CTRL_STATS_MS = 1000;
constexpr std::chrono::milliseconds STALL(20);
constexpr std::chrono::milliseconds DRAIN_STALL(50);
constexpr size_t MAX_SEGMENTS = 64;       // the limit of every Linux that can split a send
constexpr size_t MAX_SEND_BYTES = 65000;  // one send is limited like one IP packet
constexpr size_t IP_UDP_HDR_LEN = 28;
constexpr uint64_t MAX_IN_FLIGHT = 1000;        // datagrams; the PL has 1024 descriptors
constexpr size_t DEFAULT_START_LEVEL = 131072;  // half of the FIFO of the PL
constexpr size_t SOCKET_BUFFER = 1 << 20;       // well above the FIFO of the board

// distance from b to a on the 48 bit offset scale
int64_t offset_diff(const uint64_t a, const uint64_t b)
{
    return int64_t((a - b) << 16) >> 16;
}

}  // namespace

UdpTx::UdpTx(const NetConfig &_cfg, const HostFormat _format, const WireFormat _wire,
             const unsigned _chan_mask)
    : cfg(_cfg), format(_format), wire(_wire), chan_mask(_chan_mask),
      nch(mask_channels(_chan_mask))
{
    io.on_wake = [this] { on_wake(); };
}

UdpTx::~UdpTx()
{
    stop(false);
}

size_t UdpTx::mtu() const
{
    // before TXSTART the limit of the board is not known yet; assume the protocol's
    const size_t len = payload != 0 ? payload : stream_payload(cfg, wire, nch, IQNET_MAX_PAYLOAD);
    const size_t n = std::min(MAX_SEGMENTS, MAX_SEND_BYTES / (IQNET_TX_HDR_LEN + len));
    return n * len / wire_unit_bytes(wire, nch) * wire_unit_samples(wire, nch);
}

void UdpTx::start(const unsigned interp)
{
    stop(false);

    std::lock_guard<std::mutex> session(session_mutex);
    std::lock_guard<std::mutex> writer(io_mutex);
    std::lock_guard<std::mutex> reader(reader_mutex);
    try
    {
        start_session(interp);
    }
    catch (...)
    {
        end_session();
        throw;
    }
}

void UdpTx::start_session(const unsigned interp)
{
    std::string err;
    if (!ctrl.open(cfg, err))
    {
        throw Error(IQNET_ERR_CONNECT, err + " (is iqnetd running on the board?)");
    }

    sock.open();
    sock.set_send_buffer(SOCKET_BUFFER);
    sock.set_receive_buffer(SOCKET_BUFFER);
    sock.forbid_fragments();  // the PL does not reassemble them: too long datagrams must fail
    // the PL compares the source address with the peer of the control connection
    sock.bind(ctrl.local_address(), 0);

    std::string cmd = "TXSTART " + std::to_string(sock.port()) + " " + wire_mode(wire);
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
        throw Error(IQNET_ERR_CONNECT, "no reply to TXSTART from " + addr_str(ctrl.peer));
    }
    unsigned long port = 0, fifo = 0, max_payload = 0;
    if (sscanf(reply.c_str(), "OK %lu %lu %lu", &port, &fifo, &max_payload) != 3 || port == 0 ||
        port > 65535 || max_payload < wire_unit_bytes(wire, nch) ||
        max_payload > IQNET_MAX_PAYLOAD)
    {
        throw Error(refusal_code(reply),
                    "TXSTART refused by " + addr_str(ctrl.peer) + ": " + reply);
    }

    payload = stream_payload(cfg, wire, nch, max_payload);
    if (cfg.payload != 0 && payload != cfg.payload)
        logmsg(IQNET_LOG_INFO, "iqnet: TX payload rounded down to %lu bytes for %s",
               (unsigned long)payload, wire_mode(wire));
    const uint64_t reserve = 2 * (payload + 64);
    if (fifo < reserve + payload)
    {
        throw Error(IQNET_ERR_BOARD,
                    "the FIFO of the board is too small: " + std::to_string(fifo) + " bytes");
    }
    window = std::min<uint64_t>(fifo - reserve, MAX_IN_FLIGHT * payload);
    if (start_level > window)
    {
        // The player would wait for data that the flow control holds back, at low sample
        // rates for ever
        throw Error(IQNET_ERR_INVALID, "the TX start level " + std::to_string(start_level) +
                                           " is too high, at most " + std::to_string(window) +
                                           " bytes are in flight with " + std::to_string(payload) +
                                           " B/datagram");
    }

    sock.connect(ctrl.peer, uint16_t(port));
    const size_t mtu = sock.mtu();
    const size_t packet = IP_UDP_HDR_LEN + IQNET_TX_HDR_LEN + payload;
    if (mtu != 0 && mtu < packet)
    {
        throw Error(IQNET_ERR_INVALID, "a payload of " + std::to_string(payload) + " needs MTU " +
                                           std::to_string(packet) + " on the interface to " +
                                           addr_str(ctrl.peer) + ", it has " +
                                           std::to_string(mtu));
    }

    samples = payload / wire_unit_bytes(wire, nch) * wire_unit_samples(wire, nch);
    for (size_t ch = 0; ch < nch; ch++)
        work[ch].assign(2 * samples, 0);
    batch = std::min(MAX_SEGMENTS, MAX_SEND_BYTES / (IQNET_TX_HDR_LEN + payload));
    slab.assign(batch * (IQNET_TX_HDR_LEN + payload), 0);
    fill = queued = 0;
    split = sock.split_sent(IQNET_TX_HDR_LEN + payload);
    position = 0;
    seq = 0;
    burst_open = closed = silence_reported = false;
    refusals = forced = 0;
    job = JOB_NONE;
    {
        std::lock_guard<std::mutex> status(status_mutex);
        have_status = false;
        status_seq = 0;
        consumed = 0;
        last_status = last_move = clk::now();
        underflows_seen = 0;
        underflows_pending = 0;
        st = TxStats();
        ended = false;
    }

    fine_timer.reset(new FineTimer);
    sock.start_receiving();
    ctrl.monitor([this] {
        std::lock_guard<std::mutex> status(status_mutex);
        ended = true;
        moved.notify_all();
    });
    started = true;  // from here on TXSTOP is needed
    io.start_thread();

    logmsg(IQNET_LOG_INFO,
           "iqnet: transmitting %s, channel mask %u, interpolation %u, to %s:%lu, "
           "%lu B/datagram, FIFO %lu B",
           wire_mode(wire), chan_mask, interp, addr_str(ctrl.peer).c_str(), port,
           (unsigned long)payload, fifo);
}

void UdpTx::end_session()
{
    io.stop_thread();
    ctrl.monitor(nullptr);
    if (ctrl.is_open() && started)
    {
        std::string line;
        const bool answers = ctrl.send_all("TXSTATS\n") && ctrl.read_line(CTRL_STATS_MS, line);
        if (answers)
        {
            logmsg(IQNET_LOG_INFO, "iqnet board: %s", line.c_str());
            unsigned long long gaps = 0, late = 0, drops = 0, bad = 0, underflows = 0;
            stats_value(line, "gaps", gaps);
            stats_value(line, "late", late);
            stats_value(line, "drops", drops);
            stats_value(line, "bad", bad);
            stats_value(line, "underflows", underflows);
            {
                // the last status datagrams may not have come: these are the final counters
                std::lock_guard<std::mutex> status(status_mutex);
                st.gaps = std::max<uint64_t>(st.gaps, gaps);
                st.late = std::max<uint64_t>(st.late, late);
                st.drops = std::max<uint64_t>(st.drops, drops);
                st.bad = std::max<uint64_t>(st.bad, bad);
                st.underflows = std::max<uint64_t>(st.underflows, underflows);
            }
            if ((gaps | late | drops | bad) != 0)
                logmsg(IQNET_LOG_WARNING,
                       "iqnet board: TX data was lost: gaps=%llu late=%llu drops=%llu "
                       "bad=%llu",
                       gaps, late, drops, bad);
        }
        if (!answers)  // closing the connection stops the stream as well
            logmsg(IQNET_LOG_WARNING, "iqnet: %s does not answer, closing the connection",
                   addr_str(ctrl.peer).c_str());
        else if (!ctrl.send_all("TXSTOP\n") || !ctrl.read_line(CTRL_STOP_MS, line) ||
                 line.compare(0, 2, "OK") != 0)
            logmsg(IQNET_LOG_WARNING, "iqnet: TXSTOP not confirmed (%s)", line.c_str());
    }
    ctrl.close();
    sock.close();
    fine_timer.reset();

    if (started)
        logmsg(IQNET_LOG_INFO,
               "iqnet host: TX datagrams=%lu bytes=%llu played=%llu forced=%llu "
               "refused=%llu",
               (unsigned long)seq, (unsigned long long)position, (unsigned long long)consumed,
               (unsigned long long)forced, (unsigned long long)refusals);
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
        std::unique_lock<std::mutex> writer(io_mutex, std::try_to_lock);
        if (writer.owns_lock() && !burst_open && fill == 0)
            drain_burst();
    }

    {
        std::lock_guard<std::mutex> status(status_mutex);  // the waiting threads look at it there
        stopping = true;
    }
    moved.notify_all();
    io.wake();  // gives up what the system does not take
    std::lock_guard<std::mutex> writer(io_mutex);
    std::lock_guard<std::mutex> reader(reader_mutex);
    end_session();
    stopping = false;
}

uint64_t UdpTx::in_flight() const
{
    const int64_t d = offset_diff(position, consumed);
    return d > 0 ? uint64_t(d) : 0;
}

// TXSTOP discards the FIFO: wait until the board has played everything
void UdpTx::drain_burst()
{
    const clk::time_point begin = clk::now();
    std::unique_lock<std::mutex> status(status_mutex);
    while (in_flight() != 0)
    {
        if (ended)
            return;
        const clk::time_point deadline = std::max(begin, last_move) + DRAIN_STALL;
        if (clk::now() >= deadline)
        {
            status.unlock();
            logmsg(IQNET_LOG_WARNING, "iqnet TX: the board did not play the whole burst");
            return;
        }
        moved.wait_until(status, deadline);
    }
    status.unlock();
    if (position != 0)  // consumed counts at the FIFO; let the filters and the DAC FIFO run out
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
}

uint8_t *UdpTx::receive_buffer(size_t &size)
{
    size = sizeof(status_buffer);
    return status_buffer;
}

// A status datagram
void UdpTx::received(const size_t len, const uint32_t from, const bool cut)
{
    const uint8_t *const b = status_buffer;
    (void)from;  // the socket is connected: nobody else gets through
    if (cut || len < IQNET_STATUS_LEN || get_le32(b) != IQNET_STATUS_MAGIC)
        return;

    std::lock_guard<std::mutex> status(status_mutex);
    // The board cannot have played what was never sent: a leftover of another session.
    // Believing it would switch the flow control off for good.
    const uint64_t played = get_le64(b + 8) & IQNET_TX_OFFSET_MASK;
    if (offset_diff(played, position) > 0)
        return;
    const uint32_t s = get_le32(b + 4);
    if (have_status && int32_t(s - status_seq) <= 0)
        return;  // reordered or duplicate
    have_status = true;
    status_seq = s;
    last_status = clk::now();

    bool news = false;
    if (offset_diff(played, consumed) > 0)
    {
        consumed = played;
        last_move = last_status;
        news = true;
    }
    st.gaps = get_le32(b + 32);
    st.late = get_le32(b + 36);
    st.drops = get_le32(b + 40);
    st.bad = get_le32(b + 44);
    const uint32_t underflows = get_le32(b + 28);
    if (underflows != underflows_seen)
    {
        st.underflows = underflows;
        underflows_pending += underflows - underflows_seen;
        underflows_seen = underflows;
        news = true;
    }
    if (news)
        moved.notify_all();
}

// The ICMP answer of the board's Linux to a datagram the PL did not take. The socket reports
// every ICMP message once.
void UdpTx::refused()
{
    if (refusals++ == 0)
        logmsg(IQNET_LOG_WARNING,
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
// Returns 1 if it may, 0 on timeout, or a IQNET_ERR_* error.
int UdpTx::wait_credit(const clk::time_point &deadline)
{
    std::unique_lock<std::mutex> status(status_mutex);
    for (;;)
    {
        if (stopping || ended)
            return IQNET_ERR_STREAM;

        const clk::time_point now = clk::now();
        if (in_flight() + payload <= window)
        {
            closed = false;
            return 1;
        }
        if (!closed)
        {
            closed = true;
            closed_since = now;
        }
        const clk::time_point stall_end = std::max(closed_since, last_move) + STALL;
        if (now >= stall_end)
        {
            closed_since = now;
            forced++;
            return 1;
        }
        if (!silence_reported && now - last_status > std::chrono::seconds(1))
        {
            silence_reported = true;
            status.unlock();
            logmsg(IQNET_LOG_WARNING,
                   "iqnet TX: no status datagrams from %s: is the link 1 Gbit/s, and does a "
                   "firewall block UDP to port %u?",
                   addr_str(ctrl.peer).c_str(), (unsigned)sock.port());
            status.lock();
            continue;
        }
        if (now >= deadline)
            return 0;
        moved.wait_until(status, std::min(deadline, stall_end));
    }
}

// Move the collected samples into the next datagram of the slab.
void UdpTx::pack_datagram(const bool eob)
{
    uint8_t *d = slab.data() + queued * (IQNET_TX_HDR_LEN + payload);
    const uint64_t offset = position;
    put_le32(d, IQNET_TX_MAGIC);
    put_le32(d + 4, seq);
    put_le64(d + 8, offset | (eob ? IQNET_TX_F_EOB : 0));
    const int16_t *const rails[MAX_CHANNELS] = {work[0].data(), work[1].data()};
    tx_pack(wire, rails, nch, d + IQNET_TX_HDR_LEN, samples);
    position = (offset + payload) & IQNET_TX_OFFSET_MASK;
    seq++;
    queued++;
    fill = 0;
    burst_open = !eob;
}

// Send the packed datagrams. Returns 0 or a IQNET_ERR_* error.
int UdpTx::flush()
{
    if (queued == 0)
        return 0;
    std::unique_lock<std::mutex> lock(job_mutex);
    job = JOB_POSTED;
    io.wake();
    job_done.wait(lock, [this] { return job == JOB_DONE; });
    job = JOB_NONE;
    queued = 0;
    return job_error;
}

// On the loop: somebody has called io.wake()
void UdpTx::on_wake()
{
    {
        std::lock_guard<std::mutex> lock(job_mutex);
        if (job != JOB_POSTED && job != JOB_ACTIVE)
            return;
        if (job == JOB_ACTIVE && !stopping)
            return;  // sent() goes on with it
        job = JOB_ACTIVE;
    }
    if (stopping)
    {
        // The system may still have a part of the slab. Nobody touches it before the socket is
        // closed.
        finish_job(IQNET_ERR_STREAM);
        return;
    }
    job_sent = 0;
    job_deadline = clk::now() + std::chrono::seconds(1);
    send_job();
}

void UdpTx::finish_job(const int result)
{
    {
        std::lock_guard<std::mutex> lock(job_mutex);
        job = JOB_DONE;
        job_error = result;
    }
    job_done.notify_one();
}

void UdpTx::send_job()
{
    const size_t stride = IQNET_TX_HDR_LEN + payload;
    while (job_sent < queued)
    {
        const size_t n = split ? queued - job_sent : 1;
        const int r = sock.send(slab.data() + job_sent * stride, n * stride);
        if (r == UdpSocket::QUEUED)
        {
            job_in_system = n;
            return;
        }
        if (!job_result(r, n))
            return;
    }
    finish_job(0);
}

void UdpTx::sent(const int result)
{
    {
        std::lock_guard<std::mutex> lock(job_mutex);
        if (job != JOB_ACTIVE)
            return;  // given up
    }
    if (job_result(result, job_in_system))
        send_job();
}

// Returns false if the job has ended.
bool UdpTx::job_result(const int result, const size_t datagrams)
{
    if (result == 0)
    {
        job_sent += datagrams;
        return true;
    }
    const bool may_retry = !stopping && clk::now() < job_deadline;
    if (result == UdpSocket::REFUSED)
    {
        refused();  // about an earlier datagram; this one was not sent
        if (may_retry)
            return true;
    }
    else if (result == UdpSocket::FULL)
    {
        // Rare: the window is smaller than the socket buffer. It may be the queue of the network
        // card, and nothing tells when that has room again. Windows would sleep far too long;
        // there the next send() is queued in the system.
        if (may_retry)
        {
#ifndef _WIN32
            std::this_thread::sleep_for(std::chrono::microseconds(100));
#endif
            return true;
        }
    }
    else if (split)
    {
        // the system or the interface cannot do it; single datagrams report the real errors
        logmsg(IQNET_LOG_DEBUG, "iqnet TX: sending datagrams one by one (%s)",
               UdpSocket::error_text(result));
        sock.split_sent(0);
        split = false;
        return true;
    }
    if (!stopping)
        logmsg(IQNET_LOG_ERROR, "iqnet TX: send: %s%s", UdpSocket::error_text(result),
               result == UdpSocket::TOO_LONG ? " (the payload exceeds the MTU)" : "");
    finish_job(IQNET_ERR_STREAM);
    return false;
}

int UdpTx::send(const void *const *buffs, const size_t num, const bool eob,
                const int64_t timeoutUs)
{
    std::lock_guard<std::mutex> writer(io_mutex);
    if (!started || stopping || ended)
        return IQNET_ERR_STREAM;

    const clk::time_point deadline = deadline_in(timeoutUs);
    const size_t elem = host_elem_size(format);
    size_t done = 0;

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
                    return done != 0 ? int(done) : r == 0 ? IQNET_ERR_TIMEOUT : r;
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

TxStats UdpTx::stats()
{
    std::lock_guard<std::mutex> status(status_mutex);
    TxStats s = st;
    s.sent = position;
    s.consumed = consumed;
    s.datagrams = payload != 0 ? s.sent / payload : 0;
    return s;
}

int UdpTx::wait_status(const int64_t timeoutUs)
{
    const clk::time_point deadline = deadline_in(timeoutUs);
    {
        std::lock_guard<std::mutex> reader(reader_mutex);
        std::unique_lock<std::mutex> status(status_mutex);
        for (;;)
        {
            if (underflows_pending != 0)
            {
                underflows_pending--;
                return IQNET_ERR_UNDERFLOW;
            }
            if (clk::now() >= deadline)
                return IQNET_ERR_TIMEOUT;
            if (!started || stopping || ended)
                break;
            moved.wait_until(status, deadline);
        }
    }
    // nothing to wait for: keep a status thread from spinning, but let start() proceed
    std::this_thread::sleep_until(std::min(deadline, clk::now() + std::chrono::milliseconds(100)));
    return IQNET_ERR_TIMEOUT;
}

}  // namespace iqnet
