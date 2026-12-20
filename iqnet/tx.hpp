// SPDX-License-Identifier: MIT
#pragma once

#include "net.hpp"

#include <atomic>
#include <vector>

namespace iqnet
{

struct TxStats
{
    uint64_t datagrams = 0, sent = 0, consumed = 0;
    uint64_t underflows = 0, gaps = 0, late = 0, drops = 0, bad = 0;
};

/**
 * TX stream to the PL of the board. start(), stop(), send() and wait_status() may be called
 * from different threads at the same time.
 */
class UdpTx
{
public:
    /** @param chan_mask board channels, bit 0 is channel A. Buffers are in wire order. */
    UdpTx(const NetConfig &cfg, const HostFormat format, const WireFormat wire,
          const unsigned chan_mask);
    ~UdpTx();
    UdpTx(const UdpTx &) = delete;
    UdpTx &operator=(const UdpTx &) = delete;

    /** Throws Error. */
    void start(const unsigned interp);

    /** @param drain let the board finish a burst closed with end-of-burst first */
    void stop(const bool drain);

    /** @return samples taken, or a IQNET_ERR_* error if none was */
    int send(const void *const *buffs, const size_t num, const bool eob, const int64_t timeoutUs);

    /** @return IQNET_ERR_UNDERFLOW once per underflow, otherwise IQNET_ERR_TIMEOUT */
    int wait_status(const int64_t timeoutUs);

    bool is_started() const
    {
        return started;
    }
    bool is_ended() const  // send() has found the stream ended by the board
    {
        return ended;
    }
    WireFormat wire_format() const
    {
        return wire;
    }

    TxStats stats();  // as far as the board has reported

    size_t mtu() const;  // samples in one full transmission batch

private:
    void start_session(const unsigned interp);
    void end_session();
    void drain_burst();
    void poll_status();
    void note_refused();
    bool have_credit();
    int wait_credit(const clk::time_point &deadline);
    void pack_datagram(const bool eob);
    int flush();
    ssize_t transmit(const size_t first);
    uint64_t in_flight() const;

    const NetConfig cfg;
    const HostFormat format;
    const WireFormat wire;
    const unsigned chan_mask;
    const size_t nch;

    std::mutex session_mutex;  // start/stop
    std::mutex io_mutex;       // the writer; everything down to `refused`
    std::mutex reader_mutex;   // the reader of wait_status()
    std::atomic<bool> started{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> ended{false};

    Ctrl ctrl;
    Wake wake;
    int udp_fd = -1;

    size_t payload = 0;                       // IQ bytes per datagram
    size_t samples = 0;                       // samples per channel in it
    std::vector<int16_t> work[MAX_CHANNELS];  // the datagram being filled
    size_t fill = 0;                          // samples in it
    std::vector<uint8_t> slab;                // packed datagrams, contiguous for UDP GSO
    size_t batch = 0;                         // datagrams in the slab
    size_t queued = 0;                        // of them packed but not sent
    bool gso = true;
    uint64_t window = 0;            // most bytes allowed in flight
    std::atomic<uint64_t> sent{0};  // stream offset of the next datagram
    uint32_t seq = 0;
    bool burst_open = false;  // data was sent since the last end-of-burst
    bool closed = false;      // the window is closed since closed_since
    clk::time_point closed_since;
    bool silence_reported = false;
    uint64_t forced = 0;  // datagrams sent although the window was closed
    std::atomic<uint64_t> refused{0};

    std::mutex status_mutex;  // guards what poll_status() updates, below
    bool have_status = false;
    uint32_t status_seq = 0;
    uint64_t consumed = 0;
    clk::time_point last_status, last_move;
    uint32_t underflows_seen = 0;
    uint64_t underflows_pending = 0;
    TxStats st;
};

}  // namespace iqnet
