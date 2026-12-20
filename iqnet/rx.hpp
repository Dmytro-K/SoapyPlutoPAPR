// SPDX-License-Identifier: MIT
#pragma once

#include "cs12.hpp"
#include "net.hpp"

#include <atomic>
#include <memory>

namespace iqnet
{

struct RxStats
{
    uint64_t datagrams = 0, bytes = 0;
    uint64_t gaps = 0, lost_datagrams = 0, lost_bytes = 0;
    uint64_t board_gaps = 0, board_lost_bytes = 0;
    uint64_t late = 0, bad = 0, foreign = 0, restarts = 0;
    uint64_t last_gap = 0;  // samples per channel missing before the last reported overflow
};

/**
 * RX stream of the board over UDP. An I/O thread takes the datagrams from the system while the
 * stream runs, so a caller that comes late loses nothing until NetConfig::rcvbuf bytes wait.
 * start(), stop(), recv() and stats() may be called from different threads at the same time.
 */
class UdpRx
{
public:
    /** Opens the UDP socket. @param chan_mask board channels; buffers are in wire order. */
    UdpRx(const NetConfig &cfg, const HostFormat format, const WireFormat wire,
          const unsigned chan_mask);
    ~UdpRx();
    UdpRx(const UdpRx &) = delete;
    UdpRx &operator=(const UdpRx &) = delete;

    /** Throws Error. @param decim decimation in the PL */
    void start(const unsigned decim);
    void stop();
    void close();  // stop and free the port, for good

    /**
     * Waits until `least` samples are there (0 counts as 1), then takes what has arrived, up to
     * num. Stops early at lost data, at the end of the stream and at the timeout.
     * @return samples, or IQNET_ERR_TIMEOUT, IQNET_ERR_OVERFLOW, IQNET_ERR_STREAM
     */
    int recv(void *const *buffs, const size_t num, const size_t least, const int64_t timeoutUs);

    bool is_started() const
    {
        return active;
    }
    bool is_ended() const  // recv() has found the stream ended by the board
    {
        return ended;
    }
    WireFormat wire_format() const
    {
        return wire;
    }
    size_t mtu() const;  // samples in one full receive batch
    RxStats stats() const;

private:
    struct Net;  // I/O thread, sockets and buffers
    int fill(const size_t wanted, const clk::time_point &deadline);
    void accept(const uint8_t *d, const size_t len);
    void start_locked(const unsigned decim);
    void stop_locked();
    void stop_and_wait(const bool and_close);
    int report_gap(const uint64_t samples);
    size_t want_payload() const;
    uint64_t bytes_to_samples(const uint64_t bytes) const;

    const NetConfig cfg;
    const HostFormat format;
    const WireFormat wire;
    const unsigned chan_mask;
    const size_t nch;

    std::mutex control_mutex;  // start/stop/close; taken before io_mutex
    std::mutex io_mutex;       // recv and everything it uses
    std::atomic<bool> interrupted{false};
    std::atomic<bool> active{false};
    std::atomic<bool> ended{false};
    std::atomic<size_t> payload_len{0};

    std::unique_ptr<Net> net;
    Cs12Decoder cs12;

    mutable std::mutex stats_mutex;  // published, never held during I/O
    RxStats published;
};

}  // namespace iqnet
