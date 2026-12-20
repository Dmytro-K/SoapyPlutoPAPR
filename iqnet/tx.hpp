// SPDX-License-Identifier: MIT
#pragma once

#include "net.hpp"

#include <atomic>
#include <condition_variable>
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
class UdpTx final : private UdpSocket::Handler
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
    bool is_ended() const  // by the board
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
    bool have_credit();
    int wait_credit(const clk::time_point &deadline);
    void pack_datagram(const bool eob);
    int flush();
    uint64_t in_flight() const;

    // on the loop
    uint8_t *receive_buffer(size_t &size) override;
    void received(const size_t len, const uint32_t from, const bool cut) override;
    void refused() override;
    void sent(const int result) override;
    void on_wake();
    void send_job();
    bool job_result(const int result, const size_t datagrams);
    void finish_job(const int result);

    const NetConfig cfg;
    const HostFormat format;
    const WireFormat wire;
    const unsigned chan_mask;
    const size_t nch;

    std::mutex session_mutex;  // start/stop
    std::mutex io_mutex;       // the writer; everything down to `forced`
    std::mutex reader_mutex;   // the reader of wait_status()
    std::atomic<bool> started{false};
    std::atomic<bool> stopping{false};
    std::atomic<bool> ended{false};

    size_t payload = 0;                       // IQ bytes per datagram
    size_t samples = 0;                       // samples per channel in it
    std::vector<int16_t> work[MAX_CHANNELS];  // the datagram being filled
    size_t fill = 0;                          // samples in it
    std::vector<uint8_t> slab;                // packed datagrams, contiguous for UDP GSO
    size_t batch = 0;                         // datagrams in the slab
    size_t queued = 0;                        // of them packed but not sent
    uint64_t window = 0;                      // most bytes allowed in flight
    std::atomic<uint64_t> position{0};        // stream offset of the next datagram
    uint32_t seq = 0;
    bool burst_open = false;  // data was sent since the last end-of-burst
    bool closed = false;      // the window is closed since closed_since
    clk::time_point closed_since;
    bool silence_reported = false;
    uint64_t forced = 0;  // datagrams sent although the window was closed

    // The writer gives the slab to the I/O thread and waits until it has left
    enum JobState
    {
        JOB_NONE,
        JOB_POSTED,
        JOB_ACTIVE,
        JOB_DONE
    };
    std::mutex job_mutex;  // guards the next two
    std::condition_variable job_done;
    JobState job = JOB_NONE;
    int job_error = 0;
    size_t job_sent = 0;       // of the loop: datagrams of the job that have left
    size_t job_in_system = 0;  // the send that Handler::sent() will report
    clk::time_point job_deadline;
    bool split = false;  // the system cuts a long send into datagrams
    std::atomic<uint64_t> refusals{0};

    std::mutex status_mutex;        // guards what the status datagrams update, below
    std::condition_variable moved;  // and tells of `stopping` and `ended`
    bool have_status = false;
    uint32_t status_seq = 0;
    uint64_t consumed = 0;
    clk::time_point last_status, last_move;
    uint32_t underflows_seen = 0;
    uint64_t underflows_pending = 0;
    TxStats st;
    uint8_t status_buffer[2 * IQNET_STATUS_LEN];

    std::unique_ptr<FineTimer> fine_timer;
    IoLoop io;  // the last members: the loop ends before what it uses
    Ctrl ctrl{io};
    UdpSocket sock{io, *this};
};

}  // namespace iqnet
