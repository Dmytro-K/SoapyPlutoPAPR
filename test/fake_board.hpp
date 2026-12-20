// SPDX-License-Identifier: MIT
// Software stand-in for the board on 127.0.0.1: the control protocol of iqnetd, an RX
// datagram generator and the TX receiver/player of the PL, written from the contract
// (docs/design.md of pluto-direct, sections 2-4 and 8) and not from the module's code.
#pragma once

#include "sockets.hpp"

#include <atomic>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

// ------------------------------------------------------------ reference wire encoding
enum RefWire
{
    REF_CS16,
    REF_CS12,
    REF_CS8
};

struct RefIq
{
    int i, q;
};

// encode frames of nch samples (chan[c][n]); n is a multiple of 8 for CS12
std::vector<uint8_t> ref_encode(RefWire wire, const std::vector<std::vector<RefIq>> &chan);

// one CS12 sync burst for nch channels
std::vector<uint8_t> ref_sync_burst(size_t nch, uint32_t counter);

// 16 bit samples (12 and 8 bit ones aligned to the high end) of whole wire units, A before B
std::vector<int16_t> ref_decode_tx(RefWire wire, size_t nch, const uint8_t *d, size_t len);

// ------------------------------------------------------------ board
enum RxPattern
{
    PATTERN_NONE,
    // 12 bit on wire CS16 and CS12: I = n % 4096 - 2048; 8 bit on CS8: I = n % 256 - 128.
    // Q = -1 - I. Channel B is A with I and Q swapped.
    PATTERN_SAW,
    // exp(j 2 pi n / 16), half of the full scale; channel B is A with I and Q swapped
    PATTERN_TONE
};

struct TxResult;

struct BoardOptions
{
    uint16_t port = 0;  // TCP, 0 = any
    // rate of the AD9361, samples per second; asked again and again while a stream runs
    std::function<double()> phy_rate;
    std::function<void(const std::string &)> on_command;  // every control line

    bool old_firmware = false;  // no CAPS, TXSTART, channels= or decim=
    bool tx = true;
    unsigned decim = 8, interp = 8, channels = 2;
    bool busy = false;  // START and TXSTART answer ERR busy
    int refuse = 0;     // so many first connections get ERR busy and are closed at once

    // RX: the whole stream, sent once; frames are cut by the payload of START
    std::function<std::vector<uint8_t>(RefWire, unsigned mask)> rx_stream;
    std::vector<std::vector<uint8_t>> rx_raw;  // instead of rx_stream: datagrams as they are
    std::vector<size_t> rx_drop;               // datagram numbers that never leave the board
    std::vector<size_t> rx_swap;               // datagram k is sent after k + 1

    // RX: instead of rx_stream, samples without end at phy_rate / decim. In CS12 the pattern goes
    // on behind a sync burst where it was before it; on the board 8 samples are missing there.
    RxPattern rx_pattern = PATTERN_NONE;
    uint64_t rx_samples = 0;                  // stop after so many, 0 = never
    uint64_t rx_gap_every = 0, rx_gap_n = 1;  // lose n datagrams after every so many
    bool rx_gso = false;  // hand them to the system in one piece, as a fast sender does

    // TX
    double tx_byte_rate = 0;  // DAC side, bytes per second; 0 = as fast as data comes. Without
                              // effect if there is a phy_rate
    uint32_t fifo_bytes = 262144;
    size_t max_payload = 8952;
    bool keep_data = true;                          // fill TxResult::data
    std::vector<size_t> tx_drop;                    // datagram numbers (seq) lost on the way
    size_t tx_drop_from = SIZE_MAX, tx_drop_n = 0;  // a run of them
    std::vector<size_t> tx_swap;                    // datagram k is seen after k + 1
    unsigned status_loss = 0;                       // of 100
    bool status_shuffle = false;                    // send old statuses again after newer ones
    bool status_stale = false;     // begin with a status of an earlier, long session
    double tx_idle_start = 0.008;  // play what is there after so many seconds without data
    // wire data in the order it is played, lost data as zeros
    std::function<void(RefWire, unsigned mask)> tx_begin;
    std::function<void(const uint8_t *, size_t)> tx_played;
    std::function<void(const TxResult &)> tx_end;
};

struct TxResult
{
    std::vector<uint8_t> data;       // played byte stream, gaps as zeros
    std::vector<uint64_t> eob_ends;  // end offset of every datagram with EOB
    std::vector<size_t> sizes;       // payload sizes seen (unique)
    uint64_t datagrams = 0, gaps = 0, late = 0, drops = 0, bad = 0, underflows = 0;
    uint64_t consumed = 0, received = 0;
    uint64_t max_in_flight = 0;  // largest end offset - consumed at arrival
};

class FakeBoard
{
public:
    explicit FakeBoard(const BoardOptions &options);
    ~FakeBoard();

    uint16_t port() const
    {
        return ctrl_port;
    }
    std::vector<std::string> commands();  // every control line received
    TxResult tx_result();
    bool tx_running() const
    {
        return tx_on;
    }
    bool rx_running() const
    {
        return rx_on;
    }
    uint64_t rx_sent() const  // bytes of rx_pattern since START
    {
        return rx_bytes;
    }
    void drop_connections();  // close every control connection
    // what a test in another process asks for with the control line "FAKE GAP <n>" etc.
    void lose_rx(const uint64_t datagrams)  // on the way: seq and offset jump
    {
        rx_lose += datagrams;
    }
    void skip_rx(const uint64_t payloads)  // in the board: only offset jumps
    {
        rx_skip += payloads;
    }
    std::atomic<bool> status_mute{false};  // the PL stops reporting (and playing)
    std::atomic<bool> silent{false};       // nobody reads the control connections any more

private:
    void serve();
    std::string handle(const std::string &line, Socket conn);
    void stop_rx();
    void stop_tx();
    void rx_run(uint16_t port, size_t payload, RefWire wire, unsigned mask);
    void rx_run_pattern(uint16_t port, size_t payload, RefWire wire, unsigned mask,
                        unsigned decim);
    std::string fake_command(const std::string &line);
    double tx_byte_rate() const;
    void tx_run();
    void tx_accept(const uint8_t *d, size_t len);
    void tx_play(double dt);

    const BoardOptions opt;
    Socket listener = NO_SOCKET;
    uint16_t ctrl_port = 0;
    std::thread server;
    std::atomic<bool> quit{false}, kick{false};
    std::mutex mutex;
    std::vector<std::string> log;

    std::atomic<bool> rx_on{false};
    std::thread rx_thread;
    Socket rx_owner = NO_SOCKET;
    std::atomic<uint64_t> rx_lose{0}, rx_skip{0}, rx_bytes{0};

    std::atomic<bool> tx_on{false};
    std::thread tx_thread;
    Socket tx_owner = NO_SOCKET, tx_socket = NO_SOCKET;
    uint16_t tx_host_port = 0;
    uint32_t tx_start_level = 0;
    double tx_sample_bytes = 0;    // of all channels, per sample of the AD9361
    std::vector<uint8_t> tx_fifo;  // for tx_played, from tx_fifo_pos on
    size_t tx_fifo_pos = 0;
    TxResult tx;
    bool tx_running_state = false, tx_eob = false;
    uint64_t tx_eob_end = 0;
    double tx_credit = 0, tx_idle = 0;
    std::deque<uint64_t> tx_desc;  // ends of the datagrams in the FIFO
};
