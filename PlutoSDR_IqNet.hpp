// SPDX-License-Identifier: MIT
// Internal header of the UDP transports: configuration, the helpers shared by the receiver
// (PlutoSDR_IqNet.cpp) and the transmitter (PlutoSDR_IqNetTx.cpp), and the transmitter.
// Protocol: iqnet_proto.h. Nothing here depends on libiio.
#pragma once

#include "PlutoSDR_Convert.hpp"
#include "iqnet_proto.h"

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <netinet/in.h>
#include <string>
#include <vector>

// Data transports, device args tezuka_transport= and tezuka_tx_transport= (iio|udp).
// udp: IQ data goes through the board's iqnet service instead of an IIO buffer; AD9361
// control stays on libiio.
struct IqNetConfig
{
    bool enabled = false;       // RX over UDP (tezuka_transport=udp)
    bool tx_enabled = false;    // TX over UDP (tezuka_tx_transport=udp)
    std::string host;           // board IPv4 address or hostname (control + UDP peer)
    uint16_t udp_port = 30432;  // tezuka_udp_port: local UDP port the board sends RX data to
    uint16_t ctrl_port = IQNET_CTRL_PORT;  // tezuka_udp_ctrl_port: TCP control port
    size_t rcvbuf = 32 << 20;              // tezuka_udp_rcvbuf: requested SO_RCVBUF, bytes
    bool pl = false;            // tezuka_udp_path=pl: the board's PL streamer instead of iqnet.ko
    size_t payload = 0;         // tezuka_udp_payload: bytes per datagram, 0 = board default
    size_t tx_start_level = 0;  // tezuka_tx_start_level: bytes buffered before TX starts, 0 = half
    std::string start_options;  // " blocks=.. block_size=.. gso=.." appended to START
};

namespace iqnet
{

typedef std::chrono::steady_clock clk;

uint32_t get_le32(const uint8_t *p);
uint64_t get_le64(const uint8_t *p);
void put_le32(uint8_t *p, const uint32_t v);
void put_le64(uint8_t *p, const uint64_t v);

void set_cloexec(const int fd);
std::string addr_str(const in_addr &a);

// deadline of a SoapySDR call; a very long timeout ("forever") must not overflow the clock
clk::time_point deadline_in(const long timeoutUs);

// time left until the deadline for poll(): rounded up to 1 ms, 0 when it has passed
int ms_until(const clk::time_point &deadline);

const char *wire_mode(const WireFormat w);  // mode argument of START and TXSTART

/**
 * Datagram payload to ask for: the configured one (or the board default), rounded down to
 * whole wire units of this stream; `max` is the limit of the path.
 */
size_t stream_payload(const IqNetConfig &cfg, const WireFormat wire, const size_t nch,
                      const size_t max);

/**
 * Value of `key` in a "STATS key=value key=value ..." line. Tolerant: unknown keys, tokens
 * without '=' and non-numeric values are skipped.
 */
bool stats_value(const std::string &line, const char *key, unsigned long long &v);

// Control connection (TCP, ASCII lines)
class Ctrl
{
public:
    Ctrl() = default;
    ~Ctrl();
    Ctrl(const Ctrl &) = delete;
    Ctrl &operator=(const Ctrl &) = delete;

    bool open(const std::string &host, const uint16_t port, std::string &err);
    void close();
    bool send_all(const std::string &s);
    bool read_line(const int timeout_ms, std::string &line);
    // Handle a readable socket while no reply is expected: logs what the board says.
    // Returns false when the board closed the connection.
    bool service();

    int fd = -1;
    in_addr peer = {};  // address the connection was made to

private:
    bool pop_line(std::string &line);
    std::string in;  // received but not consumed yet
};

// Level-triggered flag that wakes a thread blocked in poll()
class Wake
{
public:
    Wake();
    ~Wake();
    Wake(const Wake &) = delete;
    Wake &operator=(const Wake &) = delete;

    void set();
    void clear();
    int fd() const
    {
        return fds[0];
    }

private:
    int fds[2];
};

// What the board can do (CAPS). Firmware that does not know the command has the defaults.
struct Caps
{
    bool pl = false;
    bool tx = false;
    unsigned decim = 1;
    unsigned interp = 1;
    unsigned channels = 1;
};

// false if the board cannot be asked now (unreachable, every connection slot in use);
// firmware without CAPS gives the defaults
bool query_caps(const IqNetConfig &cfg, Caps &caps, std::string &err);

/**
 * TX stream to the PL of the board. start(), stop(), send() and wait_status() may be called
 * from different threads at the same time.
 */
class UdpTx
{
public:
    /** @param chan_mask board channels, bit 0 is channel A. Buffers are in wire order. */
    UdpTx(const IqNetConfig &cfg, const plutosdrStreamFormat format, const WireFormat wire,
          const unsigned chan_mask);
    ~UdpTx();
    UdpTx(const UdpTx &) = delete;
    UdpTx &operator=(const UdpTx &) = delete;

    /** @return 0 or a SOAPY_SDR_* error */
    int start(const unsigned interp);

    /** @param drain let the board finish a burst closed with end-of-burst first */
    void stop(const bool drain);

    /** @return samples taken, or a SOAPY_SDR_* error if none was */
    int send(const void *const *buffs, const size_t num, const bool eob, const long timeoutUs);

    /** @return SOAPY_SDR_UNDERFLOW once per underflow, otherwise SOAPY_SDR_TIMEOUT */
    int wait_status(const long timeoutUs);

    bool is_started() const
    {
        return started;
    }

    size_t mtu() const;  // samples in one full transmission batch

private:
    int start_session(const unsigned interp);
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

    const IqNetConfig cfg;
    const plutosdrStreamFormat format;
    const WireFormat wire;
    const unsigned chan_mask;
    const size_t nch;

    std::mutex session_mutex;  // start/stop
    std::mutex io_mutex;       // the writer; everything down to `refused`
    std::mutex reader_mutex;   // the reader of readStreamStatus()
    std::atomic<bool> started{false};
    std::atomic<bool> stopping{false};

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
};

}  // namespace iqnet
