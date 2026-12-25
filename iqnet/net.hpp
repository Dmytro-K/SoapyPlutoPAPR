// SPDX-License-Identifier: MIT
// Network side shared by the receiver (rx.cpp) and the transmitter (tx.cpp): configuration, the
// control connection, capabilities of the board. Protocol: iqnet_proto.h.
#pragma once

#include "common.hpp"
#include "convert.hpp"
#include "iqnet_proto.h"
#include "loop.hpp"
#include "udp.hpp"

#include <cstddef>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

namespace iqnet
{

struct NetConfig
{
    std::string host;                      // board IPv4 address or hostname
    uint16_t udp_port = 30432;             // local UDP port for RX data, 0 = any
    uint16_t ctrl_port = IQNET_CTRL_PORT;  // TCP control port
    size_t rcvbuf = 32 << 20;              // bytes: socket receive buffer and ring of RX
    bool pl = false;                       // the PL streamer of the board instead of iqnet.ko
    size_t payload = 0;                    // bytes per datagram, 0 = board default
    size_t tx_start_level = 0;             // bytes buffered before TX starts, 0 = half
    int connect_timeout_ms = 3000;         // for the control connection
    std::string start_options;             // " blocks=.. block_size=.. gso=.." for START
};

uint32_t get_le32(const uint8_t *p);
uint64_t get_le64(const uint8_t *p);
void put_le32(uint8_t *p, const uint32_t v);
void put_le64(uint8_t *p, const uint64_t v);

// deadline of a SoapySDR call; a very long timeout ("forever") must not overflow the clock
clk::time_point deadline_in(const int64_t timeoutUs);

unsigned mask_channels(const unsigned mask);

// IQNET_ERR_* for an "ERR ..." reply
int refusal_code(const std::string &reply);

const char *wire_mode(const WireFormat w);  // mode argument of START and TXSTART

/**
 * Datagram payload to ask for: the configured one (or the board default), rounded down to
 * whole wire units of this stream; `max` is the limit of the path.
 */
size_t stream_payload(const NetConfig &cfg, const WireFormat wire, const size_t nch,
                      const size_t max);

/**
 * The first of CS16, CS12 and CS8 that fits 1 Gbit/s at `rate` samples per second and channel,
 * with 1 % to spare. If none does: AD6 if it fits and the board has it, otherwise it warns and
 * returns CS8. An unknown rate (0) gives CS16.
 */
WireFormat choose_wire(const NetConfig &cfg, const double rate, const size_t nch,
                       const bool adlns);

/**
 * Value of `key` in a "STATS key=value key=value ..." line. Tolerant: unknown keys, tokens
 * without '=' and non-numeric values are skipped.
 */
bool stats_value(const std::string &line, const char *key, unsigned long long &v);

// Control connection (TCP, ASCII lines). Everything is called by the owner of the loop.
class Ctrl
{
public:
    explicit Ctrl(IoLoop &io);
    ~Ctrl();
    Ctrl(const Ctrl &) = delete;
    Ctrl &operator=(const Ctrl &) = delete;

    bool open(const NetConfig &cfg, std::string &err);
    void close();
    bool is_open() const;  // and the board has not closed it
    bool send_all(const std::string &s);
    bool read_line(const int timeout_ms, std::string &line);

    /**
     * While the I/O thread runs no reply is expected: log what the board says, and call
     * `hung_up` when it closes the connection. nullptr ends this.
     */
    void monitor(const std::function<void()> &hung_up);

    uint32_t local_address() const;
    uint32_t peer = 0;  // address the connection was made to; stays after close()

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

std::string host_from_uri(const std::string &uri);  // "" if it is not a network URI

/**
 * The URI with the IPv4 address instead of the name, or as it is if there is nothing to look up.
 * libiio asks for IPv6 too, and for a board that has none mDNS answers only after 5 seconds.
 */
std::string ipv4_uri(const std::string &uri);

// What the board can do (CAPS). Firmware that does not know the command has the defaults.
struct Caps
{
    bool pl = false;
    bool tx = false;
    unsigned decim = 1;
    unsigned interp = 1;
    unsigned channels = 1;
    bool adlns = false;  // AD8 and AD6
};

// false if the board cannot be asked now (unreachable, every connection slot in use), after
// cfg.connect_timeout_ms at the latest; firmware without CAPS gives the defaults
bool query_caps(const NetConfig &cfg, Caps &caps, std::string &err);

}  // namespace iqnet
