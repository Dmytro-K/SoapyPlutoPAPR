// SPDX-License-Identifier: MIT
// Network side shared by the receiver (rx.cpp) and the transmitter (tx.cpp): configuration, the
// control connection, capabilities of the board. Protocol: iqnet_proto.h.
#pragma once

#include "common.hpp"
#include "convert.hpp"
#include "iqnet_proto.h"

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <netinet/in.h>
#include <string>

namespace iqnet
{

struct NetConfig
{
    std::string host;                      // board IPv4 address or hostname
    uint16_t udp_port = 30432;             // local UDP port for RX data, 0 = any
    uint16_t ctrl_port = IQNET_CTRL_PORT;  // TCP control port
    size_t rcvbuf = 32 << 20;              // requested socket receive buffer, bytes
    bool pl = false;                       // the PL streamer of the board instead of iqnet.ko
    size_t payload = 0;                    // bytes per datagram, 0 = board default
    size_t tx_start_level = 0;             // bytes buffered before TX starts, 0 = half
    int connect_timeout_ms = 3000;         // for the control connection
    std::string start_options;             // " blocks=.. block_size=.. gso=.." for START
};

typedef std::chrono::steady_clock clk;

uint32_t get_le32(const uint8_t *p);
uint64_t get_le64(const uint8_t *p);
void put_le32(uint8_t *p, const uint32_t v);
void put_le64(uint8_t *p, const uint64_t v);

void set_cloexec(const int fd);
std::string addr_str(const in_addr &a);

// deadline of a SoapySDR call; a very long timeout ("forever") must not overflow the clock
clk::time_point deadline_in(const int64_t timeoutUs);

// time left until the deadline for poll(): rounded up to 1 ms, 0 when it has passed
int ms_until(const clk::time_point &deadline);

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
 * The most precise wire format that fits 1 Gbit/s at `rate` samples per second and channel,
 * with 1 % to spare. Warns and returns CS8 if none does. An unknown rate (0) gives CS16.
 */
WireFormat choose_wire(const NetConfig &cfg, const double rate, const size_t nch);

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

    bool open(const NetConfig &cfg, std::string &err);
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

std::string host_from_uri(const std::string &uri);  // "" if it is not a network URI

// What the board can do (CAPS). Firmware that does not know the command has the defaults.
struct Caps
{
    bool pl = false;
    bool tx = false;
    unsigned decim = 1;
    unsigned interp = 1;
    unsigned channels = 1;
};

// false if the board cannot be asked now (unreachable, every connection slot in use), after
// cfg.connect_timeout_ms at the latest; firmware without CAPS gives the defaults
bool query_caps(const NetConfig &cfg, Caps &caps, std::string &err);

}  // namespace iqnet
