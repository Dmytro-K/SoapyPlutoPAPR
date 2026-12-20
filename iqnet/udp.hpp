// SPDX-License-Identifier: MIT
// A UDP socket (IPv4) on an IoLoop, with what libuv has no functions for: several datagrams of
// equal length in one call of the system, in both directions.
#pragma once

#include "loop.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>

namespace iqnet
{

// IPv4 addresses are numbers in the byte order of the host: 127.0.0.1 is 0x7f000001
std::string addr_str(const uint32_t address);

class UdpSocket
{
public:
    // the largest receive, and the room for every one: less would cut joined datagrams
    static constexpr size_t RECV_MAX = 65536;

    // Called by the thread that owns the loop
    class Handler
    {
    public:
        virtual uint8_t *receive_buffer(size_t &size) = 0;  // room for the next receive
        /**
         * @param len of one datagram, or of several joined ones: all of the same length, only
         *            the last may be shorter. Every datagram has its own header.
         * @param cut the datagram was longer than the buffer
         */
        virtual void received(const size_t len, const uint32_t from, const bool cut) = 0;
        /** The peer has no socket on the port (ICMP). Not reported on Windows. */
        virtual void refused()
        {
        }
        /** @param result of a send() that has returned QUEUED: 0 or an error */
        virtual void sent(const int result)
        {
            (void)result;
        }

    protected:
        ~Handler() = default;
    };

    UdpSocket(IoLoop &io, Handler &handler);
    ~UdpSocket();
    UdpSocket(const UdpSocket &) = delete;
    UdpSocket &operator=(const UdpSocket &) = delete;

    // open, bind and connect throw Error
    void open();
    void close();  // a queued send ends with an error before the return
    bool is_open() const;
    void bind(const uint32_t address, const uint16_t port);  // 0 = any
    void connect(const uint32_t address, const uint16_t port);
    uint16_t port() const;  // the local one, after bind(); any thread
    size_t mtu() const;     // of the path to the peer, 0 = unknown

    size_t set_receive_buffer(const size_t bytes);  // returns what the system has given
    void set_send_buffer(const size_t bytes);
    void forbid_fragments();

    /**
     * Let the system join received datagrams (Linux: UDP_GRO, Windows: URO). A receiver must
     * know the length of the datagrams to split them.
     */
    bool join_received(const bool on);
    /**
     * Let the system cut every longer send into datagrams of this length (Linux: UDP_SEGMENT,
     * Windows: USO). 0 = off. The environment variable IQNET_UDP_OFFLOAD=0 forbids this and
     * join_received(), in case a network driver does it wrong.
     */
    bool split_sent(const size_t bytes);

    void start_receiving();
    void stop_receiving();

    /** Windows: an outgoing datagram makes the firewall let answers from that port in. */
    void open_firewall(const uint32_t address, const uint16_t port);

    // results of send(), other negative numbers are errors of libuv
    static const int QUEUED;    // the data is sent later and has to stay: Handler::sent()
    static const int FULL;      // not sent, no room in the system. Try again soon
    static const int REFUSED;   // not sent: an earlier datagram was refused. Try again
    static const int TOO_LONG;  // a datagram exceeds the MTU

    int send(const uint8_t *data, const size_t len);  // to the peer; never blocks
    static const char *error_text(const int result);

private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};

}  // namespace iqnet
