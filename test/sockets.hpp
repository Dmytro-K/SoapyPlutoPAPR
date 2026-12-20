// SPDX-License-Identifier: MIT
// Sockets of the tests, on every system. Only addresses of this machine (127.x.x.x), which are
// numbers in the byte order of the host, as in the core. What cannot fail in a test that works
// throws std::runtime_error.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

typedef intptr_t Socket;  // SOCKET on Windows; neither it nor windows.h is needed here
constexpr Socket NO_SOCKET = -1;
constexpr uint32_t LOOPBACK = 0x7f000001;

Socket tcp_listen(const uint16_t port);    // 0 = any
Socket tcp_accept(const Socket listener);  // NO_SOCKET if there is nobody
Socket udp_socket(const uint32_t address = LOOPBACK, const uint16_t port = 0);
/**
 * A port nobody uses, for a test that needs a fixed one. Not from the range that the system gives
 * to others, and different in several copies of a test that run at once.
 */
uint16_t free_udp_port();
void close_socket(const Socket s);
uint16_t local_port(const Socket s);
void set_receive_buffer(const Socket s, const int bytes);

/** Wait until one of them has data or a connection, or the peer has hung up. */
std::vector<bool> wait_readable(const std::vector<Socket> &list, const unsigned timeout_us);

ptrdiff_t tcp_receive(const Socket s, void *data, const size_t size);  // 0 or less: the end
bool tcp_send(const Socket s, const void *data, const size_t len);
/** Takes what is there, never blocks. @return length of the datagram, below 0: nothing */
ptrdiff_t udp_receive(const Socket s, void *data, const size_t size);
bool udp_send(const Socket s, const uint16_t port, const void *data, const size_t len);

/**
 * Give the system several datagrams at once, every one of `stride` bytes, only the last may be
 * shorter. @return false if this system cannot do it, then nothing was sent
 */
bool udp_send_split(const Socket s, const uint16_t port, const void *data, const size_t len,
                    const size_t stride);

/** Sleep as exactly as the system can: Windows needs a special timer for less than 16 ms. */
void pause_us(const unsigned us);
