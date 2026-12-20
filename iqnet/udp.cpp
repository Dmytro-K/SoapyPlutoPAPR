// SPDX-License-Identifier: MIT
#include "udp.hpp"

#include "common.hpp"

#include <algorithm>
#include <climits>
#include <cstring>
#include <uv.h>
#ifdef _WIN32
#include <mswsock.h>
#else
#include <netinet/in.h>
#include <sys/socket.h>
#endif

// missing in the headers of older systems and of mingw-w64
#if defined(__linux__)
#ifndef UDP_SEGMENT
#define UDP_SEGMENT 103
#endif
#ifndef UDP_GRO
#define UDP_GRO 104
#endif
#elif defined(_WIN32)
#ifndef UDP_SEND_MSG_SIZE
#define UDP_SEND_MSG_SIZE 2
#endif
#ifndef UDP_RECV_MAX_COALESCED_SIZE
#define UDP_RECV_MAX_COALESCED_SIZE 3
#endif
#ifndef IP_MTU
#define IP_MTU 73
#endif
#ifndef SIO_UDP_CONNRESET
#define SIO_UDP_CONNRESET _WSAIOW(IOC_VENDOR, 12)
#endif
#endif

namespace iqnet
{

constexpr size_t UdpSocket::RECV_MAX;
const int UdpSocket::QUEUED = 1;
const int UdpSocket::FULL = UV_EAGAIN;
const int UdpSocket::REFUSED = UV_ECONNREFUSED;
const int UdpSocket::TOO_LONG = UV_EMSGSIZE;

namespace
{

struct sockaddr_in to_sockaddr(const uint32_t address, const uint16_t port)
{
    struct sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(address);
    a.sin_port = htons(port);
    return a;
}

const struct sockaddr *generic(const struct sockaddr_in &a)
{
    return reinterpret_cast<const struct sockaddr *>(&a);
}

[[noreturn]] void fail(const std::string &what, const int r, const int code = IQNET_ERR_STREAM)
{
    throw Error(code, "iqnet: " + what + ": " + uv_strerror(r));
}

int send_result(const int r)
{
    return r == UV_ENOBUFS      ? UdpSocket::FULL
           : r == UV_ECONNRESET ? UdpSocket::REFUSED  // the same on Windows
                                : std::min(r, 0);
}

bool offload_allowed()
{
    return environment("IQNET_UDP_OFFLOAD") != "0";
}

}  // namespace

std::string addr_str(const uint32_t address)
{
    return std::to_string(address >> 24) + "." + std::to_string(address >> 16 & 255) + "." +
           std::to_string(address >> 8 & 255) + "." + std::to_string(address & 255);
}

struct UdpSocket::Impl
{
    Impl(IoLoop &i, Handler &h) : io(i), handler(h)
    {
    }

    IoLoop &io;
    Handler &handler;
    uv_udp_t udp;
    uv_timer_t retry;
    uv_udp_send_t request;
    bool opened = false;
    bool receiving = false;
    unsigned errors = 0;  // since the last datagram
    uint16_t port = 0;

    uv_handle_t *handle()
    {
        return reinterpret_cast<uv_handle_t *>(&udp);
    }
    bool set_option(const int level, const int name, const int value)
    {
        uv_os_fd_t fd;
        if (uv_fileno(handle(), &fd) != 0)
            return false;
#ifdef _WIN32
        const DWORD v = DWORD(value);
        return setsockopt(reinterpret_cast<SOCKET>(fd), level, name,
                          reinterpret_cast<const char *>(&v), sizeof(v)) == 0;
#else
        return setsockopt(fd, level, name, &value, sizeof(value)) == 0;
#endif
    }

    int receive()
    {
        return uv_udp_recv_start(
            &udp,
            [](uv_handle_t *h, size_t, uv_buf_t *b) {
                size_t size = 0;
                uint8_t *const p = static_cast<Impl *>(h->data)->handler.receive_buffer(size);
                *b = uv_buf_init(reinterpret_cast<char *>(p), unsigned(size));
            },
            [](uv_udp_t *h, ssize_t n, const uv_buf_t *, const struct sockaddr *from,
               unsigned flags) { static_cast<Impl *>(h->data)->on_receive(n, from, flags); });
    }

    void on_receive(const ssize_t n, const struct sockaddr *from, const unsigned flags)
    {
        if (from != nullptr)
        {
            errors = 0;
            const struct sockaddr_in *const a = reinterpret_cast<const struct sockaddr_in *>(from);
            handler.received(size_t(n), ntohl(a->sin_addr.s_addr), (flags & UV_UDP_PARTIAL) != 0);
            return;
        }
        if (n >= 0)  // nothing more; on Windows also instead of an ICMP error
            return;
        if (n == UV_ECONNREFUSED)
            handler.refused();
        else if (errors++ == 0)
            logmsg(IQNET_LOG_WARNING, "iqnet: UDP receive: %s", uv_strerror(int(n)));
#ifdef _WIN32
        // libuv has stopped reading. Not here: if starting again fails at once, libuv would put
        // the same request into its queue twice. The error may stay, so do not turn in circles.
        constexpr int RETRY_MS = 10;
        if (receiving)
            uv_timer_start(
                &retry, [](uv_timer_t *t) { static_cast<Impl *>(t->data)->receive(); },
                errors <= 1 ? 0 : RETRY_MS, 0);
#endif
    }
};

UdpSocket::UdpSocket(IoLoop &io, Handler &handler) : impl(new Impl(io, handler))
{
    uv_timer_init(io.uv(), &impl->retry);
    impl->retry.data = impl.get();
}

UdpSocket::~UdpSocket()
{
    close();
    impl->io.close(reinterpret_cast<uv_handle_t *>(&impl->retry));
}

void UdpSocket::open()
{
    close();
    Impl &m = *impl;
    const int r = uv_udp_init_ex(m.io.uv(), &m.udp, AF_INET);
    if (r != 0)
        fail("UDP socket", r);
    m.udp.data = &m;
    m.opened = true;
    m.errors = 0;
#ifdef _WIN32
    // an ICMP answer to a datagram that was sent must not count as an error of receiving
    uv_os_fd_t fd;
    BOOL off = FALSE;
    DWORD n = 0;
    if (uv_fileno(m.handle(), &fd) == 0)
        WSAIoctl(reinterpret_cast<SOCKET>(fd), SIO_UDP_CONNRESET, &off, sizeof(off), nullptr, 0,
                 &n, nullptr, nullptr);
#endif
}

void UdpSocket::close()
{
    if (!impl->opened)
        return;
    stop_receiving();
    impl->io.close(impl->handle());
    impl->opened = false;
}

bool UdpSocket::is_open() const
{
    return impl->opened;
}

void UdpSocket::bind(const uint32_t address, const uint16_t port)
{
    const struct sockaddr_in a = to_sockaddr(address, port);
    const int r = uv_udp_bind(&impl->udp, generic(a), 0);
    const std::string what = "cannot bind UDP port " + std::to_string(port);
    if (r == UV_EADDRINUSE)
        fail(what, r, IQNET_ERR_BUSY);
    if (r != 0)
        fail(what, r);
    struct sockaddr_in got;
    int len = sizeof(got);
    if (uv_udp_getsockname(&impl->udp, reinterpret_cast<struct sockaddr *>(&got), &len) == 0)
        impl->port = ntohs(got.sin_port);
}

void UdpSocket::connect(const uint32_t address, const uint16_t port)
{
    const struct sockaddr_in a = to_sockaddr(address, port);
    const int r = uv_udp_connect(&impl->udp, generic(a));
    if (r != 0)
        fail("UDP connect", r);
}

uint16_t UdpSocket::port() const
{
    return impl->port;
}

size_t UdpSocket::mtu() const
{
#ifdef IP_MTU
    uv_os_fd_t fd;
    if (uv_fileno(impl->handle(), &fd) != 0)
        return 0;
#ifdef _WIN32
    DWORD v = 0;
    int len = sizeof(v);
    if (getsockopt(reinterpret_cast<SOCKET>(fd), IPPROTO_IP, IP_MTU, reinterpret_cast<char *>(&v),
                   &len) == 0)
        return v;
#else
    int v = 0;
    socklen_t len = sizeof(v);
    if (getsockopt(fd, IPPROTO_IP, IP_MTU, &v, &len) == 0 && v > 0)
        return size_t(v);
#endif
#endif
    return 0;
}

size_t UdpSocket::set_receive_buffer(const size_t bytes)
{
    const int want = int(std::min<size_t>(bytes, INT_MAX / 2));
#ifdef SO_RCVBUFFORCE
    // ignores net.core.rmem_max but needs CAP_NET_ADMIN
    if (!impl->set_option(SOL_SOCKET, SO_RCVBUFFORCE, want))
#endif
    {
        // Linux takes the largest allowed size, others refuse what is too much
        int v = want;
        while (uv_recv_buffer_size(impl->handle(), &v) != 0 && v > 65536)
            v /= 2;
    }
    int got = 0;
    uv_recv_buffer_size(impl->handle(), &got);
#ifdef __linux__
    got /= 2;  // Linux reports twice the requested size (bookkeeping overhead)
#endif
    return size_t(got);
}

void UdpSocket::set_send_buffer(const size_t bytes)
{
    int v = int(std::min<size_t>(bytes, INT_MAX / 2));
    uv_send_buffer_size(impl->handle(), &v);
}

void UdpSocket::forbid_fragments()
{
#if defined(__linux__)
    impl->set_option(IPPROTO_IP, IP_MTU_DISCOVER, IP_PMTUDISC_DO);
#elif defined(_WIN32)
    impl->set_option(IPPROTO_IP, IP_DONTFRAGMENT, 1);
#elif defined(IP_DONTFRAG)
    impl->set_option(IPPROTO_IP, IP_DONTFRAG, 1);
#endif
}

bool UdpSocket::join_received(const bool on)
{
    if (on && !offload_allowed())
        return false;
#if defined(__linux__)
    return impl->set_option(IPPROTO_UDP, UDP_GRO, on ? 1 : 0);
#elif defined(_WIN32)
    return impl->set_option(IPPROTO_UDP, UDP_RECV_MAX_COALESCED_SIZE, on ? 65535 : 0);
#else
    return false;
#endif
}

bool UdpSocket::split_sent(const size_t bytes)
{
    if (bytes != 0 && !offload_allowed())
        return false;
#if defined(__linux__)
    return impl->set_option(IPPROTO_UDP, UDP_SEGMENT, int(bytes));
#elif defined(_WIN32)
    return impl->set_option(IPPROTO_UDP, UDP_SEND_MSG_SIZE, int(bytes));
#else
    return false;
#endif
}

void UdpSocket::start_receiving()
{
    impl->receiving = true;
    impl->receive();
}

void UdpSocket::stop_receiving()
{
    impl->receiving = false;
    uv_udp_recv_stop(&impl->udp);
    uv_timer_stop(&impl->retry);
}

void UdpSocket::open_firewall(const uint32_t address, const uint16_t port)
{
#ifdef _WIN32
    const struct sockaddr_in a = to_sockaddr(address, port);
    char nothing = 0;
    const uv_buf_t b = uv_buf_init(&nothing, 1);
    uv_udp_try_send(&impl->udp, &b, 1, generic(a));
#else
    (void)address;
    (void)port;
#endif
}

int UdpSocket::send(const uint8_t *data, const size_t len)
{
    Impl &m = *impl;
    const uv_buf_t b =
        uv_buf_init(const_cast<char *>(reinterpret_cast<const char *>(data)), unsigned(len));
    const int r = send_result(uv_udp_try_send(&m.udp, &b, 1, nullptr));
#ifdef _WIN32
    // Sleeping takes up to 16 ms there. A queued send has no such delay, and the system reports
    // its end. Elsewhere libuv cannot tell a full socket from a full network card, for which
    // there is no event.
    if (r == FULL)
    {
        m.request.data = &m;
        const int q =
            uv_udp_send(&m.request, &m.udp, &b, 1, nullptr, [](uv_udp_send_t *req, int status) {
                static_cast<Impl *>(req->data)->handler.sent(send_result(status));
            });
        return q == 0 ? QUEUED : send_result(q);
    }
#endif
    return r;
}

const char *UdpSocket::error_text(const int result)
{
    return uv_strerror(result);
}

}  // namespace iqnet
