// SPDX-License-Identifier: MIT
#include "sockets.hpp"

#include <algorithm>
#include <chrono>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#ifdef _WIN32
#include <process.h>
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <fcntl.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>
#endif

#ifdef _WIN32
typedef SOCKET native_t;
typedef int length_t;
#define poll WSAPoll
#define getpid _getpid
#ifndef UDP_SEND_MSG_SIZE
#define UDP_SEND_MSG_SIZE 2
#endif
#ifndef CREATE_WAITABLE_TIMER_HIGH_RESOLUTION
#define CREATE_WAITABLE_TIMER_HIGH_RESOLUTION 2
#endif
#else
typedef int native_t;
typedef size_t length_t;
#define closesocket close
#ifndef UDP_SEGMENT
#define UDP_SEGMENT 103
#endif
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

static native_t native(const Socket s)
{
    return native_t(s);
}

[[noreturn]] static void fail(const std::string &what)
{
#ifdef _WIN32
    throw std::runtime_error("test socket: " + what + ": error " +
                             std::to_string(WSAGetLastError()));
#else
    throw std::runtime_error("test socket: " + what + ": " + strerror(errno));
#endif
}

static sockaddr_in to_sockaddr(const uint32_t address, const uint16_t port)
{
    sockaddr_in a;
    memset(&a, 0, sizeof(a));
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(address);
    a.sin_port = htons(port);
    return a;
}

static const sockaddr *generic(const sockaddr_in &a)
{
    return reinterpret_cast<const sockaddr *>(&a);
}

// programs that a test starts must not keep it open
static Socket keep_private(const native_t s)
{
#ifdef _WIN32
    SetHandleInformation(reinterpret_cast<HANDLE>(s), HANDLE_FLAG_INHERIT, 0);
#else
    fcntl(s, F_SETFD, FD_CLOEXEC);
#endif
    return Socket(s);
}

static Socket make_socket(const int type)
{
#ifdef _WIN32
    static const int started = [] {
        WSADATA data;
        return WSAStartup(MAKEWORD(2, 2), &data);
    }();
    if (started != 0)
        throw std::runtime_error("test socket: WSAStartup");
#endif
    const Socket s = keep_private(socket(AF_INET, type, 0));
    if (s == NO_SOCKET)
        fail("socket");
    return s;
}

static bool try_bind(const Socket s, const uint32_t address, const uint16_t port)
{
    const sockaddr_in a = to_sockaddr(address, port);
    return bind(native(s), generic(a), sizeof(a)) == 0;
}

static void bind_to(const Socket s, const uint32_t address, const uint16_t port)
{
    if (!try_bind(s, address, port))
        fail("bind to port " + std::to_string(port));
}

Socket tcp_listen(const uint16_t port)
{
    const Socket s = make_socket(SOCK_STREAM);
#ifndef _WIN32  // there it would let two programs share the port
    const int one = 1;
    setsockopt(native(s), SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#endif
    bind_to(s, LOOPBACK, port);
    if (listen(native(s), 4) != 0)
        fail("listen");
    return s;
}

Socket tcp_accept(const Socket listener)
{
    const native_t s = accept(native(listener), nullptr, nullptr);
    return Socket(s) == NO_SOCKET ? NO_SOCKET : keep_private(s);
}

Socket udp_socket(const uint32_t address, const uint16_t port)
{
    const Socket s = make_socket(SOCK_DGRAM);
    bind_to(s, address, port);
#ifdef _WIN32
    u_long on = 1;
    ioctlsocket(native(s), FIONBIO, &on);
    // without this a datagram to a closed port ends the next receive with an error
    BOOL off = FALSE;
    DWORD n = 0;
    WSAIoctl(native(s), _WSAIOW(IOC_VENDOR, 12) /* SIO_UDP_CONNRESET */, &off, sizeof(off),
             nullptr, 0, &n, nullptr, nullptr);
#endif
    return s;
}

uint16_t free_udp_port()
{
    constexpr unsigned FIRST = 20000, N = 10000;
    for (unsigned k = 0; k < N; k++)
    {
        const uint16_t port = uint16_t(FIRST + (unsigned(getpid()) * 7 + k) % N);
        const Socket s = make_socket(SOCK_DGRAM);
        const bool ok = try_bind(s, 0, port);
        close_socket(s);
        if (ok)
            return port;
    }
    fail("no free port");
}

void close_socket(const Socket s)
{
    if (s != NO_SOCKET)
        closesocket(native(s));
}

uint16_t local_port(const Socket s)
{
    sockaddr_in a;
    socklen_t len = sizeof(a);
    if (getsockname(native(s), reinterpret_cast<sockaddr *>(&a), &len) != 0)
        fail("getsockname");
    return ntohs(a.sin_port);
}

void set_receive_buffer(const Socket s, const int bytes)
{
    setsockopt(native(s), SOL_SOCKET, SO_RCVBUF, reinterpret_cast<const char *>(&bytes),
               sizeof(bytes));
}

std::vector<bool> wait_readable(const std::vector<Socket> &list, const unsigned timeout_us)
{
    std::vector<pollfd> fds(list.size());
    for (size_t k = 0; k < list.size(); k++)
    {
        fds[k].fd = native(list[k]);
        fds[k].events = POLLIN;
        fds[k].revents = 0;
    }
#ifdef __linux__
    const timespec ts = {time_t(timeout_us / 1000000), long(timeout_us % 1000000) * 1000};
    const int n = ppoll(fds.data(), fds.size(), &ts, nullptr);
#else
    // whole milliseconds only
    int n = poll(fds.data(), (unsigned)fds.size(), int(timeout_us / 1000));
    if (n == 0 && timeout_us < 1000)
    {
        pause_us(timeout_us);
        n = poll(fds.data(), (unsigned)fds.size(), 0);
    }
#endif
    std::vector<bool> ready(list.size(), false);
    for (size_t k = 0; k < list.size() && n > 0; k++)
        ready[k] = fds[k].revents != 0;
    return ready;
}

ptrdiff_t tcp_receive(const Socket s, void *data, const size_t size)
{
    return recv(native(s), static_cast<char *>(data), length_t(size), 0);
}

bool tcp_send(const Socket s, const void *data, const size_t len)
{
    return send(native(s), static_cast<const char *>(data), length_t(len), MSG_NOSIGNAL) ==
           ptrdiff_t(len);
}

ptrdiff_t udp_receive(const Socket s, void *data, const size_t size)
{
#ifdef _WIN32
    constexpr int FLAGS = 0;  // the socket never blocks
#else
    constexpr int FLAGS = MSG_DONTWAIT;
#endif
    return recv(native(s), static_cast<char *>(data), length_t(size), FLAGS);
}

bool udp_send(const Socket s, const uint16_t port, const void *data, const size_t len)
{
    const sockaddr_in a = to_sockaddr(LOOPBACK, port);
    return sendto(native(s), static_cast<const char *>(data), length_t(len), 0, generic(a),
                  sizeof(a)) == ptrdiff_t(len);
}

bool udp_send_split(const Socket s, const uint16_t port, const void *data, const size_t len,
                    const size_t stride)
{
#if defined(_WIN32)
    const DWORD segment = DWORD(stride), off = 0;
    constexpr int OPTION = UDP_SEND_MSG_SIZE;
#elif defined(__linux__)
    const int segment = int(stride), off = 0;
    constexpr int OPTION = UDP_SEGMENT;
#endif
#if defined(_WIN32) || defined(__linux__)
    if (setsockopt(native(s), IPPROTO_UDP, OPTION, reinterpret_cast<const char *>(&segment),
                   sizeof(segment)) != 0)
        return false;
    const bool ok = udp_send(s, port, data, len);
    setsockopt(native(s), IPPROTO_UDP, OPTION, reinterpret_cast<const char *>(&off), sizeof(off));
    return ok;
#else
    (void)s;
    (void)port;
    (void)data;
    (void)len;
    (void)stride;
    return false;
#endif
}

void pause_us(const unsigned us)
{
#ifdef _WIN32
    struct Timer
    {
        HANDLE handle = CreateWaitableTimerExW(
            nullptr, nullptr, CREATE_WAITABLE_TIMER_HIGH_RESOLUTION, TIMER_ALL_ACCESS);
        ~Timer()
        {
            if (handle != nullptr)
                CloseHandle(handle);
        }
    };
    static thread_local Timer timer;
    LARGE_INTEGER due;
    due.QuadPart = -10LL * std::max(us, 1u);  // relative, in 100 ns
    if (timer.handle != nullptr &&
        SetWaitableTimer(timer.handle, &due, 0, nullptr, nullptr, FALSE) != 0)
    {
        WaitForSingleObject(timer.handle, INFINITE);
        return;
    }
#endif
    std::this_thread::sleep_for(std::chrono::microseconds(us));
}
