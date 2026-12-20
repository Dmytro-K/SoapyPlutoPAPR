// SPDX-License-Identifier: MIT
#include "net.hpp"

#include <algorithm>
#include <arpa/inet.h>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

namespace iqnet
{

uint32_t get_le32(const uint8_t *p)
{
    return uint32_t(p[0]) | uint32_t(p[1]) << 8 | uint32_t(p[2]) << 16 | uint32_t(p[3]) << 24;
}

uint64_t get_le64(const uint8_t *p)
{
    return uint64_t(get_le32(p)) | uint64_t(get_le32(p + 4)) << 32;
}

void put_le32(uint8_t *p, const uint32_t v)
{
    p[0] = uint8_t(v);
    p[1] = uint8_t(v >> 8);
    p[2] = uint8_t(v >> 16);
    p[3] = uint8_t(v >> 24);
}

void put_le64(uint8_t *p, const uint64_t v)
{
    put_le32(p, uint32_t(v));
    put_le32(p + 4, uint32_t(v >> 32));
}

void set_cloexec(const int fd)
{
    const int fl = fcntl(fd, F_GETFD);
    if (fl >= 0)
        fcntl(fd, F_SETFD, fl | FD_CLOEXEC);
}

std::string addr_str(const in_addr &a)
{
    char s[INET_ADDRSTRLEN] = "?";
    inet_ntop(AF_INET, &a, s, sizeof(s));
    return s;
}

clk::time_point deadline_in(const int64_t timeoutUs)
{
    const long long max = 365LL * 24 * 3600 * 1000000;
    const long long us = std::min<long long>(std::max<long long>(timeoutUs, 0), max);
    return clk::now() + std::chrono::microseconds(us);
}

int ms_until(const clk::time_point &deadline)
{
    const long long us =
        std::chrono::duration_cast<std::chrono::microseconds>(deadline - clk::now()).count();
    return us <= 0 ? 0 : int(std::min<long long>((us + 999) / 1000, INT_MAX));
}

unsigned mask_channels(const unsigned mask)
{
    return (mask & 1) + (mask >> 1 & 1);
}

int refusal_code(const std::string &reply)
{
    return reply.compare(0, 8, "ERR busy") == 0 ? IQNET_ERR_BUSY : IQNET_ERR_BOARD;
}

const char *wire_mode(const WireFormat w)
{
    return w == WIRE_CS12 ? "cs12" : w == WIRE_CS8 ? "cs8" : "cs16";
}

size_t stream_payload(const NetConfig &cfg, const WireFormat wire, const size_t nch,
                      const size_t max)
{
    // the protocol wants a multiple of 24 in every mode; only two-channel CS12 needs more
    const size_t unit = wire == WIRE_CS12 ? nch * CS12_BURST : size_t(IQNET_BURST);
    const size_t want = cfg.payload != 0 ? cfg.payload : size_t(IQNET_DEFAULT_PAYLOAD);
    return std::max(std::min(want, max) / unit * unit, unit);
}

WireFormat choose_wire(const NetConfig &cfg, const double rate, const size_t nch)
{
    // preamble, Ethernet header, FCS and gap; IP and UDP; the header of the datagram
    constexpr double OVERHEAD = 38 + 28 + IQNET_HDR_LEN;
    constexpr double LINK = 0.99 * 1e9 / 8;  // bytes per second
    for (const WireFormat wire : {WIRE_CS16, WIRE_CS12, WIRE_CS8})
    {
        const double payload = double(stream_payload(cfg, wire, nch, IQNET_MAX_PAYLOAD));
        const double bytes =
            rate * double(wire_unit_bytes(wire, nch)) / double(wire_unit_samples(wire));
        if (bytes * (payload + OVERHEAD) / payload <= LINK)
            return wire;
    }
    logmsg(IQNET_LOG_WARNING,
           "iqnet: %g MSPS with %u channel(s) do not fit into 1 Gbit/s even as CS8: data will "
           "be lost",
           rate / 1e6, unsigned(nch));
    return WIRE_CS8;
}

bool stats_value(const std::string &line, const char *key, unsigned long long &v)
{
    const size_t kl = strlen(key);
    size_t p = line.find(' ');
    while (p != std::string::npos)
    {
        p = line.find_first_not_of(" \t", p);
        if (p == std::string::npos)
            break;
        const size_t e = std::min(line.find_first_of(" \t", p), line.size());
        if (e - p > kl + 1 && line.compare(p, kl, key) == 0 && line[p + kl] == '=')
        {
            const std::string val = line.substr(p + kl + 1, e - p - kl - 1);
            char *end = nullptr;
            errno = 0;
            const unsigned long long r = strtoull(val.c_str(), &end, 10);
            if (errno == 0 && end != nullptr && *end == 0 && val[0] >= '0' && val[0] <= '9')
            {
                v = r;
                return true;
            }
        }
        p = e;
    }
    return false;
}

Ctrl::~Ctrl()
{
    close();
}

void Ctrl::close()
{
    if (fd >= 0)
        ::close(fd);
    fd = -1;
    in.clear();
}

// IPv4 only: the board sends UDP to the IPv4 TCP peer
bool Ctrl::open(const NetConfig &cfg, std::string &err)
{
    close();
    const clk::time_point deadline =
        clk::now() + std::chrono::milliseconds(cfg.connect_timeout_ms);

    struct addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = nullptr;
    const std::string port = std::to_string(cfg.ctrl_port);
    const int rc = getaddrinfo(cfg.host.c_str(), port.c_str(), &hints, &res);
    if (rc != 0)
    {
        err = "cannot resolve " + cfg.host + ": " + gai_strerror(rc);
        return false;
    }

    for (const struct addrinfo *ai = res; ai != nullptr; ai = ai->ai_next)
    {
        const in_addr a = ((const struct sockaddr_in *)ai->ai_addr)->sin_addr;
        fd = socket(ai->ai_family, ai->ai_socktype, ai->ai_protocol);
        if (fd < 0)
        {
            err = std::string("socket: ") + strerror(errno);
            continue;
        }
        set_cloexec(fd);
        const int fl = fcntl(fd, F_GETFL);
        fcntl(fd, F_SETFL, fl | O_NONBLOCK);

        int r = connect(fd, ai->ai_addr, ai->ai_addrlen);
        if (r != 0 && errno == EINPROGRESS)
        {
            struct pollfd p = {fd, POLLOUT, 0};
            r = poll(&p, 1, ms_until(deadline));
            if (r == 0)
            {
                errno = ETIMEDOUT;
                r = -1;
            }
            else if (r > 0)
            {
                int e = 0;
                socklen_t l = sizeof(e);
                getsockopt(fd, SOL_SOCKET, SO_ERROR, &e, &l);
                errno = e;
                r = e == 0 ? 0 : -1;
            }
        }
        if (r == 0)
        {
            fcntl(fd, F_SETFL, fl);
            const int one = 1;
            setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
#ifdef SO_NOSIGPIPE
            setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &one, sizeof(one));
#endif
            peer = a;
            break;
        }
        err = "connect " + addr_str(a) + ":" + port + ": " + strerror(errno);
        close();
    }
    freeaddrinfo(res);
    return fd >= 0;
}

bool Ctrl::send_all(const std::string &s)
{
    size_t off = 0;
    while (off < s.size())
    {
        const ssize_t r = ::send(fd, s.data() + off, s.size() - off, MSG_NOSIGNAL);
        if (r < 0 && errno == EINTR)
            continue;
        if (r <= 0)
            return false;
        off += size_t(r);
    }
    return true;
}

// one complete line, without "\r\n"
bool Ctrl::pop_line(std::string &line)
{
    const size_t nl = in.find('\n');
    if (nl == std::string::npos)
        return false;
    line = in.substr(0, nl);
    in.erase(0, nl + 1);
    if (!line.empty() && line[line.size() - 1] == '\r')
        line.resize(line.size() - 1);
    return true;
}

bool Ctrl::read_line(const int timeout_ms, std::string &line)
{
    const clk::time_point deadline = clk::now() + std::chrono::milliseconds(timeout_ms);
    while (!pop_line(line))
    {
        if (fd < 0)
            return false;
        struct pollfd p = {fd, POLLIN, 0};
        const int r = poll(&p, 1, ms_until(deadline));
        if (r < 0 && errno == EINTR)
            continue;
        if (r <= 0)
            return false;
        char tmp[512];
        const ssize_t n = ::recv(fd, tmp, sizeof(tmp), 0);
        if (n < 0 && errno == EINTR)
            continue;
        if (n <= 0)
            return false;
        in.append(tmp, size_t(n));
    }
    return true;
}

bool Ctrl::service()
{
    char tmp[512];
    const ssize_t n = ::recv(fd, tmp, sizeof(tmp), MSG_DONTWAIT);
    if (n == 0 || (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR))
    {
        logmsg(IQNET_LOG_ERROR, "iqnet: control connection to %s closed, stream stopped by board",
               addr_str(peer).c_str());
        close();
        return false;
    }
    if (n > 0)
    {
        in.append(tmp, size_t(n));
        std::string line;
        while (pop_line(line))
            logmsg(IQNET_LOG_WARNING, "iqnet board: %s", line.c_str());
    }
    return true;
}

Wake::Wake()
{
    if (pipe(fds) != 0)
        throw Error(IQNET_ERR_INTERNAL, std::string("iqnet: pipe: ") + strerror(errno));
    for (const int fd : fds)
    {
        set_cloexec(fd);
        fcntl(fd, F_SETFL, fcntl(fd, F_GETFL) | O_NONBLOCK);
    }
}

Wake::~Wake()
{
    ::close(fds[0]);
    ::close(fds[1]);
}

void Wake::set()
{
    // a full pipe is as good as one more byte: the reading end is readable
    const ssize_t r = write(fds[1], "", 1);
    (void)r;
}

void Wake::clear()
{
    char tmp[16];
    while (read(fds[0], tmp, sizeof(tmp)) > 0)
    {
    }
}

// Board address for the iqnet control/data connection: the host part of an
// "ip:<host>[:<port>]" URI, the hostname arg, or the address libiio resolved.
std::string host_from_uri(const std::string &uri)
{
    if (uri.compare(0, 3, "ip:") != 0)
        return "";
    std::string host = uri.substr(3);
    if (!host.empty() && host[0] == '[')
    {
        const size_t end = host.find(']');
        return end == std::string::npos ? "" : host.substr(1, end - 1);
    }
    const size_t colon = host.find(':');
    if (colon != std::string::npos && host.find(':', colon + 1) == std::string::npos)
        host.resize(colon);  // strip ":port" (more than one ':' = bare IPv6 literal)
    return host;
}

bool query_caps(const NetConfig &cfg, Caps &caps, std::string &err)
{
    caps = Caps();
    const clk::time_point deadline =
        clk::now() + std::chrono::milliseconds(cfg.connect_timeout_ms);
    Ctrl ctrl;
    if (!ctrl.open(cfg, err))
    {
        err += " (is iqnetd running on the board?)";
        return false;
    }

    // The daemon may refuse the connection ("ERR busy") and close it before it reads anything.
    // Older daemons answer "ERR unknown command", or nothing while they serve another
    // connection.
    std::string line;
    ctrl.send_all("CAPS\n");
    if (!ctrl.read_line(ms_until(deadline), line) || line.compare(0, 8, "ERR busy") == 0)
    {
        err = addr_str(ctrl.peer) +
              (line.empty() ? " does not answer CAPS: it serves another connection, or its "
                              "firmware is too old"
                            : " has no free control connection: " + line);
        return false;
    }
    if (line.compare(0, 5, "CAPS ") != 0)
    {
        logmsg(IQNET_LOG_DEBUG, "iqnet: no CAPS from %s (%s)", addr_str(ctrl.peer).c_str(),
               line.c_str());
        return true;
    }
    unsigned long long v = 0;
    caps.pl = stats_value(line, "pl", v) && v != 0;
    caps.tx = stats_value(line, "tx", v) && v != 0;
    if (stats_value(line, "decim", v) && v != 0)
        caps.decim = unsigned(v);
    if (stats_value(line, "interp", v) && v != 0)
        caps.interp = unsigned(v);
    if (stats_value(line, "channels", v) && v != 0)
        caps.channels = unsigned(v);
    return true;
}

}  // namespace iqnet
