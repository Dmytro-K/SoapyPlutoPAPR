// SPDX-License-Identifier: MIT
#include "net.hpp"

#include <algorithm>
#include <cerrno>
#include <climits>
#include <cstdlib>
#include <cstring>
#include <uv.h>
#ifndef _WIN32
#include <netinet/in.h>
#include <sys/socket.h>
#endif

#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0  // libuv sets SO_NOSIGPIPE on such systems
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

clk::time_point deadline_in(const int64_t timeoutUs)
{
    const long long max = 365LL * 24 * 3600 * 1000000;
    const long long us = std::min<long long>(std::max<long long>(timeoutUs, 0), max);
    return clk::now() + std::chrono::microseconds(us);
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
    switch (w)
    {
        case WIRE_CS16:
            break;
        case WIRE_CS12:
            return "cs12";
        case WIRE_CS8:
            return "cs8";
        case WIRE_AD8:
            return "ad8-b32";
        case WIRE_AD6:
            return "ad6-b32";
    }
    return "cs16";
}

size_t stream_payload(const NetConfig &cfg, const WireFormat wire, const size_t nch,
                      const size_t max)
{
    // the protocol wants a multiple of 24 in every mode; two-channel CS12 and ADLNS need more
    const size_t unit =
        wire == WIRE_CS12 || wire_adlns(wire) ? wire_unit_bytes(wire, nch) : size_t(IQNET_BURST);
    const size_t want = cfg.payload != 0 ? cfg.payload : size_t(IQNET_DEFAULT_PAYLOAD);
    return std::max(std::min(want, max) / unit * unit, unit);
}

WireFormat choose_wire(const NetConfig &cfg, const double rate, const size_t nch, const bool adlns)
{
    // preamble, Ethernet header, FCS and gap; IP and UDP; the header of the datagram
    constexpr double OVERHEAD = 38 + 28 + IQNET_HDR_LEN;
    constexpr double LINK = 0.99 * 1e9 / 8;  // bytes per second
    for (const WireFormat wire : {WIRE_CS16, WIRE_CS12, WIRE_CS8, WIRE_AD6})
    {
        if (wire_adlns(wire) && !adlns)
            continue;
        const double payload = double(stream_payload(cfg, wire, nch, IQNET_MAX_PAYLOAD));
        const double bytes =
            rate * double(wire_unit_bytes(wire, nch)) / double(wire_unit_samples(wire, nch));
        if (bytes * (payload + OVERHEAD) / payload <= LINK)
            return wire;
    }
    logmsg(IQNET_LOG_WARNING,
           "iqnet: %g MSPS with %u channel(s) do not fit into 1 Gbit/s even as %s: data may "
           "be lost",
           rate / 1e6, unsigned(nch), adlns ? "AD6" : "CS8");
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

struct Ctrl::Impl
{
    explicit Impl(IoLoop &i) : io(i)
    {
    }

    IoLoop &io;
    uv_tcp_t tcp;
    bool opened = false;  // tcp is initialised
    bool eof = false;     // the board has closed the connection
    std::function<void()> hung_up;
    uint32_t peer = 0;
    std::string in;  // received but not consumed yet
    char chunk[512];

    uv_stream_t *stream()
    {
        return reinterpret_cast<uv_stream_t *>(&tcp);
    }

    // 0 or an error of libuv
    int connect(const struct sockaddr *a, const clk::time_point &deadline)
    {
        int r = uv_tcp_init(io.uv(), &tcp);
        if (r != 0)
            return r;
        tcp.data = this;
        opened = true;
        eof = false;

        constexpr int IN_PROGRESS = 1;
        int status = IN_PROGRESS;
        uv_connect_t req;
        req.data = &status;
        r = uv_tcp_connect(&req, &tcp, a, [](uv_connect_t *q, int s) {
            if (s != UV_ECANCELED)
                *static_cast<int *>(q->data) = s;
        });
        if (r == 0 && io.pump(deadline, [&status] { return status != IN_PROGRESS; }))
            r = status;
        else if (r == 0)
            r = UV_ETIMEDOUT;
        if (r != 0)
        {
            close();  // ends the request, which uses local variables
            return r;
        }
        uv_tcp_nodelay(&tcp, 1);
        uv_tcp_keepalive(&tcp, 1, 10);  // the board may go away without a word
        peer = ntohl(reinterpret_cast<const struct sockaddr_in *>(a)->sin_addr.s_addr);
        return uv_read_start(
            stream(),
            [](uv_handle_t *h, size_t, uv_buf_t *b) {
                Impl *const self = static_cast<Impl *>(h->data);
                *b = uv_buf_init(self->chunk, sizeof(self->chunk));
            },
            [](uv_stream_t *s, ssize_t n, const uv_buf_t *b) {
                static_cast<Impl *>(s->data)->on_read(n, b->base);
            });
    }

    void close()
    {
        if (opened)
            io.close(reinterpret_cast<uv_handle_t *>(&tcp));
        opened = false;
        hung_up = nullptr;
        in.clear();
    }

    void on_read(const ssize_t n, const char *data)
    {
        if (n > 0)
            in.append(data, size_t(n));
        if (n < 0)
        {
            uv_read_stop(stream());
            eof = true;
        }
        if (hung_up)
            report();
    }

    // while the I/O thread runs
    void report()
    {
        std::string line;
        while (pop_line(line))
            logmsg(IQNET_LOG_WARNING, "iqnet board: %s", line.c_str());
        if (!eof)
            return;
        logmsg(IQNET_LOG_ERROR, "iqnet: control connection to %s closed, stream stopped by board",
               addr_str(peer).c_str());
        hung_up();
    }

    // one complete line, without "\r\n"
    bool pop_line(std::string &line)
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
};

Ctrl::Ctrl(IoLoop &io) : impl(new Impl(io))
{
}

Ctrl::~Ctrl()
{
    close();
}

void Ctrl::close()
{
    impl->close();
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
    const std::string port = std::to_string(cfg.ctrl_port);
    // without a callback the call is synchronous; with one libuv would start threads that never
    // end
    uv_getaddrinfo_t dns;
    int r = uv_getaddrinfo(impl->io.uv(), &dns, nullptr, cfg.host.c_str(), port.c_str(), &hints);
    if (r != 0)
    {
        err = "cannot resolve " + cfg.host + ": " + uv_strerror(r);
        return false;
    }
    r = UV_EAI_NONAME;
    for (const struct addrinfo *ai = dns.addrinfo; ai != nullptr && r != 0; ai = ai->ai_next)
    {
        r = impl->connect(ai->ai_addr, deadline);
        const uint32_t address =
            ntohl(reinterpret_cast<const struct sockaddr_in *>(ai->ai_addr)->sin_addr.s_addr);
        if (r != 0)
            err = "connect " + addr_str(address) + ":" + port + ": " + uv_strerror(r);
        else
            peer = address;
    }
    uv_freeaddrinfo(dns.addrinfo);
    return r == 0;
}

bool Ctrl::is_open() const
{
    return impl->opened && !impl->eof;
}

// A command is far smaller than the socket buffer, so a part of it counts as a failure.
bool Ctrl::send_all(const std::string &s)
{
    if (!is_open())
        return false;
#ifdef _WIN32
    const uv_buf_t b = uv_buf_init(const_cast<char *>(s.data()), unsigned(s.size()));
    return uv_try_write(impl->stream(), &b, 1) == int(s.size());
#else
    // libuv uses write(): if the board has closed the connection, SIGPIPE ends the application
    uv_os_fd_t fd;
    return uv_fileno(reinterpret_cast<uv_handle_t *>(&impl->tcp), &fd) == 0 &&
           ::send(fd, s.data(), s.size(), MSG_NOSIGNAL) == ssize_t(s.size());
#endif
}

bool Ctrl::read_line(const int timeout_ms, std::string &line)
{
    Impl &m = *impl;
    if (!m.opened)
        return false;
    m.io.pump(clk::now() + std::chrono::milliseconds(timeout_ms),
              [&m] { return m.eof || m.in.find('\n') != std::string::npos; });
    return m.pop_line(line);
}

void Ctrl::monitor(const std::function<void()> &hung_up)
{
    impl->hung_up = hung_up;
    if (hung_up)
        impl->report();  // what has come before
}

uint32_t Ctrl::local_address() const
{
    struct sockaddr_in a;
    int len = sizeof(a);
    if (!impl->opened ||
        uv_tcp_getsockname(&impl->tcp, reinterpret_cast<struct sockaddr *>(&a), &len) != 0)
        return 0;
    return ntohl(a.sin_addr.s_addr);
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

std::string ipv4_uri(const std::string &uri)
{
    const std::string host = host_from_uri(uri);
    if (host.empty() || host.find(':') != std::string::npos)
        return uri;
    struct addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    IoLoop io;
    uv_getaddrinfo_t dns;
    if (uv_getaddrinfo(io.uv(), &dns, nullptr, host.c_str(), nullptr, &hints) != 0)
        return uri;
    std::string result = uri;
    if (dns.addrinfo != nullptr)
        result.replace(
            3, host.size(),
            addr_str(ntohl(reinterpret_cast<const struct sockaddr_in *>(dns.addrinfo->ai_addr)
                               ->sin_addr.s_addr)));
    uv_freeaddrinfo(dns.addrinfo);
    return result;
}

bool query_caps(const NetConfig &cfg, Caps &caps, std::string &err)
{
    caps = Caps();
    const clk::time_point deadline =
        clk::now() + std::chrono::milliseconds(cfg.connect_timeout_ms);
    IoLoop io;
    Ctrl ctrl(io);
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
        // the refusal is lost if it has not been read when the connection breaks; on Windows this
        // is likely
        const bool closed = !ctrl.is_open();
        err = addr_str(ctrl.peer) +
              (!line.empty() ? " has no free control connection: " + line
               : closed      ? " closed the connection at once: probably all its control "
                               "connections are in use (ERR busy)"
                             : " does not answer CAPS: it serves another connection, or its "
                               "firmware is too old");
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
    caps.adlns = stats_value(line, "adlns", v) && v != 0;
    return true;
}

}  // namespace iqnet
