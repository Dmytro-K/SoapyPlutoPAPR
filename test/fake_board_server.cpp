// SPDX-License-Identifier: MIT
// The fake board as a program, for tests of everything above the C library: GNU Radio, SDR++,
// URH. It listens on 127.0.0.1 only, runs the given command with the environment a client needs
// and returns its exit status. See usage().
#include "fake_board.hpp"

#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <memory>
#include <stdexcept>
#include <sys/wait.h>
#include <unistd.h>

static const char USAGE[] =
    "usage: fake_board_server [options] [--] [command [arguments]]\n"
    "\n"
    "Plays the board (iqnetd and the FPGA) on 127.0.0.1 and runs the command with\n"
    "  IQNET_TEST_PORT  control port of the fake board, for iqnet_config.ctrl_port\n"
    "  FAKE_IIO_STATE   file with the settings of the fake AD9361. The fake libiio writes it\n"
    "                   (set IQNET_LIBIIO and IQNET_LIBAD9361 to libfake_iio.so), the board "
    "takes\n"
    "                   the sample rate from it, and the command may read it.\n"
    "Returns the exit status of the command. Without a command it prints both variables and runs\n"
    "until SIGINT or SIGTERM.\n"
    "\n"
    "  --port N          control port, default: any free one\n"
    "  --rate R          sample rate of the AD9361 until libiio sets one, default 30.72e6\n"
    "  --state FILE      use this file for FAKE_IIO_STATE and keep it\n"
    "  --log FILE        write every control line and the counters of every stream to a file\n"
    "\n"
    "  --pattern P       RX data: saw (default), tone or none, see fake_board.hpp\n"
    "  --rx-samples N    stop sending after N samples, the stream stays open\n"
    "  --rx-gap N[:M]    lose M datagrams (default 1) after every N\n"
    "  --rx-drop A,B,..  lose these datagrams, the first one is 0\n"
    "  --rx-gso          send segmented by the kernel: a receiver with UDP_GRO gets them in one\n"
    "                    piece\n"
    "\n"
    "  --tx-file FILE    write what is played: int16 little endian, I Q (A, then B), 12 and 8 "
    "bit\n"
    "                    samples aligned to the high end, lost data as zeros. Every TXSTART\n"
    "                    begins anew; the file is complete when TXSTOP is answered\n"
    "\n"
    "  --channels N      1 or 2 (default) channels\n"
    "  --factor N        largest decimation and interpolation, default 8\n"
    "  --no-tx           a board without the TX streamer\n"
    "  --busy            every start is refused: somebody else streams\n"
    "\n"
    "While a stream runs, a line to the control port causes a fault:\n"
    "  FAKE GAP N        the next N datagrams are lost in the network\n"
    "  FAKE SKIP N       the board loses the samples of N datagrams\n"
    "  FAKE MUTE 0|1     TX stops playing and reporting\n"
    "  FAKE HANGUP       the board closes all control connections, which ends the streams\n";

namespace
{

// The sample rate from the file of the fake libiio
class RadioState
{
public:
    RadioState(const std::string &name_, const double initial) : name(name_), rate(initial)
    {
        std::ofstream(name) << "phy_rate=" << (long long)initial << "\nend\n";
    }
    double phy_rate()
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto now = std::chrono::steady_clock::now();
        if (now - looked < std::chrono::milliseconds(10))
            return rate;
        looked = now;
        std::ifstream in(name);
        std::string line;
        double found = 0;
        while (std::getline(in, line))
        {
            if (line.compare(0, 9, "phy_rate=") == 0)
                found = atof(line.c_str() + 9);
            if (line == "end" && found > 0)  // otherwise it is being written
                rate = found;
        }
        return rate;
    }
    void look_again()  // a stream must not begin at a rate that is 10 ms old
    {
        std::lock_guard<std::mutex> lock(mutex);
        looked = std::chrono::steady_clock::time_point();
    }

private:
    const std::string name;
    std::mutex mutex;
    double rate;
    std::chrono::steady_clock::time_point looked;
};

// What the board plays, as int16
class Recorder
{
public:
    explicit Recorder(const std::string &name_) : name(name_)
    {
    }
    void begin(const RefWire wire_, const unsigned mask)
    {
        wire = wire_;
        nch = mask == 3 ? 2 : 1;
        rest.clear();
        out.open(name, std::ios::binary | std::ios::trunc);
    }
    void played(const uint8_t *d, const size_t len)
    {
        rest.insert(rest.end(), d, d + len);
        const size_t unit = nch * (wire == REF_CS12 ? 24 : wire == REF_CS8 ? 2 : 4);
        const size_t whole = rest.size() / unit * unit;
        const std::vector<int16_t> x = ref_decode_tx(wire, nch, rest.data(), whole);
        out.write(reinterpret_cast<const char *>(x.data()),
                  std::streamsize(x.size() * sizeof(x[0])));
        rest.erase(rest.begin(), rest.begin() + long(whole));
    }
    void end()
    {
        out.close();
    }

private:
    const std::string name;
    std::ofstream out;
    RefWire wire = REF_CS16;
    size_t nch = 1;
    std::vector<uint8_t> rest;
};

double number(const std::string &text)
{
    size_t used = 0;
    double v = -1;
    try
    {
        v = std::stod(text, &used);
    }
    catch (const std::exception &)
    {
    }
    if (used == 0 || used != text.size() || v < 0)
        throw std::runtime_error("invalid number " + text);
    return v;
}

pid_t child = -1;

void pass_signal(const int sig)
{
    if (child > 0)
        kill(child, sig);
}

// exit status of the command, or 128 + signal as a shell has it
int run(char **command)
{
    child = fork();
    if (child == 0)
    {
        execvp(command[0], command);
        fprintf(stderr, "fake_board_server: %s: %s\n", command[0], strerror(errno));
        _exit(127);
    }
    if (child < 0)
        throw std::runtime_error("fork");
    signal(SIGINT, pass_signal);
    signal(SIGTERM, pass_signal);
    int status = 0;
    while (waitpid(child, &status, 0) < 0)
        if (errno != EINTR)
            throw std::runtime_error("waitpid");
    return WIFEXITED(status) ? WEXITSTATUS(status) : 128 + WTERMSIG(status);
}

int serve(int argc, char **argv)
{
    BoardOptions options;
    options.rx_pattern = PATTERN_SAW;
    options.keep_data = false;
    double rate = 30.72e6;
    std::string state, log, tx_file;

    int k = 1;
    for (; k < argc && argv[k][0] == '-'; k++)
    {
        const std::string name = argv[k];
        if (name == "--")
        {
            k++;
            break;
        }
        if (name == "--help" || name == "-h")
        {
            fputs(USAGE, stdout);
            return EXIT_SUCCESS;
        }
        if (name == "--rx-gso")
        {
            options.rx_gso = true;
            continue;
        }
        if (name == "--no-tx")
        {
            options.tx = false;
            continue;
        }
        if (name == "--busy")
        {
            options.busy = true;
            continue;
        }
        if (k + 1 == argc)
            throw std::runtime_error("unknown option or no value: " + name);
        const std::string value = argv[++k];
        if (name == "--port")
            options.port = uint16_t(number(value));
        else if (name == "--rate")
            rate = number(value);
        else if (name == "--state")
            state = value;
        else if (name == "--log")
            log = value;
        else if (name == "--pattern" && (value == "saw" || value == "tone" || value == "none"))
            options.rx_pattern = value == "saw"    ? PATTERN_SAW
                                 : value == "tone" ? PATTERN_TONE
                                                   : PATTERN_NONE;
        else if (name == "--rx-samples")
            options.rx_samples = uint64_t(number(value));
        else if (name == "--rx-gap")
        {
            const size_t colon = value.find(':');
            options.rx_gap_every = uint64_t(number(value.substr(0, colon)));
            if (colon != std::string::npos)
                options.rx_gap_n = uint64_t(number(value.substr(colon + 1)));
        }
        else if (name == "--rx-drop")
        {
            for (size_t p = 0; p <= value.size();)
            {
                const size_t comma = std::min(value.find(',', p), value.size());
                options.rx_drop.push_back(size_t(number(value.substr(p, comma - p))));
                p = comma + 1;
            }
        }
        else if (name == "--tx-file")
            tx_file = value;
        else if (name == "--channels")
            options.channels = unsigned(number(value));
        else if (name == "--factor")
            options.decim = options.interp = unsigned(number(value));
        else
            throw std::runtime_error("invalid option " + name + " " + value);
    }

    const bool own_state = state.empty();
    if (own_state)
    {
        const char *dir = getenv("TMPDIR");
        state = std::string(dir != nullptr ? dir : "/tmp") + "/fake_board_" +
                std::to_string(getpid()) + ".state";
    }
    RadioState radio(state, rate);
    options.phy_rate = [&] { return radio.phy_rate(); };

    std::mutex log_mutex;
    std::ofstream log_out;
    if (!log.empty())
        log_out.open(log, std::ios::trunc);
    const auto note = [&](const std::string &line) {
        radio.look_again();
        std::lock_guard<std::mutex> lock(log_mutex);
        if (log_out.is_open())
            log_out << line << std::endl;
    };
    options.on_command = note;

    Recorder recorder(tx_file);
    if (!tx_file.empty())
    {
        options.tx_begin = [&](const RefWire wire, const unsigned mask) {
            recorder.begin(wire, mask);
        };
        options.tx_played = [&](const uint8_t *d, const size_t len) { recorder.played(d, len); };
    }
    options.tx_end = [&](const TxResult &r) {
        recorder.end();
        note("TXEND datagrams=" + std::to_string(r.datagrams) + " consumed=" +
             std::to_string(r.consumed) + " received=" + std::to_string(r.received) +
             " underflows=" + std::to_string(r.underflows) + " gaps=" + std::to_string(r.gaps) +
             " late=" + std::to_string(r.late) + " drops=" + std::to_string(r.drops) +
             " bad=" + std::to_string(r.bad) + " bursts=" + std::to_string(r.eob_ends.size()));
    };

    sigset_t stop;
    sigemptyset(&stop);
    sigaddset(&stop, SIGINT);
    sigaddset(&stop, SIGTERM);
    const bool alone = k >= argc;
    if (alone)
        pthread_sigmask(SIG_BLOCK, &stop, nullptr);  // before the threads of the board start

    int status = EXIT_SUCCESS;
    {
        const FakeBoard board(options);
        const std::string port = std::to_string(board.port());
        setenv("IQNET_TEST_PORT", port.c_str(), 1);
        setenv("FAKE_IIO_STATE", state.c_str(), 1);
        if (alone)
        {
            printf("IQNET_TEST_PORT=%s\nFAKE_IIO_STATE=%s\n", port.c_str(), state.c_str());
            fflush(stdout);
            int sig = 0;
            sigwait(&stop, &sig);
        }
        else
        {
            status = run(argv + k);
        }
    }
    if (own_state)
        remove(state.c_str());
    return status;
}

}  // namespace

int main(int argc, char **argv)
{
    try
    {
        return serve(argc, argv);
    }
    catch (const std::exception &e)
    {
        fprintf(stderr, "fake_board_server: %s; --help tells more\n", e.what());
        return 126;
    }
}
