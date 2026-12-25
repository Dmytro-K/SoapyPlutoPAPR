# SPDX-License-Identifier: MIT
"""The C library through ctypes, as URH and GNU Radio use it.

Run by fake_board_server, see CMakeLists.txt:
    fake_board_server --tx-file FILE -- python3 test_iqnet.py <libiqnet> FILE
"""
import ctypes as C
import errno
import os
import socket
import sys
import threading
import time

try:
    import numpy as np
except ImportError:
    print("skipped: no numpy for", sys.executable)
    sys.exit(77)

TX, RX = 0, 1
CF32, CS16, CS12, CS8 = range(4)  # formats; the wire formats are CS16 = 0, CS12 = 1, CS8 = 2
WIRE_CS16, WIRE_CS12, WIRE_CS8, WIRE_AUTO, WIRE_AD8, WIRE_AD6 = range(6)
TIMEOUT, STREAM, OVERFLOW, NOT_SUPPORTED = -1, -2, -4, -5
INVALID, CONNECT, BUSY, NO_LIBIIO, RADIO = -20, -21, -23, -24, -25
NO_RADIO, RADIO_OPTIONAL, ANY_PORT = 1, 2, 4
END_BURST = 1
PORT = int(os.environ["IQNET_TEST_PORT"])

lib = C.CDLL(sys.argv[1])
lib.iqnet_last_error.restype = C.c_char_p
LOG = C.CFUNCTYPE(None, C.c_int, C.c_char_p, C.c_void_p)


class Config(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("flags", C.c_uint32), ("uri", C.c_char_p),
                ("host", C.c_char_p), ("ctrl_port", C.c_uint32), ("rx_port", C.c_uint32),
                ("payload", C.c_uint32), ("rcvbuf", C.c_uint32), ("tx_start_level", C.c_uint32),
                ("connect_timeout_ms", C.c_uint32)]


class Stream(C.Structure):
    _fields_ = [(n, C.c_uint32) for n in
                ("struct_size", "format", "wire", "channels", "flags", "reserved")]


class RxStats(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("running", C.c_uint32)] + [
        (n, C.c_uint64) for n in ("datagrams", "bytes", "gaps", "lost_datagrams", "lost_bytes",
                                  "board_lost_bytes", "last_gap", "late", "bad")] + [
        ("wire", C.c_uint32), ("reserved", C.c_uint32)]


class TxStats(C.Structure):
    _fields_ = [("struct_size", C.c_uint32), ("running", C.c_uint32)] + [
        (n, C.c_uint64) for n in ("datagrams", "sent", "consumed", "underflows", "gaps", "late",
                                  "drops", "bad")] + [
        ("wire", C.c_uint32), ("reserved", C.c_uint32)]


log = []
callback = LOG(lambda level, text, user: log.append((level, text.decode())))
lib.iqnet_set_log(7, callback, None)


def check(r):
    if r < 0:
        raise RuntimeError("%d %s" % (r, lib.iqnet_last_error().decode()))
    return r


def open_device(flags=ANY_PORT, port=PORT, **more):
    dev = C.c_void_p()
    cfg = Config(struct_size=C.sizeof(Config), flags=flags, host=b"127.0.0.1", ctrl_port=port,
                 **more)
    return lib.iqnet_open(C.byref(cfg), C.byref(dev)), dev


def stream(fmt=CF32, wire=WIRE_CS16, channels=1, flags=0):
    return C.byref(Stream(struct_size=C.sizeof(Stream), format=fmt, wire=wire, channels=channels,
                          flags=flags))


def get(function, dev, *args, ctype=C.c_double):
    v = ctype()
    check(function(dev, *args, C.byref(v)))
    return v.value


def rx_stats(dev):
    s = RxStats(struct_size=C.sizeof(RxStats))
    check(lib.iqnet_rx_get_stats(dev, C.byref(s)))
    return s


def tx_stats(dev):
    s = TxStats(struct_size=C.sizeof(TxStats))
    check(lib.iqnet_tx_get_stats(dev, C.byref(s)))
    return s


def set_rate(dev, direction, rate):
    check(lib.iqnet_set_rate_auto(dev, direction, C.c_double(rate)))


def radio_state():
    """The settings of the fake AD9361: {"ad9361-phy|voltage0|in|rf_bandwidth": "18000000"}."""
    with open(os.environ["FAKE_IIO_STATE"]) as f:
        return dict(line.rstrip("\n").split("=", 1) for line in f if "=" in line)


def fake(command):
    """Let the fake board do something, see fake_board_server --help."""
    with socket.create_connection(("127.0.0.1", PORT)) as s:
        s.sendall(b"FAKE " + command.encode() + b"\n")
        assert s.recv(100) == b"OK\n"


def pointers(*arrays):
    return (C.c_void_p * len(arrays))(*[a.ctypes.data for a in arrays])


def test_open_without_radio():
    lib_iio = os.environ["IQNET_LIBIIO"]
    os.environ["IQNET_LIBIIO"] = "/nonexistent/libiio.so"
    with socket.socket() as dead:
        dead.bind(("127.0.0.1", 0))
        r, dev = open_device(port=dead.getsockname()[1])  # nobody listens
        assert r == CONNECT, r  # and not NO_LIBIIO: the board is asked first
        dead.listen()  # connects, but never answers
        for flags in (ANY_PORT, ANY_PORT | RADIO_OPTIONAL):
            t = time.monotonic()
            r, dev = open_device(flags, port=dead.getsockname()[1], connect_timeout_ms=300)
            t = time.monotonic() - t
            assert r == CONNECT and not dev and 0.25 < t < 2.5, (r, t)
    assert open_device()[0] == NO_LIBIIO
    assert b"nonexistent" in lib.iqnet_last_error()

    r, dev = open_device(ANY_PORT | RADIO_OPTIONAL)
    check(r)
    assert lib.iqnet_set_frequency(dev, RX, C.c_double(1e9)) == NOT_SUPPORTED
    check(lib.iqnet_rx_start(dev, stream(wire=WIRE_AUTO)))
    assert rx_stats(dev).wire == WIRE_CS16
    lib.iqnet_close(dev)
    os.environ["IQNET_LIBIIO"] = lib_iio


def test_open_writes_nothing():
    with open(os.environ["FAKE_IIO_STATE"]) as f:
        before = f.read()
    r, dev = open_device()
    check(r)
    assert get(lib.iqnet_get_agc, dev, 0, ctype=C.c_int) == 1  # as the board had it: slow
    assert get(lib.iqnet_get_rate, dev, RX) == 30.72e6
    with open(os.environ["FAKE_IIO_STATE"]) as f:
        assert f.read() == before

    check(lib.iqnet_set_agc(dev, 1, 2))
    assert radio_state()["ad9361-phy|voltage1|in|gain_control_mode"] == "fast_attack"
    assert get(lib.iqnet_get_agc, dev, 1, ctype=C.c_int) == 2
    assert lib.iqnet_get_agc(dev, 2, C.byref(C.c_int())) == INVALID
    check(lib.iqnet_set_agc(dev, 1, 0))

    for direction, start, stop, port, lo in (
            (RX, lib.iqnet_rx_start, lib.iqnet_rx_stop, "voltage0|in|rf_port_select=A_BALANCED",
             "altvoltage0"),
            (TX, lib.iqnet_tx_start, lambda d: lib.iqnet_tx_stop(d, 0),
             "voltage0|out|rf_port_select=A", "altvoltage1")):
        key, value = ("ad9361-phy|" + port).split("=")
        set_rate(dev, direction, 1e6)
        assert key not in radio_state()
        check(start(dev, stream()))
        assert radio_state()[key] == value
        assert radio_state()["ad9361-phy|%s|out|powerdown" % lo] == "0"
        check(stop(dev))
        assert radio_state()["ad9361-phy|%s|out|powerdown" % lo] == "1"
    lib.iqnet_close(dev)


def test_scan():
    scan = C.c_void_p()
    assert lib.iqnet_scan_create(C.byref(scan)) == 1
    lib.iqnet_scan_free(scan)
    for error, code, text in (("-26", RADIO, b"-26"), ("none", RADIO, b"cannot search"),
                              (str(-errno.ENODEV), NOT_SUPPORTED, b"cannot search"),
                              ("0", 0, None)):
        os.environ["FAKE_IIO_SCAN"] = error
        r = lib.iqnet_scan_create(C.byref(scan))
        assert r == code, (error, r)
        assert text is None or text in lib.iqnet_last_error() and not scan
    lib.iqnet_scan_free(scan)
    del os.environ["FAKE_IIO_SCAN"]


def test_second_program(dev):
    """A start that fails must not turn off the radio of the program that streams."""
    def lo_is_on(direction):
        name = "altvoltage0" if direction == RX else "altvoltage1"
        return radio_state()["ad9361-phy|%s|out|powerdown" % name] == "0"

    a = np.zeros((1000, 2), np.float32)
    r, other = open_device(tx_start_level=1 << 30)
    check(r)
    set_rate(dev, RX, 1e6)
    check(lib.iqnet_rx_start(dev, stream()))
    check(lib.iqnet_tx_start(dev, stream()))
    assert lib.iqnet_rx_start(other, stream()) == BUSY and lo_is_on(RX)
    assert lib.iqnet_tx_start(other, stream()) == BUSY and lo_is_on(TX)
    check(lib.iqnet_rx_read(dev, pointers(a), 1000, 1000, 1000))
    # Another error, and the oscillator was on
    fake("HANGUP")
    end = time.monotonic() + 3
    while tx_stats(dev).running:
        assert time.monotonic() < end
    assert lib.iqnet_tx_start(other, stream()) == INVALID and lo_is_on(TX)
    check(lib.iqnet_rx_stop(dev))
    check(lib.iqnet_tx_stop(dev, 1))
    assert not lo_is_on(RX) and not lo_is_on(TX)
    # and it was off
    assert lib.iqnet_tx_start(other, stream()) == INVALID and not lo_is_on(TX)
    lib.iqnet_close(other)


def test_bandwidth(dev):
    def bandwidths():
        return [get(lib.iqnet_get_bandwidth, dev, d) for d in (RX, TX)]

    def set_bandwidth(direction, hz):
        check(lib.iqnet_set_bandwidth(dev, direction, C.c_double(hz)))

    lo, hi = C.c_double(), C.c_double()
    check(lib.iqnet_get_range(dev, TX, 2, C.byref(lo), C.byref(hi)))
    assert (lo.value, hi.value) == (200e3, 40e6)
    set_rate(dev, RX, 4e6)
    set_bandwidth(RX, 7e6)
    set_bandwidth(TX, 3e6)
    set_rate(dev, RX, 5e6)
    assert bandwidths() == [7e6, 3e6]  # numbers stay
    set_bandwidth(RX, 1)
    set_bandwidth(TX, 1e9)
    assert bandwidths() == [200e3, 40e6]  # limited, not refused
    set_bandwidth(RX, 0)
    assert bandwidths() == [5e6, 40e6]
    set_bandwidth(TX, -1)
    set_rate(dev, RX, 6e6)
    assert bandwidths() == [6e6, 6e6]  # one rate in the AD9361: TX follows as well
    set_rate(dev, RX, 100e3)
    assert get(lib.iqnet_get_factor, dev, RX, ctype=C.c_uint32) == 8
    assert bandwidths() == [200e3, 800e3]
    check(lib.iqnet_set_factor(dev, TX, 2))
    assert bandwidths() == [200e3, 400e3]  # the rate of TX is half of it now
    check(lib.iqnet_set_factor(dev, TX, 1))
    set_rate(dev, RX, 61.44e6)
    assert bandwidths() == [56e6, 40e6]
    set_bandwidth(RX, 2e6)
    set_bandwidth(TX, 2e6)
    set_rate(dev, RX, 5e6)
    assert bandwidths() == [2e6, 2e6]


def test_wire_auto(dev):
    def wires(rate, channels):
        set_rate(dev, RX, rate)
        check(lib.iqnet_rx_start(dev, stream(wire=WIRE_AUTO, channels=channels)))
        check(lib.iqnet_tx_start(dev, stream(wire=WIRE_AUTO, channels=channels)))
        r = rx_stats(dev).wire, tx_stats(dev).wire
        check(lib.iqnet_rx_stop(dev))
        check(lib.iqnet_tx_stop(dev, 1))
        return r

    log.clear()
    # limits with 1440 bytes: 0.99 * 1 Gbit/s * 1440 / 1522 = 29.27, 39.03 and 58.54 MSPS
    for rate, channels, wire in (
            (10e6, 1, WIRE_CS16), (29.2e6, 1, WIRE_CS16), (29.4e6, 1, WIRE_CS12),
            (39e6, 1, WIRE_CS12), (39.2e6, 1, WIRE_CS8), (58.5e6, 1, WIRE_CS8),
            (14.6e6, 3, WIRE_CS16), (14.7e6, 3, WIRE_CS12), (19.6e6, 3, WIRE_CS8)):
        assert wires(rate, channels) == (wire, wire), (rate, channels, wire)
    assert not any("do not fit" in t for _, t in log)
    # and where nothing else fits, with 1200 bytes 74.13 MSPS
    assert wires(58.6e6, 1) == (WIRE_AD6, WIRE_AD6)
    assert wires(61.44e6, 1) == (WIRE_AD6, WIRE_AD6)
    assert wires(37e6, 3) == (WIRE_AD6, WIRE_AD6)
    assert not any("do not fit" in t for _, t in log)
    assert wires(37.2e6, 3) == (WIRE_CS8, WIRE_CS8)
    assert sum(level == 4 and "do not fit" in t and "may be lost" in t for level, t in log) == 2

    r, jumbo = open_device(payload=8952)  # 30.67 MSPS
    check(r)
    set_rate(jumbo, RX, 30.6e6)
    check(lib.iqnet_rx_start(jumbo, stream(wire=WIRE_AUTO)))
    assert rx_stats(jumbo).wire == WIRE_CS16
    lib.iqnet_close(jumbo)


def test_rx_data(dev):
    """Every format and wire format: the pattern without a break, at the right speed."""
    set_rate(dev, RX, 4e6)
    for wire, period, step in ((WIRE_CS16, 4096, 1), (WIRE_CS12, 4096, 1), (WIRE_CS8, 256, 16),
                               (WIRE_AD8, 128, 1), (WIRE_AD6, 32, 1)):
        for fmt, flags, scale in ((CF32, 1, 1 / 2048), (CS16, 0, 1), (CS16, 1, 16)):
            begin = time.monotonic()
            check(lib.iqnet_rx_start(dev, stream(fmt, wire, 3, flags)))
            assert rx_stats(dev).running == 1 and rx_stats(dev).wire == wire
            a, b = (np.zeros((50000, 2), np.float32 if fmt == CF32 else np.int16)
                    for _ in range(2))
            parts = []
            while sum(map(len, parts)) < 300000:
                n = check(lib.iqnet_rx_read(dev, pointers(a, b), len(a), 20000, 2000))
                assert 20000 <= n <= len(a)
                assert (a[:n] == b[:n, ::-1]).all()
                parts.append(a[:n].copy())
            t = time.monotonic() - begin
            x = np.concatenate(parts) / scale / step
            assert 0.07 < t < 10 and (x == np.round(x)).all(), t
            assert (x[:, 0] + x[:, 1] == -1).all()
            assert (np.diff(x[:, 0]) % period == 1).all()
            assert x[0, 0] == -period / 2 and x[:, 0].max() == period / 2 - 1
            check(lib.iqnet_rx_stop(dev))
            assert rx_stats(dev).running == 0


def test_min_samples(dev):
    set_rate(dev, RX, 1e6)
    a = np.zeros((1000000, 2), np.int16)
    for wire, period, lost_n, payload, pad in (
            (WIRE_CS16, 4096, 360, 1440, 0), (WIRE_CS12, 4096, 480, 1440, 8),
            (WIRE_CS8, 256, 720, 1440, 0), (WIRE_AD8, 128, 640, 1320, 0),
            (WIRE_AD6, 32, 768, 1200, 0)):
        shift = 16 if wire == WIRE_CS8 else 1
        check(lib.iqnet_rx_start(dev, stream(CS16, wire)))
        assert 0 < check(lib.iqnet_rx_read(dev, pointers(a), len(a), 0, 1000)) < 20000
        # more than there will be: what there is at the timeout
        t = time.monotonic()
        n = check(lib.iqnet_rx_read(dev, pointers(a), len(a), 2**32 - 1, 200))
        t = time.monotonic() - t
        assert 100000 < n < 1000000 and 0.19 < t < 5, (n, t)
        n = lib.iqnet_rx_read(dev, pointers(a), 1000, 500, 1000)
        assert 500 <= n <= 1000

        # never across a gap, whatever is asked for
        for command in ("GAP 3", "SKIP 2"):
            lost = int(command.split()[1])
            before = rx_stats(dev)
            last = int(a[n - 1, 0]) // shift
            fake(command)
            for _ in range(10):
                r = lib.iqnet_rx_read(dev, pointers(a), len(a), 100000, 1000)
                if r == OVERFLOW:
                    break
                last = int(a[check(r) - 1, 0]) // shift
            s = rx_stats(dev)
            assert r == OVERFLOW, r
            assert s.gaps == before.gaps + 1 and s.last_gap == lost * lost_n, s.last_gap
            assert s.lost_bytes - before.lost_bytes == lost * payload
            assert s.lost_datagrams - before.lost_datagrams == (lost if "GAP" in command else 0)
            n = check(lib.iqnet_rx_read(dev, pointers(a), 1000, 1, 1000))
            jump = (int(a[0, 0]) // shift - last - 1 - s.last_gap) % period
            assert jump in (0, period - pad), jump  # a lost sync burst carries no samples
        check(lib.iqnet_rx_stop(dev))


def test_stop_wakes_reader(dev):
    """ctypes has released the GIL, and stop gets a read without a limit out."""
    set_rate(dev, RX, 100e3)
    check(lib.iqnet_rx_start(dev, stream(CS16)))
    a = np.zeros((10000000, 2), np.int16)
    result = []
    t = threading.Thread(
        target=lambda: result.append(lib.iqnet_rx_read(dev, pointers(a), len(a), len(a), -1)))
    t.start()
    time.sleep(0.2)
    t0 = time.monotonic()
    check(lib.iqnet_rx_stop(dev))
    t.join()
    assert time.monotonic() - t0 < 2 and 5000 < result[0] < 100000, result
    assert lib.iqnet_rx_read(dev, pointers(a), 100, 1, 0) == STREAM


def test_end_by_board(dev):
    set_rate(dev, RX, 1e6)
    a = np.zeros((100000, 2), np.float32)
    for timeout in (0, 100):
        check(lib.iqnet_rx_start(dev, stream()))
        check(lib.iqnet_tx_start(dev, stream()))
        check(lib.iqnet_rx_read(dev, pointers(a), 1000, 1000, 1000))
        check(lib.iqnet_tx_write(dev, pointers(a), 100000, 0, 1000))
        fake("HANGUP")
        for call, stats in (
                (lambda: lib.iqnet_rx_read(dev, pointers(a), 10000, 10000, timeout), rx_stats),
                (lambda: lib.iqnet_tx_write(dev, pointers(a), 10000, 0, timeout), tx_stats)):
            end = time.monotonic() + 3
            while call() != STREAM:
                assert time.monotonic() < end
            assert call() == STREAM and b"ended" in lib.iqnet_last_error()
            assert stats(dev).running == 0
        assert lib.iqnet_tx_wait_event(dev, 200) in (STREAM, -7)
        assert lib.iqnet_rx_start(dev, stream()) == BUSY
        assert lib.iqnet_tx_start(dev, stream()) == BUSY
        check(lib.iqnet_rx_stop(dev))
        check(lib.iqnet_tx_stop(dev, 0))
    check(lib.iqnet_rx_start(dev, stream()))
    check(lib.iqnet_rx_stop(dev))


def test_tx_data(dev, recorded):
    """What the board has played is what was written."""
    set_rate(dev, TX, 2e6)
    rng = np.random.default_rng(1)
    for wire, full, shift in ((WIRE_CS16, 32767, 0), (WIRE_CS12, 2047, 4), (WIRE_CS8, 127, 8)):
        for nch in (1, 2):
            x = [rng.uniform(-1, 1, (50000, 2)).astype(np.float32) for _ in range(nch)]
            # the flag is for RX only
            check(lib.iqnet_tx_start(dev, stream(CF32, wire, 2**nch - 1, 1)))
            assert tx_stats(dev).wire == wire
            n = lib.iqnet_tx_write(dev, pointers(*x), len(x[0]), END_BURST, 5000)
            assert n == len(x[0])
            check(lib.iqnet_tx_stop(dev, 0))
            played = np.fromfile(recorded, "<i2").reshape(-1, nch, 2)
            want = np.stack(x, 1) * full
            assert len(played) >= n and (played[n:] == 0).all()
            assert (np.abs(played[:n] / (1 << shift) - want) <= 0.51).all()
    assert lib.iqnet_tx_wait_event(dev, 0) == STREAM


def test_tx_adlns(dev, recorded):
    """The same for the codecs, which leave noise. A full burst and its end, both channels."""
    set_rate(dev, TX, 2e6)
    n = 50001
    t = np.arange(n)
    for wire, least in ((WIRE_AD8, 45), (WIRE_AD6, 33)):
        for nch in (1, 2):
            tones = [0.9 * np.exp(2j * np.pi * f * t) for f in (0.013, 0.31)[:nch]]
            x = [np.stack((s.real, s.imag), 1).astype(np.float32) for s in tones]
            check(lib.iqnet_tx_start(dev, stream(CF32, wire, 2**nch - 1)))
            assert tx_stats(dev).wire == wire
            assert lib.iqnet_tx_write(dev, pointers(*x), n, END_BURST, 5000) == n
            check(lib.iqnet_tx_stop(dev, 0))
            played = np.fromfile(recorded, "<i2").reshape(-1, nch, 2).astype(float)
            assert n <= len(played) < n + 6000 and np.abs(played[n + 200:]).max(initial=0) < 200
            for ch in range(nch):
                want = x[ch] * 32767.0
                snr = 10 * np.log10((want**2).sum() / ((played[:n, ch] - want)**2).sum())
                assert snr > least, (wire, nch, ch, snr)


def test_struct_size(dev):
    bad = Stream(struct_size=8)
    assert lib.iqnet_rx_start(dev, C.byref(bad)) == INVALID
    assert b"struct_size" in lib.iqnet_last_error()
    for s in (RxStats(struct_size=80), TxStats(struct_size=72)):
        f = lib.iqnet_rx_get_stats if isinstance(s, RxStats) else lib.iqnet_tx_get_stats
        assert f(dev, C.byref(s)) == INVALID
    assert lib.iqnet_rx_start(dev, stream(flags=2)) == INVALID
    assert lib.iqnet_rx_start(dev, stream(wire=6)) == INVALID

    class Newer(C.Structure):  # a program built against a later header
        _fields_ = Stream._fields_ + [("news", C.c_uint32)]

    new = Newer(struct_size=C.sizeof(Newer), news=0)
    check(lib.iqnet_rx_start(dev, C.byref(new)))
    check(lib.iqnet_rx_stop(dev))
    new.news = 1
    assert lib.iqnet_rx_start(dev, C.byref(new)) == NOT_SUPPORTED


test_open_without_radio()
test_open_writes_nothing()
test_scan()
r, device = open_device()
check(r)
test_second_program(device)
test_bandwidth(device)
test_wire_auto(device)
test_rx_data(device)
test_min_samples(device)
test_stop_wakes_reader(device)
test_end_by_board(device)
test_tx_data(device, sys.argv[2])
test_tx_adlns(device, sys.argv[2])
test_struct_size(device)
lib.iqnet_close(device)
assert any("streaming cs12" in t for _, t in log), log
print("PASS")
