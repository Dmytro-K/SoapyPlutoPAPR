# Soapy SDR module for Pluto SDR

## Installation instructions

```
git clone https://github.com/F5OEO/SoapyPlutoPAPR
cd SoapyPlutoPAPR
mkdir build
cd build
cmake ..
make
sudo make install
```

## Dependencies

- [libiio](https://github.com/analogdevicesinc/libiio)
- [libad9361](https://github.com/analogdevicesinc/libad9361-iio)
- [SoapySDR](https://github.com/pothosware/SoapySDR)
- [libuv](https://libuv.org) 1.27 or later

For Windows see [docs/windows.md](docs/windows.md).

## Layout

| Path | What it is |
|---|---|
| `PlutoSDR_*.cpp`, `SoapyPlutoSDR.hpp` | the SoapySDR module: device arguments, settings, the IIO data path |
| `iqnet/` | the core without SoapySDR: streams over UDP, sample conversion, control of the AD9361 |
| `iqnet/iqnet.h` | C interface of the core, for programs that do not use SoapySDR |
| `iqnet/iqnet_proto.h` | the protocol, a verbatim copy of the header of the kernel module |
| `cmake/` | cross build for Windows |
| `docs/windows.md` | how to build and test on Windows |
| `test/` | tests on localhost, with a software model of the board and a fake libiio |

The build makes two libraries:

- `libTezukaSupport.so`, the SoapySDR module. The core is linked into it.
- `libiqnet.so.1`, the C library. It is installed with `iqnet.h`. It loads libiio and libad9361
  when a device is opened, so it can be used without them: streaming still works, control of the
  radio does not. The environment variables `IQNET_LIBIIO` and `IQNET_LIBAD9361` name other files.
  On Windows it is `iqnet.dll`.
  `cmake -DIQNET_SHARED=OFF` leaves this library out.

## Documentation

* https://github.com/pothosware/SoapyPlutoSDR/wiki

Note that the Frequency Correction API is not implemented,
it's recommended that you adjust the `xo_correction` value with the observed PPM in the Pluto device `config.txt`.

## Tezuka device arguments

| Argument | Values | Meaning |
|---|---|---|
| `tezuka_format` | `CS16` (default), `CS12`, `CS8`, `AD8`, `AD6` | format of the samples on the wire: RX on both transports, TX over UDP (TX over IIO is always CS16). `AD8` and `AD6` (also `AD8-B32`, `AD6-B32`) are compressed with ADLNS in the FPGA; they need `tezuka_transport=udp`, `tezuka_udp_path=pl` and a bitstream with the codec |
| `tezuka_transport` | `iio` (default), `udp` | RX data path: libiio buffer, or UDP from the board's iqnet service |
| `tezuka_tx_transport` | `iio`, `udp` | TX data path: libiio buffer, or UDP straight into the FPGA. Default: `udp` with `tezuka_transport=udp,tezuka_udp_path=pl`, otherwise `iio` |
| `tezuka_udp_path` | `kernel` (default), `pl` | RX sender on the board: `iqnet.ko` (IIO DMA blocks over the Linux network stack), or the streamer in the bitstream |
| `decimation` | `1` (default), `2`, `4`, `8` | RX decimation in the FPGA, needs `tezuka_udp_path=pl` |
| `interpolation` | `1` (default), `2`, `4`, `8` | TX interpolation in the FPGA, needs the UDP TX transport |
| `tezuka_udp_payload` | bytes, default 1440 | IQ bytes per datagram in both directions, a multiple of 24: up to 1440 with `tezuka_udp_path=kernel`, otherwise up to 8952. Two-channel CS12 needs a multiple of 48, AD8 of 264 (default 1320), AD6 of 600 (default 1200); other values are rounded down |
| `tezuka_tx_start_level` | bytes, default half of the FIFO (128 KiB) | TX data the board collects before it starts to play; less means less latency and less protection from underflows. A value above the data the host keeps in flight (256 KiB less two datagrams, at most 1000 datagrams) is refused |
| `tezuka_udp_port` | default `30432` | local UDP port the board sends RX data to |
| `tezuka_udp_host` | IPv4 / hostname | board address; default: host of `uri=ip:...`, `hostname=`, or the address libiio resolved |
| `tezuka_udp_ctrl_port` | default `30433` | TCP control port of the board |
| `tezuka_udp_rcvbuf` | bytes, default 32 MiB | socket receive buffer (Linux: needs `net.core.rmem_max` at least this big, or CAP_NET_ADMIN), and size of the ring in the process (at least 1 MiB). The reader may be late by what the ring holds |
| `tezuka_udp_blocks`, `tezuka_udp_block_size`, `tezuka_udp_gso` | integers (blocks 1..64, block_size a multiple of the payload up to 16 MiB, gso 0..44) | `tezuka_udp_path=kernel` only, passed to the board as `START ... blocks= block_size= gso=` |

A search (`SoapySDRUtil --find`, the device list of a program) shows a board with the FPGA streamer
twice: once for libiio, and once as "UDP: ...", with `tezuka_transport=udp` and
`tezuka_udp_path=pl` set. For that the search connects to TCP port 30433 of every device found on the
network, for at most a second. The search does not ask if it is given one of these two arguments.

Everything over the FPGA streamer, in both directions, on one line:

```
SoapySDRUtil --args="driver=tezuka,hostname=192.168.1.20,tezuka_transport=udp,tezuka_udp_path=pl,tezuka_format=CS12" --rate=10e6 --direction=RX
SoapySDRUtil --args="driver=tezuka,hostname=192.168.1.20,tezuka_transport=udp,tezuka_udp_path=pl,tezuka_format=CS12" --rate=10e6 --direction=TX
SoapySDRUtil --args="driver=tezuka,hostname=192.168.1.20,tezuka_transport=udp,tezuka_udp_path=pl,tezuka_format=CS8,decimation=8" --rate=1e6 --channels=0,1 --direction=RX
sudo sysctl -w net.core.rmem_max=33554432
```

Only the IQ data moves to UDP (see `iqnet/iqnet_proto.h`); AD9361 control (frequency, gain, sample
rate) stays on libiio. The host connects to TCP port 30433 of the board on `activateStream()`,
once per direction, and closes the connection on `deactivateStream()`. `readStream()`,
`writeStream()` and `readStreamStatus()` may run in different threads at the same time, and
`deactivateStream()` interrupts a call that is blocked.

### Formats and channels

Every host format (`CF32`, `CS16`, `CS12`, `CS8`) works with every wire format, for channel 0,
channel 1 or both. There is one stream per direction: for both channels pass `{0, 1}` to one
`setupStream()`. A second `setupStream()` without `closeStream()` throws. Samples are converted on
the host:

| | RX | TX |
|---|---|---|
| `CF32` | full scale 1.0 | full scale 1.0, anything beyond saturates |
| `CS16` | 12 bit, LSB aligned, full scale 2048 | MSB aligned, full scale 32767 |
| `CS12` | full scale 2047 | full scale 2047 |
| `CS8` | full scale 127 | full scale 127 |

The scale does not depend on the wire format. (Before, `CS16` on an RX stream with
`tezuka_format=CS8` was scaled to 32768.) TX samples are rounded when the wire format has fewer
bits. A CS12 RX stream begins with the first sync burst, up to 262144 samples after the start.

The wire format sets the highest sample rate a 1 Gbit/s link can carry. Calculated from the
frame sizes, MSPS per channel:

| `tezuka_format` | 1 channel, payload 1440 | 1 channel, payload 8952 | 2 channels, 1440 | 2 channels, 8952 |
|---|---|---|---|---|
| `CS16` | 29.5 | 30.9 | 14.7 | 15.4 |
| `CS12` | 39.4 | 41.2 | 19.7 | 20.6 |
| `CS8` | 59.1 | 61.9 | 29.5 | 30.9 |
| `AD8` | 57.1 | 60.0 | 28.5 | 30.0 |
| `AD6` | 74.9 | 79.2 | 37.4 | 39.6 |

One channel ends at 61.44 MSPS, the limit of the AD9361.

`tezuka_udp_payload` above 1440 makes jumbo frames (8952 B payload = 9000 B IP packet): the host
interface needs MTU 9000 (`sudo ip link set dev <iface> mtu 9000`), and so does every switch
between the host and the board, otherwise the frames are dropped.

### Sample rate, decimation and interpolation

`setSampleRate()` sets the rate on the host. With a factor the AD9361 runs at
`rate x decimation` (or `interpolation`), and the filters in the FPGA do the rest. The factor is a
device argument and a setting of each direction:

```cpp
device->writeSetting(SOAPY_SDR_RX, 0, "decimation", "8");
device->writeSetting(SOAPY_SDR_TX, 0, "interpolation", "8");
device->setSampleRate(SOAPY_SDR_RX, 0, 1e6);  // the AD9361 runs at 8 MSPS
```

- Both channels of a direction share the factor. It cannot be changed while the stream of that
  direction is active; `writeSetting()` throws then.
- Changing the factor keeps the rate requested with `setSampleRate()` and reprograms the AD9361.
  If the AD9361 cannot run at the result, it stays as it is, a warning is logged, and
  `setSampleRate()` has to be called again. So to change both, set the factor first, then the rate.
- A rate that needs more than 61.44 MSPS, or less than 25/48 MSPS, in the AD9361 is rejected with
  an exception. `getSampleRateRange()` and `listSampleRates()` take the factor into account.
- The AD9361 has one sample rate for RX and TX. Setting one direction changes the other;
  `getSampleRate()` returns the real rate, and a warning is logged if it is no longer the
  requested one.
- The x8 decimation and interpolation of older bitstreams is still used for rates below
  25/48 MSPS if the kernel offers it.

If the firmware of the board lacks a feature (TX over UDP, two channels, the factor), opening the
device or `setupStream()` fails with a message that says so. Boards without the `CAPS` command
still stream channel 0 over UDP as before. The board serves four control connections at a time; if
all are taken, the error says so and the next call asks again.

### Bandwidth

`setBandwidth()` sets the analog filter of the AD9361. A value it does not offer is limited to the
nearest one (200 kHz to 56 MHz for RX, to 40 MHz for TX). With 0 the bandwidth follows the sample
rate of this direction, also after later changes of the rate, until a number is set.

### RX over UDP

Lost data is reported once per gap as `SOAPY_SDR_OVERFLOW`, whether datagrams were lost in the
network / socket buffer or the board skipped samples (an offset jump in the iqnet header). A
datagram with `seq == 0 && offset == 0` in the middle of a stream means the board started a new
stream: it is reported as an overflow and the decoder starts over. Only datagrams from the board
address are accepted.

A thread of the module takes the datagrams from the system. Where the system can do it (Linux:
UDP_GRO and UDP_SEGMENT, Windows: URO and USO), many datagrams are handed over in one piece, in
both directions. The environment variable `IQNET_UDP_OFFLOAD=0` turns this off. Try it if a network
driver loses or corrupts data.

### TX over UDP

The FPGA takes the datagrams off the network before Linux sees them and buffers them in a 256 KiB
FIFO. `writeStream()` waits up to `timeoutUs` for room in it, so it runs at the sample rate; it
returns the number of samples taken, or `SOAPY_SDR_TIMEOUT`.

- `SOAPY_SDR_END_BURST` ends a transmission: the last datagram is filled up with zeros, and
  running dry after it is not an underflow. `writeStream()` with this flag and 0 samples ends a
  burst whose data has been written already. Without the flag up to one datagram of samples stays on the
  host until more come.
- `deactivateStream()` waits until a burst closed this way has been played. Without end-of-burst
  it stops at once and discards what is in the FIFO.
- `readStreamStatus()` returns `SOAPY_SDR_UNDERFLOW` once per underflow, otherwise
  `SOAPY_SDR_TIMEOUT`.
- Lost datagrams are played as zeros of the same length. The counters of the board are logged
  when the stream stops.
- The link has to run at 1 Gbit/s.

### TX over IIO

`SOAPY_SDR_END_BURST` and `deactivateStream()` pad the current buffer with zeros and push it. The
buffer is 1.25 MiB; the stream argument `bufflen` sets another size in samples.
`readStreamStatus()` is not supported on this path.

## Tests

The streaming code is tested on localhost against a software model of the board and a fake
libiio, without hardware:

```
cmake -S . -B build -DTEZUKA_BUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
build/test/tezuka_bench
```

`tezuka_bench` prints the throughput of the sample conversion and of `writeStream()`.
`iqnet_net_probe` shows what the network code can do on this computer at the full rate of 1 Gbit/s.

`fake_board_server` is the model of the board as a program. It runs a command, for example a test
of a program that uses `libiqnet`, and tells it the port of the board in `IQNET_TEST_PORT`:

```
export IQNET_LIBIIO=$PWD/build/test/libfake_iio.so IQNET_LIBAD9361=$PWD/build/test/libfake_iio.so
build/test/fake_board_server --tx-file played.iq --rx-gap 1000:2 -- my_test
```

RX is a sawtooth or a tone at the sample rate that was set, TX is played at this rate and can be
written to a file, and faults can be caused at any time. `fake_board_server --help` lists
everything.

## PothosSDR

Note that installation with PothosSDR is optional as "PlutoSDR SoapySDR binding (experimental)" and not selected by default.

This is due to possible problems with other libusb devices,
see [#24](https://github.com/pothosware/SoapyPlutoSDR/issues/24)
and [libiio#586](https://github.com/analogdevicesinc/libiio/issues/586)

## Licensing information

GNU LESSER GENERAL PUBLIC LICENSE Version 2.1, February 1999, for the SoapySDR module as a whole.
The files in `iqnet/` and `test/`, and other files that say `SPDX-License-Identifier: MIT`, are
under the MIT license.
