/* SPDX-License-Identifier: MIT */
/*
 * iqnet: C interface to the pluto-direct transceiver (PlutoSky R2, AD9361).
 *
 * I/Q goes over UDP straight between this computer and the FPGA, see iqnet_proto.h. The
 * AD9361 itself (frequency, gain, rate) is controlled through libiio, which is loaded at run
 * time: without it the library still streams, see IQNET_OPEN_NO_RADIO.
 *
 * Rules
 *   - Functions return IQNET_OK or a count (>= 0), or a negative IQNET_ERR_*. The text of the
 *     last error of the calling thread is in iqnet_last_error(). IQNET_ERR_TIMEOUT, _OVERFLOW
 *     and _UNDERFLOW are events of a running stream and leave no text there.
 *   - Every struct begins with struct_size. Set it to sizeof(the struct) and everything that is
 *     not used to 0, which always means "default". Members are only ever added at the end, so a
 *     program and a library of different versions understand each other.
 *   - A device may be used from several threads at the same time: one reader of RX, one writer of
 *     TX, and any of them for control and stop. stop wakes a blocked read or write, but if the
 *     board does not answer, this read or write may return only together with stop, whatever its
 *     timeout is. Only iqnet_close() must be the last call.
 *   - No exceptions, FILE or memory cross the interface: what the library allocates, the library
 *     frees. So the caller may use another compiler and another C runtime.
 *   - Blocking calls must not be made on a GUI thread: open, scan, start, stop and close take
 *     seconds if the board does not answer. For stop and close this is about 1 s per stream, and
 *     more with radio control, as libiio has a timeout of its own.
 *   - If the board ends a stream (its service stops, the cable is pulled out, the control
 *     connection breaks), reading returns what has arrived, and then every read or write returns
 *     IQNET_ERR_STREAM. The stream still counts as started: call iqnet_rx_stop() or
 *     iqnet_tx_stop() before it can be started again.
 */
#ifndef IQNET_H
#define IQNET_H

#include <stdint.h>

#if defined(_WIN32) && defined(IQNET_BUILD)
#define IQNET_API __declspec(dllexport)
#elif defined(IQNET_BUILD)
#define IQNET_API __attribute__((visibility("default")))
#elif defined(_WIN32) && !defined(IQNET_STATIC)
#define IQNET_API __declspec(dllimport)
#else
#define IQNET_API
#endif

/* Matters on 32 bit Windows only; everywhere else there is one calling convention. */
#if defined(_WIN32)
#define IQNET_CALL __cdecl
#else
#define IQNET_CALL
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* ------------------------------------------------------------------ version, errors, log */

#define IQNET_API_VERSION 1 /* grows when something is added; nothing is ever removed */

/** IQNET_API_VERSION of the library that is loaded. */
IQNET_API uint32_t IQNET_CALL iqnet_api_version(void);

#define IQNET_OK 0
/* -1 to -7 have the values of the SOAPY_SDR_* errors */
#define IQNET_ERR_TIMEOUT (-1)       /* nothing in the given time; not a fault */
#define IQNET_ERR_STREAM (-2)        /* the stream is not running, or the board ended it */
#define IQNET_ERR_OVERFLOW (-4)      /* RX data was lost here; go on reading */
#define IQNET_ERR_NOT_SUPPORTED (-5) /* this board, firmware or open mode cannot do it */
#define IQNET_ERR_UNDERFLOW (-7)     /* the board ran out of TX data */
#define IQNET_ERR_INVALID (-20)      /* argument out of range */
#define IQNET_ERR_CONNECT (-21)      /* no connection to iqnetd or iiod of the board */
#define IQNET_ERR_BOARD (-22)        /* the board refused the request */
#define IQNET_ERR_BUSY (-23)         /* started already, here or by another program, or the local
                                        UDP port is in use */
#define IQNET_ERR_NO_LIBIIO (-24)    /* libiio 0.x is not installed */
#define IQNET_ERR_RADIO (-25)        /* reading or writing an AD9361 setting failed */
#define IQNET_ERR_INTERNAL (-99)

/** Short fixed name of an error code. */
IQNET_API const char *IQNET_CALL iqnet_strerror(int error);

/** Text of the last error in this thread, "" if there was none. Valid until the next call. */
IQNET_API const char *IQNET_CALL iqnet_last_error(void);

/* the values of SoapySDR and of syslog */
#define IQNET_LOG_ERROR 3
#define IQNET_LOG_WARNING 4
#define IQNET_LOG_INFO 6
#define IQNET_LOG_DEBUG 7

/**
 * Called from any thread, one call at a time. Must not call the library.
 * @param text one line without a newline, UTF-8, valid during the call only
 */
typedef void(IQNET_CALL *iqnet_log_fn)(int level, const char *text, void *user);

/**
 * Where messages go. Without it warnings and errors go to stderr.
 * @param level the least important level that is reported; 0 = nothing
 * @param fn NULL = stderr
 * After the return the previous function is not called any more.
 */
IQNET_API void IQNET_CALL iqnet_set_log(int level, iqnet_log_fn fn, void *user);

/* ------------------------------------------------------------------ finding and opening */

typedef struct iqnet_device iqnet_device;
typedef struct iqnet_scan iqnet_scan;

typedef struct iqnet_device_info
{
    uint32_t struct_size;
    uint32_t reserved;
    char uri[128];   /* for iqnet_config.uri */
    char host[64];   /* address, for iqnet_config.host */
    char label[160]; /* for people */
} iqnet_device_info;

/**
 * Look for boards in the local network (mDNS, through libiio); takes a second or more.
 * @return number of boards, or an error if the search was not possible: IQNET_ERR_RADIO, or
 *         IQNET_ERR_NOT_SUPPORTED if libiio was built without it. *scan has to be freed unless
 *         this is an error.
 */
IQNET_API int IQNET_CALL iqnet_scan_create(iqnet_scan **scan);
IQNET_API int IQNET_CALL iqnet_scan_get(const iqnet_scan *scan, uint32_t index,
                                        iqnet_device_info *info);
IQNET_API void IQNET_CALL iqnet_scan_free(iqnet_scan *scan);

#define IQNET_OPEN_NO_RADIO 1u       /* only stream: no libiio, the radio stays as it is */
#define IQNET_OPEN_RADIO_OPTIONAL 2u /* as NO_RADIO if libiio is missing or iiod not there */
#define IQNET_OPEN_RX_ANY_PORT 4u    /* let the system choose rx_port */

typedef struct iqnet_config
{
    uint32_t struct_size;
    uint32_t flags;          /* IQNET_OPEN_* */
    const char *uri;         /* libiio URI; NULL = "ip:" + host */
    const char *host;        /* address or name of the board; NULL = taken from uri */
    uint32_t ctrl_port;      /* TCP port of iqnetd; 0 = 30433 */
    uint32_t rx_port;        /* local UDP port of the RX data; 0 = 30432 */
    uint32_t payload;        /* I/Q bytes per datagram, multiple of 24, at most 8952; 0 = 1440 */
    uint32_t rcvbuf;         /* receive buffer asked from the system, bytes; 0 = 32 MiB */
    uint32_t tx_start_level; /* bytes in the FIFO before TX starts; 0 = half of it */
    uint32_t connect_timeout_ms; /* the longest wait for iqnetd of the board; 0 = 3000 */
} iqnet_config;

/**
 * Connect to the board and read its capabilities. The streams are off.
 *
 * The control service of the board is asked first, so a wrong address fails with
 * IQNET_ERR_CONNECT after connect_timeout_ms (looking up a host name may take longer). libiio is
 * used only after the board has answered, unless neither host nor uri tells its address.
 *
 * Nothing is written to the radio, as another program may be using it: frequency, gain, gain
 * control, bandwidth and rate stay what they are until they are set.
 */
IQNET_API int IQNET_CALL iqnet_open(const iqnet_config *config, iqnet_device **device);

/** Stop everything and free the device. NULL is allowed. */
IQNET_API void IQNET_CALL iqnet_close(iqnet_device *device);

typedef struct iqnet_caps
{
    uint32_t struct_size;
    uint32_t radio;      /* 1: frequency, gain and rate can be set */
    uint32_t rx;         /* 1: the FPGA sends RX data */
    uint32_t tx;         /* 1: the FPGA takes TX data */
    uint32_t max_decim;  /* 1 = no decimation in the FPGA */
    uint32_t max_interp; /* 1 = no interpolation in the FPGA */
    uint32_t channels;   /* per direction, 1 or 2 */
    uint32_t adlns;      /* 1: it can do IQNET_WIRE_AD8 and IQNET_WIRE_AD6 */
} iqnet_caps;

IQNET_API int IQNET_CALL iqnet_get_caps(iqnet_device *device, iqnet_caps *caps);

/* ------------------------------------------------------------------ radio */

/* direction; the values of SOAPY_SDR_TX and SOAPY_SDR_RX */
#define IQNET_TX 0
#define IQNET_RX 1

/** Centre frequency, Hz. Both channels of a direction share it. */
IQNET_API int IQNET_CALL iqnet_set_frequency(iqnet_device *device, int direction, double hz);
IQNET_API int IQNET_CALL iqnet_get_frequency(iqnet_device *device, int direction, double *hz);

/**
 * Gain, dB. RX: 0 to 71. TX: 0 to 89, where 89 is full power (no attenuation).
 * @param channel 0 or 1
 */
IQNET_API int IQNET_CALL iqnet_set_gain(iqnet_device *device, int direction, int channel,
                                        double db);
IQNET_API int IQNET_CALL iqnet_get_gain(iqnet_device *device, int direction, int channel,
                                        double *db);

/* RX gain control */
#define IQNET_AGC_OFF 0 /* iqnet_set_gain() counts */
#define IQNET_AGC_SLOW 1
#define IQNET_AGC_FAST 2
#define IQNET_AGC_HYBRID 3
IQNET_API int IQNET_CALL iqnet_set_agc(iqnet_device *device, int channel, int mode);
/** Reads the mode from the AD9361. */
IQNET_API int IQNET_CALL iqnet_get_agc(iqnet_device *device, int channel, int *mode);

/**
 * Analog bandwidth, Hz, limited to what the AD9361 offers (IQNET_RANGE_BANDWIDTH).
 * @param hz 0 or less = automatic: the bandwidth follows the rate of this direction, now and
 *           after every change of the rate, until a number is set. Not the state after
 *           iqnet_open(), which changes nothing.
 */
IQNET_API int IQNET_CALL iqnet_set_bandwidth(iqnet_device *device, int direction, double hz);
IQNET_API int IQNET_CALL iqnet_get_bandwidth(iqnet_device *device, int direction, double *hz);

/**
 * Samples per second on this computer. The AD9361 runs at rate * factor, which has to be
 * between 520833 (2083333 without libad9361) and 61440000, and it has one rate for both
 * directions: setting one changes the other. Read it back.
 */
IQNET_API int IQNET_CALL iqnet_set_rate(iqnet_device *device, int direction, double rate);
IQNET_API int IQNET_CALL iqnet_get_rate(iqnet_device *device, int direction, double *rate);

/**
 * Decimation (RX) or interpolation (TX) in the FPGA: 1, 2, 4 or 8. Keeps the last rate if it can.
 * IQNET_ERR_BUSY while the stream of this direction is on. To change both, set the factor first.
 */
IQNET_API int IQNET_CALL iqnet_set_factor(iqnet_device *device, int direction, uint32_t factor);
IQNET_API int IQNET_CALL iqnet_get_factor(iqnet_device *device, int direction, uint32_t *factor);

/**
 * Set the rate together with the smallest factor the AD9361 can do it with. While the stream of
 * this direction is on the factor stays and this is iqnet_set_rate().
 */
IQNET_API int IQNET_CALL iqnet_set_rate_auto(iqnet_device *device, int direction, double rate);

#define IQNET_RANGE_FREQUENCY 0
#define IQNET_RANGE_GAIN 1
#define IQNET_RANGE_BANDWIDTH 2
#define IQNET_RANGE_RATE 3      /* with the factor that is set */
#define IQNET_RANGE_RATE_AUTO 4 /* for iqnet_set_rate_auto() */
IQNET_API int IQNET_CALL iqnet_get_range(iqnet_device *device, int direction, int what,
                                         double *min, double *max);

/* ------------------------------------------------------------------ streams */

/* Samples in the memory of the caller: pairs I, Q. Full scale (RX / TX):
 *   CF32  float    1.0 / 1.0
 *   CS16  int16    2047 / 32767: RX has 12 bit in the low end, TX uses all 16
 *   CS12  3 bytes  2047 / 2047: I[7:0], Q[3:0] I[11:8], Q[11:4]
 *   CS8   int8     127 / 127                                                  */
#define IQNET_FORMAT_CF32 0
#define IQNET_FORMAT_CS16 1
#define IQNET_FORMAT_CS12 2
#define IQNET_FORMAT_CS8 3

/* Samples in the network: 4, 3 or 2 bytes. At 1 Gbit/s and one channel about 29, 39 or 59 MSPS,
 * half of it with two channels. */
#define IQNET_WIRE_CS16 0
#define IQNET_WIRE_CS12 1
#define IQNET_WIRE_CS8 2
/* The first of CS16, CS12 and CS8 that fits 1 Gbit/s at the rate, channels and payload of the
 * start. If none does: AD6 if it fits and the board has it, otherwise CS8 and a warning. CS16
 * without radio control. It stays until the stream is stopped, also if the rate is changed.
 * iqnet_rx_stats.wire tells which one it is. */
#define IQNET_WIRE_AUTO 3
/* Compressed with ADLNS8-B32 (2.06 bytes, about 56 MSPS, less noise than CS8) and ADLNS6-B32
 * (1.56 bytes, about 74 MSPS, more noise than CS8 with most signals). Only if iqnet_caps.adlns. */
#define IQNET_WIRE_AD8 4
#define IQNET_WIRE_AD6 5

#define IQNET_CHANNEL_A 1u
#define IQNET_CHANNEL_B 2u
#define IQNET_CHANNEL_AB 3u

/* RX in CS16 uses the whole int16 (full scale 2047 * 16), so RX and TX have the same scale.
 * Ignored with other formats and in TX. */
#define IQNET_STREAM_CS16_FULL 1u

typedef struct iqnet_stream_config
{
    uint32_t struct_size;
    uint32_t format;   /* IQNET_FORMAT_* */
    uint32_t wire;     /* IQNET_WIRE_* */
    uint32_t channels; /* IQNET_CHANNEL_*; 0 = A */
    uint32_t flags;    /* IQNET_STREAM_* */
    uint32_t reserved;
} iqnet_stream_config;

/**
 * Start RX. Selects the RF port of the board (A_BALANCED) and turns the local oscillator on. If
 * this fails, the oscillator is as before; with IQNET_ERR_BUSY it stays on for the other program.
 * @param config NULL = CF32, wire CS16, channel A
 */
IQNET_API int IQNET_CALL iqnet_rx_start(iqnet_device *device, const iqnet_stream_config *config);

/**
 * Take samples. Waits until min_samples are there, then returns them and what else has arrived.
 * After timeout_ms it returns what there is.
 *
 * It never reads across lost data: the samples from before the gap are returned first, even if
 * they are fewer than min_samples, and the next call returns IQNET_ERR_OVERFLOW.
 * iqnet_rx_stats.last_gap then tells how many samples are missing.
 *
 * @param buffers one pointer per channel, A before B
 * @param samples room in every buffer
 * @param min_samples 0 = 1; at most samples
 * @param timeout_ms 0 = do not wait, negative = no limit
 * @return samples per channel; IQNET_ERR_TIMEOUT if there was none; IQNET_ERR_OVERFLOW once for
 *         every gap; IQNET_ERR_STREAM if RX is not running or the board has ended it
 */
IQNET_API int IQNET_CALL iqnet_rx_read(iqnet_device *device, void *const *buffers,
                                       uint32_t samples, uint32_t min_samples,
                                       int32_t timeout_ms);

/** Stop RX and turn its local oscillator off. No error if it is not running. */
IQNET_API int IQNET_CALL iqnet_rx_stop(iqnet_device *device);

typedef struct iqnet_rx_stats
{
    uint32_t struct_size;
    uint32_t running; /* 1 from start until stop or until the board ends the stream */
    uint64_t datagrams;
    uint64_t bytes;           /* I/Q */
    uint64_t gaps;            /* places with lost data */
    uint64_t lost_datagrams;  /* in the network or in the socket buffer */
    uint64_t lost_bytes;      /* all together */
    uint64_t board_lost_bytes; /* of them by the board: the rate is too high for the link */
    uint64_t last_gap;        /* samples per channel lost before the last IQNET_ERR_OVERFLOW;
                                 0 = unknown */
    uint64_t late;            /* datagrams that came too late */
    uint64_t bad;             /* datagrams that are not ours */
    uint32_t wire;            /* IQNET_WIRE_*, the format in use */
    uint32_t reserved;
} iqnet_rx_stats;

/** Counters since the last start; everything is 0 after a stop. */
IQNET_API int IQNET_CALL iqnet_rx_get_stats(iqnet_device *device, iqnet_rx_stats *stats);

/**
 * Start TX. Selects the RF port of the board (A) and turns the local oscillator on: the board
 * radiates its leakage from here on. After an error as with iqnet_rx_start().
 * @param config NULL = CF32, wire CS16, channel A
 */
IQNET_API int IQNET_CALL iqnet_tx_start(iqnet_device *device, const iqnet_stream_config *config);

#define IQNET_TX_END_BURST 1u /* last samples of a transmission: they are played without delay */

/**
 * Send samples. The clock of the AD9361 sets the speed: the call waits while the board has no
 * room.
 * The samples are always taken before the return, none is kept as a pointer.
 * @param samples may be 0 with IQNET_TX_END_BURST
 * @return samples taken per channel, less than asked for after timeout_ms; IQNET_ERR_TIMEOUT if
 *         none was. END_BURST counts only if all were taken.
 */
IQNET_API int IQNET_CALL iqnet_tx_write(iqnet_device *device, const void *const *buffers,
                                        uint32_t samples, uint32_t flags, int32_t timeout_ms);

/**
 * @return IQNET_ERR_UNDERFLOW once per underflow, IQNET_ERR_TIMEOUT if there was none,
 *         IQNET_ERR_STREAM if TX is not running or the board has ended it
 */
IQNET_API int IQNET_CALL iqnet_tx_wait_event(iqnet_device *device, int32_t timeout_ms);

#define IQNET_TX_STOP_NOW 1u /* do not let a finished burst play to its end */

/** Stop TX and turn its local oscillator off. No error if it is not running. */
IQNET_API int IQNET_CALL iqnet_tx_stop(iqnet_device *device, uint32_t flags);

typedef struct iqnet_tx_stats
{
    uint32_t struct_size;
    uint32_t running; /* 1 from start until stop or until the board ends the stream */
    uint64_t datagrams;
    uint64_t sent;     /* I/Q bytes handed to the network */
    uint64_t consumed; /* of them played by the board, as far as it has reported */
    uint64_t underflows;
    /* datagrams the board missed, got too late, had no room for, or could not read */
    uint64_t gaps;
    uint64_t late;
    uint64_t drops;
    uint64_t bad;
    uint32_t wire; /* IQNET_WIRE_*, the format in use */
    uint32_t reserved;
} iqnet_tx_stats;

/**
 * Counters since the last start. After iqnet_tx_stop() they stay, with running 0, until the next
 * start: the final ones, including what the board reports at the stop. Before any start
 * everything is 0.
 */
IQNET_API int IQNET_CALL iqnet_tx_get_stats(iqnet_device *device, iqnet_tx_stats *stats);

/**
 * Samples per channel in one transfer from or to the system: a good size for the buffers of
 * iqnet_rx_read() and iqnet_tx_write(). Multiples of it are as good.
 */
IQNET_API int IQNET_CALL iqnet_get_block(iqnet_device *device, int direction);

#ifdef __cplusplus
}
#endif

#endif /* IQNET_H */
