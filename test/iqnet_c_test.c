/* SPDX-License-Identifier: MIT */
/* The C interface from plain C: types, linkage, errors, one RX and one TX stream. */
#include "iqnet.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static int failures;

#define CHECK(cond)                                                                               \
    do                                                                                            \
    {                                                                                             \
        if (!(cond))                                                                              \
        {                                                                                         \
            failures++;                                                                           \
            fprintf(stderr, "FAIL %s:%d %s (%s)\n", __FILE__, __LINE__, #cond,                    \
                    iqnet_last_error());                                                          \
        }                                                                                         \
    } while (0)

static void IQNET_CALL on_log(int level, const char *text, void *user)
{
    (void)level;
    (void)text;
    ++*(int *)user;
}

int main(void)
{
    static float samples[2 * 100000];
    static int16_t full[2 * 1000];
    void *buffers[2] = {samples, NULL};
    void *full_buffers[2] = {full, NULL};
    iqnet_device *dev = NULL;
    iqnet_config config = {0};
    iqnet_caps caps = {0};
    iqnet_stream_config stream = {0};
    iqnet_rx_stats stats = {0};
    iqnet_tx_stats tx_stats = {0};
    iqnet_scan *scan = NULL;
    iqnet_device_info info = {0};
    double v = 0.0, min = 0.0, max = 0.0;
    uint32_t factor = 0;
    int messages = 0, got = 0, r = 0, mode = -1;

    CHECK(iqnet_api_version() == IQNET_API_VERSION);
    /* the layout of version 1 is fixed */
    CHECK(sizeof(config) == 32 + 2 * sizeof(void *) && sizeof(caps) == 32 &&
          sizeof(stream) == 24 && sizeof(info) == 360 && sizeof(stats) == 88 &&
          sizeof(tx_stats) == 80);
    iqnet_set_log(IQNET_LOG_DEBUG, on_log, &messages);

    CHECK(iqnet_scan_create(&scan) == 1);
    info.struct_size = sizeof(info);
    CHECK(iqnet_scan_get(scan, 0, &info) == IQNET_OK && strcmp(info.host, "127.0.0.1") == 0);
    CHECK(iqnet_scan_get(scan, 1, &info) == IQNET_ERR_INVALID);
    iqnet_scan_free(scan);

    config.host = "127.0.0.1";
    config.ctrl_port = (uint32_t)atoi(getenv("IQNET_TEST_PORT"));
    config.flags = IQNET_OPEN_RX_ANY_PORT;
    config.connect_timeout_ms = 5000;
    CHECK(iqnet_open(&config, &dev) == IQNET_ERR_INVALID); /* no struct_size */
    config.struct_size = sizeof(config);
    CHECK(iqnet_open(&config, &dev) == IQNET_OK);
    caps.struct_size = sizeof(caps);
    CHECK(iqnet_get_caps(dev, &caps) == IQNET_OK && caps.radio && caps.rx && caps.tx &&
          caps.max_decim == 8 && caps.channels == 2 && caps.adlns);

    /* opening has changed nothing: this is what the fake AD9361 begins with */
    CHECK(iqnet_get_agc(dev, 0, &mode) == IQNET_OK && mode == IQNET_AGC_SLOW);
    CHECK(iqnet_get_bandwidth(dev, IQNET_RX, &v) == IQNET_OK && v == 18e6);
    CHECK(iqnet_set_agc(dev, 0, IQNET_AGC_OFF) == IQNET_OK);
    CHECK(iqnet_get_agc(dev, 0, &mode) == IQNET_OK && mode == IQNET_AGC_OFF);

    CHECK(iqnet_set_frequency(dev, IQNET_RX, 433.92e6) == IQNET_OK);
    CHECK(iqnet_get_frequency(dev, IQNET_RX, &v) == IQNET_OK && v == 433.92e6);
    CHECK(iqnet_set_gain(dev, IQNET_TX, 1, 50) == IQNET_OK);
    CHECK(iqnet_get_gain(dev, IQNET_TX, 1, &v) == IQNET_OK && v == 50);
    CHECK(iqnet_set_gain(dev, IQNET_TX, 2, 50) == IQNET_ERR_INVALID);
    CHECK(iqnet_set_rate_auto(dev, IQNET_RX, 100e3) == IQNET_OK);
    CHECK(iqnet_get_factor(dev, IQNET_RX, &factor) == IQNET_OK && factor == 8);
    CHECK(iqnet_get_rate(dev, IQNET_RX, &v) == IQNET_OK && v == 100e3);
    CHECK(iqnet_set_rate_auto(dev, IQNET_RX, 10e6) == IQNET_OK);
    CHECK(iqnet_get_factor(dev, IQNET_RX, &factor) == IQNET_OK && factor == 1);
    CHECK(iqnet_get_range(dev, IQNET_RX, IQNET_RANGE_RATE_AUTO, &min, &max) == IQNET_OK &&
          (int)min == 65104 && max == 61.44e6);
    CHECK(iqnet_set_rate(dev, IQNET_RX, 70e6) == IQNET_ERR_INVALID);
    CHECK(iqnet_set_bandwidth(dev, IQNET_RX, 0) == IQNET_OK);
    CHECK(iqnet_get_bandwidth(dev, IQNET_RX, &v) == IQNET_OK && v == 10e6);
    CHECK(iqnet_set_rate(dev, IQNET_RX, 8e6) == IQNET_OK);
    CHECK(iqnet_get_bandwidth(dev, IQNET_RX, &v) == IQNET_OK && v == 8e6);
    CHECK(iqnet_set_bandwidth(dev, IQNET_RX, 1e9) == IQNET_OK);
    CHECK(iqnet_get_bandwidth(dev, IQNET_RX, &v) == IQNET_OK && v == 56e6);

    stream.struct_size = sizeof(stream);
    stream.format = IQNET_FORMAT_CF32;
    stream.wire = IQNET_WIRE_CS12;
    CHECK(iqnet_rx_read(dev, buffers, 1000, 0, 0) == IQNET_ERR_STREAM);
    CHECK(iqnet_rx_start(dev, &stream) == IQNET_OK);
    CHECK(iqnet_rx_start(dev, &stream) == IQNET_ERR_BUSY);
    CHECK(iqnet_set_factor(dev, IQNET_RX, 2) == IQNET_ERR_BUSY);
    while (got < 200000 && (r = iqnet_rx_read(dev, buffers, 100000, 50000, 2000)) >= 50000)
        got += r;
    CHECK(got >= 200000);
    stats.struct_size = sizeof(stats);
    CHECK(iqnet_rx_get_stats(dev, &stats) == IQNET_OK && stats.gaps == 0 && stats.running &&
          stats.wire == IQNET_WIRE_CS12);
    CHECK(iqnet_rx_stop(dev) == IQNET_OK && iqnet_rx_stop(dev) == IQNET_OK);

    stream.format = IQNET_FORMAT_CS16;
    stream.wire = IQNET_WIRE_AUTO;
    stream.flags = IQNET_STREAM_CS16_FULL;
    CHECK(iqnet_rx_start(dev, &stream) == IQNET_OK);
    CHECK(iqnet_rx_read(dev, full_buffers, 1000, 1000, 2000) == 1000);
    CHECK(full[0] == -2048 * 16 && full[1] == 2047 * 16 && full[2] == -2047 * 16);
    CHECK(iqnet_rx_get_stats(dev, &stats) == IQNET_OK && stats.wire == IQNET_WIRE_CS16);
    CHECK(iqnet_rx_stop(dev) == IQNET_OK);

    stream.format = IQNET_FORMAT_CF32;
    stream.wire = IQNET_WIRE_CS12;
    memset(samples, 0, sizeof(samples));
    CHECK(iqnet_tx_start(dev, &stream) == IQNET_OK);
    CHECK(iqnet_tx_write(dev, (const void *const *)buffers, 100000, IQNET_TX_END_BURST, 2000) ==
          100000);
    CHECK(iqnet_tx_wait_event(dev, 0) == IQNET_ERR_TIMEOUT);
    tx_stats.struct_size = sizeof(tx_stats);
    CHECK(iqnet_tx_get_stats(dev, &tx_stats) == IQNET_OK && tx_stats.running &&
          tx_stats.wire == IQNET_WIRE_CS12 && tx_stats.sent >= 300000);
    CHECK(iqnet_tx_stop(dev, 0) == IQNET_OK);
    /* the final counters stay until the next start */
    memset(&tx_stats, 0, sizeof(tx_stats));
    tx_stats.struct_size = sizeof(tx_stats);
    CHECK(iqnet_tx_get_stats(dev, &tx_stats) == IQNET_OK && !tx_stats.running &&
          tx_stats.wire == IQNET_WIRE_CS12 && tx_stats.sent >= 300000 &&
          tx_stats.consumed >= 300000 && tx_stats.underflows == 0 && tx_stats.drops == 0);
    CHECK(iqnet_tx_start(dev, &stream) == IQNET_OK);
    CHECK(iqnet_tx_get_stats(dev, &tx_stats) == IQNET_OK && tx_stats.sent == 0);
    CHECK(iqnet_tx_stop(dev, IQNET_TX_STOP_NOW) == IQNET_OK);
    iqnet_close(dev);
    iqnet_close(NULL);
    CHECK(messages > 0);
    printf(failures == 0 ? "PASS\n" : "FAIL\n");
    return failures == 0 ? EXIT_SUCCESS : EXIT_FAILURE;
}
