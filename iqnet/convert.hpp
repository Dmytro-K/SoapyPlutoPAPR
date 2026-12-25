// SPDX-License-Identifier: MIT
// Sample conversion between the formats of the host and the wire formats of the board
// (byte layouts: docs/design.md of pluto-direct, section 2).
//
// Both directions go through interleaved int16 I/Q of one channel:
//   RX: wire -> 12 bit samples, LSB aligned, full scale 2048 -> host format
//   TX: host format -> samples at the resolution of the wire format -> wire
// The loops have no dependencies between iterations, so the compiler vectorises them.
#pragma once

#include <cstddef>
#include <cstdint>

namespace iqnet
{

// the values of IQNET_FORMAT_*
typedef enum HostFormat
{
    HOST_CF32,
    HOST_CS16,
    HOST_CS12,
    HOST_CS8,
    HOST_CS16_FULL  // CS16 that is aligned to the high end in RX too
} HostFormat;

// the values of IQNET_WIRE_*
typedef enum WireFormat
{
    WIRE_CS16,
    WIRE_CS12,
    WIRE_CS8,
    WIRE_AD8 = 4,  // ADLNS, see adlns.hpp
    WIRE_AD6 = 5
} WireFormat;

static constexpr size_t CS12_BURST = 24;         // bytes of one channel's CS12 burst
static constexpr size_t CS12_BURST_SAMPLES = 8;  // I/Q samples in it
static constexpr size_t CONVERT_BLOCK = 1024;    // samples converted at once, keeps them in L1
static constexpr size_t MAX_CHANNELS = 2;

// bytes of one I/Q sample in the host format
size_t host_elem_size(const HostFormat format);

static inline bool wire_adlns(const WireFormat wire)
{
    return wire == WIRE_AD8 || wire == WIRE_AD6;
}

// Smallest indivisible wire unit of nch channels: one frame (CS16, CS8), one burst (CS12) or one
// group of blocks (ADLNS)
size_t wire_unit_bytes(const WireFormat wire, const size_t nch);
size_t wire_unit_samples(const WireFormat wire, const size_t nch);

/**
 * Extract one channel from raw wire data as 12 bit I/Q. Not for ADLNS.
 * @param src start of a wire unit
 * @param ch position of the channel in the wire order, less than nch
 * @param iq n I/Q pairs
 * @param n samples; a multiple of 8 for CS12. CS12 sync bursts must not be in the range.
 */
void rx_unpack(const WireFormat wire, const uint8_t *src, const size_t nch, const size_t ch,
               int16_t *iq, const size_t n);

/** The n samples of one ADLNS datagram, all channels, as 12 bit I/Q. */
void rx_unpack_adlns(const WireFormat wire, const uint8_t *src, const size_t nch,
                     int16_t *const *iq, const size_t n);

/** 12 bit I/Q (full scale 2048) to the host format. */
void rx_to_host(const HostFormat format, const int16_t *iq, void *dst, const size_t n);

/** Raw wire CS16 or CS8 to the host format, all channels; dst[ch] is in wire order. */
void rx_convert(const WireFormat wire, const HostFormat format, const uint8_t *src,
                const size_t nch, void *const *dst, const size_t n);

/** Host format to I/Q at the resolution of the wire format (16, 12 or 8 bit, ADLNS 16),
 * saturating. */
void tx_from_host(const WireFormat wire, const HostFormat format, const void *src, int16_t *iq,
                  const size_t n);

/**
 * I/Q from tx_from_host() to wire data; n is a multiple of 8 for CS12, and the samples of one
 * datagram for ADLNS.
 */
void tx_pack(const WireFormat wire, const int16_t *const *iq, const size_t nch, uint8_t *dst,
             const size_t n);

/** Host format to wire CS16, all channels (the IIO DMA buffer); src[ch] is in wire order. */
void tx_convert_cs16(const HostFormat format, const void *const *src, const size_t nch,
                     uint8_t *dst, const size_t n);

}  // namespace iqnet
