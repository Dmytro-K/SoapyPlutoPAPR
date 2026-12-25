// SPDX-License-Identifier: MIT
// ADLNS8-B32 and ADLNS6-B32: 32 samples of a rail (I or Q of a channel) in 33 or 25 bytes
// (block layout: docs/design.md of pluto-direct, section 2).
//
// The codes and their levels are those of lodec (github.com/Dmytro-K/lodec). Two free bits of the
// scale byte are used here in addition: a block may be coded without prediction, which is better
// for signals far from the centre of the band, and a block may restart the prediction, so that
// every datagram can be decoded without the ones before it.
#pragma once

#include <cstddef>
#include <cstdint>

namespace iqnet
{

static constexpr size_t ADLNS_SAMPLES = 32;  // of one rail in a block

// bytes of a block; bits is 8 or 6
static constexpr size_t adlns_block_bytes(const unsigned bits)
{
    return 1 + 4 * bits;
}

/**
 * Encode one datagram: the prediction starts from zero.
 * @param iq I/Q pairs of each channel
 * @param n samples per channel, a multiple of ADLNS_SAMPLES
 */
void adlns_encode(const unsigned bits, const int16_t *const *iq, const size_t nch, uint8_t *dst,
                  const size_t n);

/** Decode the n samples of one datagram. A scale out of range counts as the largest one. */
void adlns_decode(const unsigned bits, const uint8_t *src, const size_t nch, int16_t *const *iq,
                  const size_t n);

}  // namespace iqnet
