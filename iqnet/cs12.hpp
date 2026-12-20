// SPDX-License-Identifier: MIT
// Decoder of the CS12 RX stream: finds the sync bursts, removes them and checks their counters.
#pragma once

#include "convert.hpp"

#include <vector>

namespace iqnet
{

static constexpr uint32_t CS12_BURSTS_PER_SYNC = 262144 / CS12_BURST_SAMPLES;

class Cs12Decoder
{
public:
    explicit Cs12Decoder(const size_t nch);

    void reset();

    // Decode the next bytes of the stream. Everything decoded before must have been taken.
    void decode(const uint8_t *data, const size_t len);

    // `lost` bytes are missing in front of (data, len), which starts at a burst of the stream;
    // advances data over the rest of a burst whose head was lost. restart: unknown distance.
    void gap(const uint8_t *&data, size_t &len, const uint64_t lost, const bool restart);

    size_t available() const
    {
        return iq[0].size() / 2 - iq_pos;
    }

    // Copy up to n samples to element `offset` of dst[ch], in wire order.
    size_t take(const HostFormat format, void *const *dst, const size_t offset, const size_t n);

    bool overflowed() const
    {
        return overflow;
    }

    // true once after a sync burst was missing or its counter jumped
    bool take_overflow()
    {
        const bool r = overflow;
        overflow = false;
        return r;
    }

private:
    void decode_whole(const uint8_t *d, const size_t len);
    bool is_sync_burst(const uint8_t *b) const;
    void clear_iq();

    const size_t nch;
    std::vector<int16_t> iq[MAX_CHANNELS];  // decoded I,Q,I,Q... per channel, equal sizes
    size_t iq_pos = 0;                      // read position, in IQ pairs
    std::vector<uint8_t> carry;             // undecoded tail of the previous data
    std::vector<uint8_t> work;              // carry + new data
    bool synced = false;
    uint32_t bursts_since_sync = 0;
    uint32_t last_counter[MAX_CHANNELS] = {0, 0};
    bool overflow = false;
};

}  // namespace iqnet
