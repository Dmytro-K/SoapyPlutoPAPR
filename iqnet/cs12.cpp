// SPDX-License-Identifier: MIT
#include "cs12.hpp"

#include "net.hpp"

#include <algorithm>
#include <cstring>

namespace iqnet
{

static const uint8_t CS12_MAGIC[20] = {0xA1, 0x5C, 0x1E, 0xAB, 0xD2, 0xC5, 0xEF, 0x12, 0x37, 0x9A,
                                       0x4D, 0x6B, 0xE1, 0xF0, 0x8A, 0x3C, 0x56, 0x7D, 0x91, 0x24};

Cs12Decoder::Cs12Decoder(const size_t _nch) : nch(_nch)
{
}

void Cs12Decoder::reset()
{
    clear_iq();
    carry.clear();
    synced = false;
    bursts_since_sync = 0;
    overflow = false;
}

void Cs12Decoder::clear_iq()
{
    for (std::vector<int16_t> &v : iq)
        v.clear();
    iq_pos = 0;
}

bool Cs12Decoder::is_sync_burst(const uint8_t *b) const
{
    // the sync burst replaces the same burst of every channel
    for (size_t ch = 0; ch < nch; ch++)
        for (size_t k = 0; k < sizeof(CS12_MAGIC); k += 4)
            if (memcmp(b + k * nch + 4 * ch, CS12_MAGIC + k, 4) != 0)
                return false;
    return true;
}

void Cs12Decoder::decode(const uint8_t *data, const size_t len)
{
    clear_iq();
    if (carry.empty())
    {
        decode_whole(data, len);
        return;
    }
    work.assign(carry.begin(), carry.end());
    work.insert(work.end(), data, data + len);
    carry.clear();
    decode_whole(work.data(), work.size());
}

void Cs12Decoder::decode_whole(const uint8_t *d, const size_t len)
{
    const size_t burst = wire_unit_bytes(WIRE_CS12, nch);
    const size_t counter_pos = sizeof(CS12_MAGIC) * nch;
    size_t p = 0;
    while (true)
    {
        if (!synced)
        {
            while (p + burst <= len && !is_sync_burst(d + p))
                p++;
            if (p + burst > len)
            {
                // a sync burst may straddle the refill boundary
                carry.assign(d + p, d + len);
                return;
            }
            for (size_t ch = 0; ch < nch; ch++)
                last_counter[ch] = get_le32(d + p + counter_pos + 4 * ch);
            p += burst;
            bursts_since_sync = 0;
            synced = true;
            continue;
        }

        const size_t available = (len - p) / burst;
        if (available == 0)
        {
            carry.assign(d + p, d + len);
            return;
        }

        const size_t data_bursts = CS12_BURSTS_PER_SYNC - 1 - bursts_since_sync;
        if (data_bursts == 0)
        {
            const uint8_t *b = d + p;
            if (!is_sync_burst(b))
            {
                // alignment lost (e.g. DMA overflow): rescan from here
                synced = false;
                overflow = true;
                continue;
            }
            for (size_t ch = 0; ch < nch; ch++)
            {
                const uint32_t counter = get_le32(b + counter_pos + 4 * ch);
                if (counter != last_counter[ch] + 1)
                    overflow = true;
                last_counter[ch] = counter;
            }
            bursts_since_sync = 0;
            p += burst;
            continue;
        }

        const size_t n = std::min(available, data_bursts);
        for (size_t ch = 0; ch < nch; ch++)
        {
            const size_t old = iq[ch].size();
            iq[ch].resize(old + n * 2 * CS12_BURST_SAMPLES);
            rx_unpack(WIRE_CS12, d + p, nch, ch, iq[ch].data() + old, n * CS12_BURST_SAMPLES);
        }
        bursts_since_sync += uint32_t(n);
        p += n * burst;
    }
}

void Cs12Decoder::gap(const uint8_t *&data, size_t &len, const uint64_t lost, const bool restart)
{
    if (restart)
    {
        reset();  // unknown distance: search the sync magic again
        return;
    }
    if (!synced)
    {
        carry.clear();  // a magic cannot straddle a gap
        return;
    }

    // carry = head of the burst at the current decoder position, its tail is lost.
    // The new datagram starts at this phase inside a burst: its first `skip` bytes are the
    // tail of a burst whose head is lost.
    const size_t burst = wire_unit_bytes(WIRE_CS12, nch);
    const uint64_t missing = carry.size() + lost;
    const size_t skip = size_t((burst - missing % burst) % burst);
    carry.clear();

    const uint64_t pos = uint64_t(bursts_since_sync) + (missing + skip) / burst;
    bursts_since_sync = uint32_t(pos % CS12_BURSTS_PER_SYNC);
    for (uint32_t &counter : last_counter)
        counter += uint32_t(pos / CS12_BURSTS_PER_SYNC);  // sync bursts skipped

    const size_t s = std::min(skip, len);
    data += s;
    len -= s;
}

size_t Cs12Decoder::take(const HostFormat format, void *const *dst, const size_t offset,
                         const size_t n)
{
    const size_t k = std::min(n, available());
    if (k == 0)
        return 0;
    for (size_t ch = 0; ch < nch; ch++)
        rx_to_host(format, iq[ch].data() + iq_pos * 2,
                   static_cast<uint8_t *>(dst[ch]) + offset * host_elem_size(format), k);
    iq_pos += k;
    return k;
}

}  // namespace iqnet
