// SPDX-License-Identifier: MIT
// See convert.hpp. Wire CS16 and CS8 are little-endian, like every host this
// module supports, so those words are copied as they are.

#include "convert.hpp"

#include "adlns.hpp"
#include "iqnet_proto.h"

#include <algorithm>
#include <cstring>

namespace iqnet
{

static unsigned adlns_bits(const WireFormat wire)
{
    return wire == WIRE_AD8 ? 8 : 6;
}

static_assert(IQNET_AD8_GROUP % (4 * adlns_block_bytes(8)) == 0 &&
                  IQNET_AD6_GROUP % (4 * adlns_block_bytes(6)) == 0,
              "a group holds whole blocks of two channels");

size_t host_elem_size(const HostFormat format)
{
    switch (format)
    {
        case HOST_CF32:
            return 2 * sizeof(float);
        case HOST_CS16:
        case HOST_CS16_FULL:
            return 2 * sizeof(int16_t);
        case HOST_CS12:
            return 3;
        case HOST_CS8:
            return 2 * sizeof(int8_t);
    }
    return 0;
}

size_t wire_unit_bytes(const WireFormat wire, const size_t nch)
{
    if (wire_adlns(wire))
        return wire == WIRE_AD8 ? IQNET_AD8_GROUP : IQNET_AD6_GROUP;
    return nch * (wire == WIRE_CS12 ? CS12_BURST : wire == WIRE_CS8 ? 2 : 4);
}

size_t wire_unit_samples(const WireFormat wire, const size_t nch)
{
    if (wire_adlns(wire))
        return wire_unit_bytes(wire, nch) / (2 * nch * adlns_block_bytes(adlns_bits(wire))) *
               ADLNS_SAMPLES;
    return wire == WIRE_CS12 ? CS12_BURST_SAMPLES : 1;
}

static inline uint16_t get_be16(const uint8_t *p)
{
    return uint16_t(p[0] << 8 | p[1]);
}

static inline void put_be16(uint8_t *p, const unsigned v)
{
    p[0] = uint8_t(v >> 8);
    p[1] = uint8_t(v);
}

// Four 12 bit samples are 48 bits, most significant first, i.e. three 16 bit words. The
// words of one stream are `step` bytes apart; the samples of one rail are 2 apart.
static inline void unpack12(const uint8_t *src, const size_t step, int16_t *out)
{
    const unsigned w0 = get_be16(src);
    const unsigned w1 = get_be16(src + step);
    const unsigned w2 = get_be16(src + 2 * step);
    out[0] = int16_t(int16_t(w0) >> 4);
    out[2] = int16_t(int16_t(w0 << 12 | (w1 >> 8) << 4) >> 4);
    out[4] = int16_t(int16_t(w1 << 8 | (w2 >> 12) << 4) >> 4);
    out[6] = int16_t(int16_t(w2 << 4) >> 4);
}

static inline void pack12(const int16_t *in, uint8_t *dst, const size_t step)
{
    const unsigned a = in[0] & 0xfff;
    const unsigned b = in[2] & 0xfff;
    const unsigned c = in[4] & 0xfff;
    const unsigned d = in[6] & 0xfff;
    put_be16(dst, a << 4 | b >> 8);
    put_be16(dst + step, b << 8 | c >> 4);
    put_be16(dst + 2 * step, c << 12 | d);
}

void rx_unpack(const WireFormat wire, const uint8_t *src, const size_t nch, const size_t ch,
               int16_t *iq, const size_t n)
{
    switch (wire)
    {
        case WIRE_CS16:
            if (nch == 1)
            {
                memcpy(iq, src, n * 4);
                break;
            }
            for (size_t k = 0; k < n; k++)
                memcpy(iq + 2 * k, src + 8 * k + 4 * ch, 4);
            break;
        case WIRE_CS8: {
            const int8_t *s = (const int8_t *)src;
            if (nch == 1)
            {
                for (size_t k = 0; k < 2 * n; k++)
                    iq[k] = int16_t(s[k] * 16);
                break;
            }
            s += 2 * ch;
            for (size_t k = 0; k < n; k++)
            {
                iq[2 * k] = int16_t(s[4 * k] * 16);
                iq[2 * k + 1] = int16_t(s[4 * k + 1] * 16);
            }
            break;
        }
        case WIRE_CS12: {
            const size_t step = 4 * nch;
            src += 4 * ch;
            for (size_t k = 0; k < n; k += CS12_BURST_SAMPLES)
            {
                unpack12(src, step, iq);
                unpack12(src + 2, step, iq + 1);
                unpack12(src + 3 * step, step, iq + 8);
                unpack12(src + 3 * step + 2, step, iq + 9);
                src += 6 * step;
                iq += 2 * CS12_BURST_SAMPLES;
            }
            break;
        }
        case WIRE_AD8:
        case WIRE_AD6:
            break;
    }
}

void rx_unpack_adlns(const WireFormat wire, const uint8_t *src, const size_t nch,
                     int16_t *const *iq, const size_t n)
{
    adlns_decode(adlns_bits(wire), src, nch, iq, n);
}

void rx_to_host(const HostFormat format, const int16_t *iq, void *dst, const size_t n)
{
    switch (format)
    {
        case HOST_CF32: {
            float *out = (float *)dst;
            for (size_t k = 0; k < 2 * n; k++)
                out[k] = float(iq[k]) * (1.0f / 2048.0f);
            break;
        }
        case HOST_CS16:
            memcpy(dst, iq, n * 4);
            break;
        case HOST_CS16_FULL: {
            int16_t *out = (int16_t *)dst;
            for (size_t k = 0; k < 2 * n; k++)
                out[k] = int16_t(iq[k] * 16);
            break;
        }
        case HOST_CS12: {
            // byte0 = i[7:0]; byte1 = {q[3:0], i[11:8]}; byte2 = q[11:4]
            uint8_t *out = (uint8_t *)dst;
            for (size_t k = 0; k < n; k++)
            {
                const int i = iq[2 * k];
                const int q = iq[2 * k + 1];
                out[3 * k] = uint8_t(i);
                out[3 * k + 1] = uint8_t((q & 0x0f) << 4 | ((i >> 8) & 0x0f));
                out[3 * k + 2] = uint8_t(q >> 4);
            }
            break;
        }
        case HOST_CS8: {
            int8_t *out = (int8_t *)dst;
            for (size_t k = 0; k < 2 * n; k++)
                out[k] = int8_t(iq[k] >> 4);
            break;
        }
    }
}

void rx_convert(const WireFormat wire, const HostFormat format, const uint8_t *src,
                const size_t nch, void *const *dst, const size_t n)
{
    if (nch == 1 &&
        ((wire == WIRE_CS16 && format == HOST_CS16) || (wire == WIRE_CS8 && format == HOST_CS8)))
    {
        memcpy(dst[0], src, n * wire_unit_bytes(wire, 1));
        return;
    }

    const size_t elem = host_elem_size(format);
    const size_t unit = wire_unit_bytes(wire, nch);
    int16_t iq[2 * CONVERT_BLOCK];
    for (size_t done = 0; done < n; done += CONVERT_BLOCK)
    {
        const size_t k = std::min(CONVERT_BLOCK, n - done);
        for (size_t ch = 0; ch < nch; ch++)
        {
            rx_unpack(wire, src + done * unit, nch, ch, iq, k);
            rx_to_host(format, iq, (uint8_t *)dst[ch] + done * elem, k);
        }
    }
}

// drop `shift` low bits, rounding to nearest and saturating at the positive end
static inline int16_t round_shift(const int v, const int shift, const int max)
{
    const int limited = v < max ? v : max;
    return int16_t((limited + (1 << (shift - 1))) >> shift);
}

void tx_from_host(const WireFormat wire, const HostFormat format, const void *src, int16_t *iq,
                  const size_t n)
{
    switch (format)
    {
        case HOST_CF32: {
            const float max = wire == WIRE_CS12 ? 2047.0f : wire == WIRE_CS8 ? 127.0f : 32767.0f;
            const float *s = (const float *)src;
            for (size_t k = 0; k < 2 * n; k++)
            {
                float v = s[k] * max;
                v = v < max ? v : max;
                v = v > -max ? v : -max;
                // the offset makes the truncating cast round to nearest
                iq[k] = int16_t(int32_t(v + 32768.5f) - 32768);
            }
            break;
        }
        case HOST_CS16:
        case HOST_CS16_FULL: {
            const int16_t *s = (const int16_t *)src;
            if (wire == WIRE_CS12)
                for (size_t k = 0; k < 2 * n; k++)
                    iq[k] = round_shift(s[k], 4, 32767 - 8);
            else if (wire == WIRE_CS8)
                for (size_t k = 0; k < 2 * n; k++)
                    iq[k] = round_shift(s[k], 8, 32767 - 128);
            else
                memcpy(iq, s, n * 4);
            break;
        }
        case HOST_CS12: {
            const uint8_t *s = (const uint8_t *)src;
            // left-aligned first, so that the sign is in place
            for (size_t k = 0; k < n; k++)
            {
                iq[2 * k] = int16_t(s[3 * k] << 4 | s[3 * k + 1] << 12);
                iq[2 * k + 1] = int16_t((s[3 * k + 1] & 0xf0) | s[3 * k + 2] << 8);
            }
            if (wire == WIRE_CS12)
                for (size_t k = 0; k < 2 * n; k++)
                    iq[k] = int16_t(iq[k] >> 4);
            else if (wire == WIRE_CS8)
                for (size_t k = 0; k < 2 * n; k++)
                    iq[k] = round_shift(iq[k], 8, 32767 - 128);
            break;
        }
        case HOST_CS8: {
            const int8_t *s = (const int8_t *)src;
            const int gain = wire == WIRE_CS12 ? 16 : wire == WIRE_CS8 ? 1 : 256;
            for (size_t k = 0; k < 2 * n; k++)
                iq[k] = int16_t(s[k] * gain);
            break;
        }
    }
}

void tx_pack(const WireFormat wire, const int16_t *const *iq, const size_t nch, uint8_t *dst,
             const size_t n)
{
    switch (wire)
    {
        case WIRE_CS16:
            if (nch == 1)
            {
                memcpy(dst, iq[0], n * 4);
                break;
            }
            for (size_t k = 0; k < n; k++)
            {
                memcpy(dst + 8 * k, iq[0] + 2 * k, 4);
                memcpy(dst + 8 * k + 4, iq[1] + 2 * k, 4);
            }
            break;
        case WIRE_CS8:
            if (nch == 1)
            {
                const int16_t *a = iq[0];
                for (size_t k = 0; k < 2 * n; k++)
                    dst[k] = uint8_t(a[k]);
                break;
            }
            for (size_t k = 0; k < n; k++)
            {
                dst[4 * k] = uint8_t(iq[0][2 * k]);
                dst[4 * k + 1] = uint8_t(iq[0][2 * k + 1]);
                dst[4 * k + 2] = uint8_t(iq[1][2 * k]);
                dst[4 * k + 3] = uint8_t(iq[1][2 * k + 1]);
            }
            break;
        case WIRE_CS12: {
            const size_t step = 4 * nch;
            for (size_t ch = 0; ch < nch; ch++)
            {
                const int16_t *s = iq[ch];
                uint8_t *d = dst + 4 * ch;
                for (size_t k = 0; k < n; k += CS12_BURST_SAMPLES)
                {
                    pack12(s, d, step);
                    pack12(s + 1, d + 2, step);
                    pack12(s + 8, d + 3 * step, step);
                    pack12(s + 9, d + 3 * step + 2, step);
                    s += 2 * CS12_BURST_SAMPLES;
                    d += 6 * step;
                }
            }
            break;
        }
        case WIRE_AD8:
        case WIRE_AD6:
            adlns_encode(adlns_bits(wire), iq, nch, dst, n);
            break;
    }
}

void tx_convert_cs16(const HostFormat format, const void *const *src, const size_t nch,
                     uint8_t *dst, const size_t n)
{
    const size_t elem = host_elem_size(format);
    int16_t iq[MAX_CHANNELS][2 * CONVERT_BLOCK];
    const int16_t *const rails[MAX_CHANNELS] = {iq[0], iq[1]};
    for (size_t done = 0; done < n; done += CONVERT_BLOCK)
    {
        const size_t k = std::min(CONVERT_BLOCK, n - done);
        for (size_t ch = 0; ch < nch; ch++)
            tx_from_host(WIRE_CS16, format, (const uint8_t *)src[ch] + done * elem, iq[ch], k);
        tx_pack(WIRE_CS16, rails, nch, dst + done * 4 * nch, k);
    }
}

}  // namespace iqnet
