// SPDX-License-Identifier: MIT
// See adlns.hpp. The encoder of the FPGA (pd_adlns_enc.sv) makes the same choices bit for bit,
// its testbench compares the two.

#include "adlns.hpp"

#include <algorithm>
#include <cstdlib>
#include <vector>

namespace iqnet
{

namespace
{

constexpr unsigned Q = 10;  // fractional bits of the levels
constexpr unsigned MAX_SCALE = 12;
constexpr unsigned NO_PREDICTION = 0x80;  // flags of the scale byte
constexpr unsigned RESTART = 0x40;
constexpr unsigned SCALE_MASK = 0x0f;
constexpr unsigned PACK = 8;  // codes that take a whole number of bytes together

// Levels above the linear part, from lodec (tools/make_tables.py)
constexpr uint16_t LEVELS8[63] = {
    // Q8.8, 64 * (65/64)^n
    16640, 16900, 17164, 17432, 17705, 17981, 18262, 18548, 18837, 19132, 19431, 19734, 20043,
    20356, 20674, 20997, 21325, 21658, 21997, 22340, 22689, 23044, 23404, 23770, 24141, 24518,
    24901, 25290, 25686, 26087, 26494, 26908, 27329, 27756, 28190, 28630, 29077, 29532, 29993,
    30462, 30938, 31421, 31912, 32411, 32917, 33431, 33954, 34484, 35023, 35570, 36126, 36691,
    37264, 37846, 38438, 39038, 39648, 40268, 40897, 41536, 42185, 42844, 43513,
};
constexpr uint16_t LEVELS6[15] = {
    // Q6.10, 16 * (17/16)^n
    17408, 18496, 19652, 20880, 22185, 23572, 25045, 26610,
    28274, 30041, 31918, 33913, 36033, 38285, 40677,
};

struct Tables
{
    explicit Tables(const unsigned bits_) : bits(bits_), linear(1u << (bits_ - 2))
    {
        for (unsigned n = 0; n < 2 * linear; n++)
            level.push_back(n <= linear ? n << Q
                            : bits == 8 ? uint32_t(LEVELS8[n - linear - 1]) << (Q - 8)
                                        : uint32_t(LEVELS6[n - linear - 1]));

        // Levels are at least 1 apart, so an integer part of the error leaves two candidates
        const unsigned range = 1u << bits;
        for (unsigned whole = 0; whole < range; whole++)
        {
            Step s = {0, 1u << Q};
            while (s.number + 1 < 2 * linear && threshold(s.number + 1) <= whole << Q)
                s.number++;
            if (s.number + 1 < 2 * linear)
                s.fraction = std::min(threshold(s.number + 1) - (whole << Q), 1u << Q);
            steps.push_back(s);
        }

        for (unsigned scale = 0; scale <= SCALE_MASK; scale++)
            for (unsigned code = 0; code < 4 * linear; code++)
            {
                const unsigned shift = std::min(scale, MAX_SCALE);
                const uint32_t value = level[code % (2 * linear)] << shift;
                const int32_t error = int32_t((value + (1u << (Q - 1))) >> Q);
                errors.push_back(code < 2 * linear ? error : -error);
            }
    }

    // the smallest error, in Q10, that is closer to level n than to n - 1
    uint32_t threshold(const unsigned n) const
    {
        return n <= linear ? (2 * n - 1) << (Q - 1) : (level[n - 1] + level[n] + 1) / 2;
    }

    // number of the level closest to a magnitude
    unsigned quantize(const unsigned magnitude, const unsigned scale) const
    {
        const uint32_t target = (magnitude << Q) >> scale;
        const uint32_t whole = target >> Q;
        if (whole >= steps.size())
            return 2 * linear - 1;
        const Step &s = steps[whole];
        return s.number + ((target & ((1u << Q) - 1)) >= s.fraction ? 1 : 0);
    }

    // the smallest scale that reaches a magnitude
    unsigned scale_for(const unsigned magnitude) const
    {
        unsigned scale = 0;
        while (level.back() << scale < magnitude << Q)
            scale++;
        return scale;
    }

    struct Step
    {
        unsigned number;    // level for the start of the interval
        uint32_t fraction;  // from here on the next one
    };
    const unsigned bits, linear;
    std::vector<uint32_t> level;  // Q10
    std::vector<Step> steps;      // by the integer part of the scaled error
    std::vector<int32_t> errors;  // [scale][code], signed and rounded
};

const Tables &tables(const unsigned bits)
{
    static const Tables t8(8), t6(6);
    return bits == 8 ? t8 : t6;
}

inline int predict(const int previous)
{
    return previous - ((previous + 8) >> 4);
}

inline int saturate(const int v)
{
    return std::min(std::max(v, -32768), 32767);
}

}  // namespace

void adlns_encode(const unsigned bits, const int16_t *const *iq, const size_t nch, uint8_t *dst,
                  const size_t n)
{
    const Tables &t = tables(bits);
    const size_t rails = 2 * nch;
    const size_t bytes = adlns_block_bytes(bits);

    for (size_t rail = 0; rail < rails; rail++)
    {
        const int16_t *in = iq[rail / 2] + rail % 2;
        uint8_t *out = dst + rail * bytes;
        int input = 0;     // the last sample
        int previous = 0;  // the same as the decoder sees it

        for (size_t block = 0; block < n; block += ADLNS_SAMPLES)
        {
            // From the input alone: the FPGA has to know the scale before it can code
            int with = 0, without = 0;
            for (size_t k = 0; k < ADLNS_SAMPLES; k++)
            {
                const int x = in[2 * k];
                with = std::max(with, std::abs(x - predict(input)));
                without = std::max(without, std::abs(x));
                input = x;
            }
            const bool plain = without <= with;
            const unsigned scale = t.scale_for(unsigned(plain ? without : with));
            const int32_t *const errors = &t.errors[scale * 4 * t.linear];
            uint8_t *d = out;
            *d++ = uint8_t(scale | (plain ? NO_PREDICTION : 0) | (block == 0 ? RESTART : 0));

            for (size_t k = 0; k < ADLNS_SAMPLES; k += PACK)
            {
                uint64_t pack = 0;
                for (unsigned j = 0; j < PACK; j++)
                {
                    const int prediction = plain ? 0 : predict(previous);
                    const int error = in[2 * (k + j)] - prediction;
                    const unsigned code = t.quantize(unsigned(std::abs(error)), scale) |
                                          (error < 0 ? 2 * t.linear : 0);
                    previous = saturate(prediction + errors[code]);
                    pack |= uint64_t(code) << (j * bits);
                }
                for (unsigned byte = 0; byte < bits; byte++)
                    *d++ = uint8_t(pack >> (8 * byte));
            }
            in += 2 * ADLNS_SAMPLES;
            out += rails * bytes;
        }
    }
}

void adlns_decode(const unsigned bits, const uint8_t *src, const size_t nch, int16_t *const *iq,
                  const size_t n)
{
    const Tables &t = tables(bits);
    const size_t rails = 2 * nch;
    const size_t bytes = adlns_block_bytes(bits);
    const unsigned mask = 4 * t.linear - 1;

    for (size_t rail = 0; rail < rails; rail++)
    {
        const uint8_t *in = src + rail * bytes;
        int16_t *out = iq[rail / 2] + rail % 2;
        int previous = 0;

        for (size_t block = 0; block < n; block += ADLNS_SAMPLES)
        {
            const uint8_t *s = in;
            const unsigned head = *s++;
            const int32_t *const errors = &t.errors[(head & SCALE_MASK) * 4 * t.linear];
            const bool plain = (head & NO_PREDICTION) != 0;
            if ((head & RESTART) != 0)
                previous = 0;

            for (size_t k = 0; k < ADLNS_SAMPLES; k += PACK)
            {
                uint64_t pack = 0;
                for (unsigned byte = 0; byte < bits; byte++)
                    pack |= uint64_t(*s++) << (8 * byte);
                for (unsigned j = 0; j < PACK; j++)
                {
                    const int error = errors[(pack >> (j * bits)) & mask];
                    previous = saturate((plain ? 0 : predict(previous)) + error);
                    out[2 * (k + j)] = int16_t(previous);
                }
            }
            in += rails * bytes;
            out += 2 * ADLNS_SAMPLES;
        }
    }
}

}  // namespace iqnet
