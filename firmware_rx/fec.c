/*
 * fec.c - error detection and correction. See fec.h.
 */
#include "fec.h"

#include <string.h>

#define POLY_A 0x79U /* 171 octal */
#define POLY_B 0x5BU /* 133 octal */

uint8_t fec_crc8(uint8_t crc, uint8_t byte)
{
    crc ^= byte;
    for (int i = 0; i < 8; i++)
    {
        const uint8_t carry = crc & 0x80U;
        crc                 = (uint8_t)(crc << 1);
        if (carry != 0U)
        {
            crc ^= 0x07U;
        }
    }
    return crc;
}

uint16_t fec_crc16(uint16_t crc, uint8_t byte)
{
    crc ^= (uint16_t)(byte << 8);
    for (int i = 0; i < 8; i++)
    {
        const uint16_t carry = crc & 0x8000U;
        crc                  = (uint16_t)(crc << 1);
        if (carry != 0U)
        {
            crc ^= 0x1021U;
        }
    }
    return crc;
}

uint32_t fec_block_size(uint32_t remaining)
{
    return (remaining >= FEC_MAX_BLOCK) ? FEC_BLOCK_BITS : remaining;
}

void fec_deinterleave(const int8_t *in, int8_t *out, uint32_t count)
{
    const uint32_t stride = (count < 100U) ? 7U : 12U;
    uint32_t k            = 0U;
    for (uint32_t first = 0U; first < stride; first++)
    {
        for (uint32_t i = first; i < count; i += stride)
        {
            out[i] = in[k++];
        }
    }
}

static uint32_t parity(uint32_t v)
{
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1U;
}

uint32_t fec_encode_step(uint32_t *state, uint32_t bit)
{
    const uint32_t window = (bit << 6) | *state; /* newest bit on the left */
    *state                = window >> 1;
    return (parity(window & POLY_A) << 1) | (parity(window & POLY_B) ^ 1U);
}

void fec_viterbi_start(fec_viterbi_t *v)
{
    for (uint32_t s = 0U; s < FEC_STATES; s++)
    {
        v->metric[s] = -1000000; /* the encoder starts in state 0, so rule out the rest */
    }
    for (uint32_t s = 0U; s < FEC_STATES; s++)
    {
        uint32_t previous = (s << 1) & (FEC_STATES - 1U);
        v->sent[s]        = (uint8_t)fec_encode_step(&previous, s >> 5);
    }
    v->metric[0] = 0;
    v->steps     = 0U;
}

void fec_viterbi_step(fec_viterbi_t *v, int8_t first, int8_t second)
{
    if (v->steps >= FEC_MAX_STEPS)
    {
        return;
    }

    /* How well the pair fits each possible sent pair 00, 01, 10, 11. */
    const int32_t fit[4] = {-first - second, -first + second, first - second, first + second};
    int32_t next[FEC_STATES];
    uint64_t choice = 0U;

    /* Every state can be reached from exactly two others. Keep the better way. */
    for (uint32_t s = 0U; s < FEC_STATES; s++)
    {
        const uint32_t previous = (s << 1) & (FEC_STATES - 1U);
        const int32_t gain      = fit[v->sent[s]];
        const int32_t way0      = v->metric[previous] + gain;
        const int32_t way1      = v->metric[previous + 1U] - gain;
        if (way1 > way0)
        {
            next[s] = way1;
            choice |= (uint64_t)1U << s;
        }
        else
        {
            next[s] = way0;
        }
    }
    memcpy(v->metric, next, sizeof(next));
    v->choice[v->steps++] = choice;
}

void fec_viterbi_finish(const fec_viterbi_t *v, int complete, uint8_t *bytes)
{
    uint32_t state = 0U; /* a complete frame always ends here */
    if (!complete)
    {
        for (uint32_t s = 1U; s < FEC_STATES; s++)
        {
            if (v->metric[s] > v->metric[state])
            {
                state = s;
            }
        }
    }
    const uint32_t wholeBits = v->steps & ~7U;
    memset(bytes, 0, wholeBits / 8U);
    for (uint32_t i = v->steps; i-- > 0U;)
    {
        if (i < wholeBits && (state >> 5) != 0U)
        {
            bytes[i / 8U] |= (uint8_t)(0x80U >> (i % 8U));
        }
        state = ((state << 1) & (FEC_STATES - 1U)) | (uint32_t)((v->choice[i] >> state) & 1U);
    }
}
