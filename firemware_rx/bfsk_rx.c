/*
 * bfsk_rx.c - streaming BFSK receiver. See bfsk_rx.h for the pipeline.
 */
#include "bfsk_rx.h"

#include <math.h>
#include <stdbool.h>
#include <string.h>

#define PCM_SCALE         (1.0f / 2147483648.0f)
#define SYNC_THRESHOLD    0.45f /* low is fine: the header check weeds out false starts */
#define SYNC_CONFIDENT    0.6f  /* below this, do not report a bad header: likely noise */
#define SYNC_SETTLE_HOPS  BFSK_HOPS_PER_SYMBOL
#define METRIC_FLOOR      1e-12f /* avoids 0/0 in digital silence */
#define BALANCE_FLOOR     0.03f /* anything from 0.003 to 0.1 worked in simulation */
#define LOST_ENERGY_RATIO (1.0f / 16.0f) /* 12 dB below the level at sync */
#define LOST_SYMBOLS      16U
#define TIMING_MEMORY     0.98f /* averages over about 50 symbols */
#define TIMING_LIMIT      4.0f  /* move the bit clock by one hop beyond this */
#define DOUBTFUL_REPAIRS  6U    /* in a character and its two neighbours (48 coded bits) */

/* 0xAAAA then Barker-11, as +1 / -1 so a multiply-add measures agreement. */
static const float s_syncPattern[BFSK_SYNC_SYMBOLS] = {
    1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1, 1, -1,
    1, 1, 1, -1, -1, -1, 1, -1, -1, 1, -1,
};

void bfsk_rx_init(bfsk_rx_t *rx)
{
    memset(rx, 0, sizeof(*rx));
    for (uint32_t n = 0U; n < BFSK_TONE_TABLE; n++)
    {
        const float w = 6.28318531f * (float)n / (float)BFSK_FS_HZ;
        rx->cos0[n] = cosf(w * (float)BFSK_F0_HZ);
        rx->sin0[n] = sinf(w * (float)BFSK_F0_HZ);
        rx->cos1[n] = cosf(w * (float)BFSK_F1_HZ);
        rx->sin1[n] = sinf(w * (float)BFSK_F1_HZ);
    }
}

/* [2] Energy of each tone over the last 8 hops (= one symbol), turned into a
 * loudness-independent metric. */
static void update_metric(bfsk_rx_t *rx)
{
    float sum[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    for (uint32_t h = 0U; h < BFSK_HOPS_PER_SYMBOL; h++)
    {
        for (uint32_t k = 0U; k < 4U; k++)
        {
            sum[k] += rx->hops[h][k];
        }
    }
    const float e0 = sum[0] * sum[0] + sum[1] * sum[1];
    const float e1 = sum[2] * sum[2] + sum[3] * sum[3];
    rx->metric[rx->hop % BFSK_RING] = (e1 - e0) / (e1 + e0 + METRIC_FLOOR);
    rx->energy[rx->hop % BFSK_RING] = e1 + e0;
}

/* [3] How well do the last 27 symbols match the sync word? 1.0 = perfectly. */
static float sync_score(const bfsk_rx_t *rx)
{
    float score = 0.0f;
    for (uint32_t i = 0U; i < BFSK_SYNC_SYMBOLS; i++)
    {
        const uint32_t age = (BFSK_SYNC_SYMBOLS - 1U - i) * BFSK_HOPS_PER_SYMBOL;
        score += s_syncPattern[i] * rx->metric[(rx->hop - age) % BFSK_RING];
    }
    return score / (float)BFSK_SYNC_SYMBOLS;
}

/* The sync word is known in advance, so its bit errors can be counted exactly. */
static uint32_t count_sync_errors(const bfsk_rx_t *rx)
{
    uint32_t errors = 0U;
    for (uint32_t i = 0U; i < BFSK_SYNC_SYMBOLS; i++)
    {
        const uint32_t age = (BFSK_SYNC_SYMBOLS - 1U - i) * BFSK_HOPS_PER_SYMBOL;
        if (s_syncPattern[i] * rx->metric[(rx->bestHop - age) % BFSK_RING] <= 0.0f)
        {
            errors++;
        }
    }
    return errors;
}

static float to_db(float ratio)
{
    return 10.0f * log10f(ratio + METRIC_FLOOR);
}

/* Average energy of both tones during the 0-bits and the 1-bits of the sync
 * word. Its bits are known, so misread bits cannot distort the result. */
static void measure_tones(bfsk_rx_t *rx)
{
    /* a full-scale sine summed over one symbol gives (samples / 2)^2 */
    const float half      = (float)(BFSK_HOP_SAMPLES * BFSK_HOPS_PER_SYMBOL) / 2.0f;
    const float fullScale = half * half;
    float own[2]          = {0.0f, 0.0f};
    float other[2]        = {0.0f, 0.0f};
    float count[2]        = {0.0f, 0.0f};

    for (uint32_t i = 0U; i < BFSK_SYNC_SYMBOLS; i++)
    {
        const uint32_t at  = (rx->bestHop - (BFSK_SYNC_SYMBOLS - 1U - i) * BFSK_HOPS_PER_SYMBOL) % BFSK_RING;
        const uint32_t bit = (s_syncPattern[i] > 0.0f) ? 1U : 0U;
        const float share  = 0.5f * (1.0f + s_syncPattern[i] * rx->metric[at]); /* 1 = all in the right tone */
        own[bit] += share * rx->energy[at];
        other[bit] += (1.0f - share) * rx->energy[at];
        count[bit] += 1.0f;
    }
    for (uint32_t bit = 0U; bit < 2U; bit++)
    {
        rx->toneDb[bit]    = to_db(own[bit] / count[bit] / fullScale);
        rx->clarityDb[bit] = to_db(own[bit] / (other[bit] + METRIC_FLOOR));
    }

    /* Echoes and speaker response rarely treat both tones alike, so "which tone
     * is louder?" is unfair to the weaker one. Put the decision point halfway
     * (in dB) between the 2400/1800 ratio seen in known 0-bits and in known
     * 1-bits. With equal tones this is 1. The floor keeps tiny, random leftovers
     * in a clean signal from pulling the point off-centre. */
    const float own0   = own[0] / count[0];
    const float own1   = own[1] / count[1];
    const float least  = BALANCE_FLOOR * 0.5f * (own0 + own1) + METRIC_FLOOR;
    const float ratio0 = (other[0] / count[0] + least) / (own0 + least);
    const float ratio1 = (own1 + least) / (other[1] / count[1] + least);
    rx->balance        = sqrtf(ratio0 * ratio1);
}

/* The score rises and falls over a few hops; its peak is the best bit timing.
 * Accept the peak once a whole symbol has passed without a better one. */
static bool find_sync(bfsk_rx_t *rx)
{
    const float score = sync_score(rx);
    if (score >= SYNC_THRESHOLD && score > rx->bestScore)
    {
        rx->bestScore = score;
        rx->bestHop   = rx->hop;
        return false;
    }
    return rx->bestScore > 0.0f && (rx->hop - rx->bestHop) == SYNC_SETTLE_HOPS;
}

/* bestScore is kept on purpose: while the header is being read, only an even
 * better match may replace this one. A false start thus cannot hide a real one. */
static void start_header(bfsk_rx_t *rx)
{
    rx->state        = BFSK_STATE_HEADER;
    rx->score        = rx->bestScore;
    rx->syncEnergy   = rx->energy[rx->bestHop % BFSK_RING];
    rx->nextBitHop   = rx->bestHop + BFSK_HOPS_PER_SYMBOL;
    rx->timing       = 0.0f;
    rx->quietSymbols = 0U;
    rx->length       = 0U;
    rx->received     = 0U;
    rx->blockFill    = 0U;
    rx->blockSize    = BFSK_HEADER_BITS;
    rx->codedFill    = 0U;
    fec_viterbi_start(&rx->viterbi);
    rx->syncErrors = count_sync_errors(rx);
    measure_tones(rx);
}

static void start_search(bfsk_rx_t *rx)
{
    rx->state     = BFSK_STATE_SEARCH;
    rx->bestScore = 0.0f;
}

/* The soft metric at a given hop, after balancing the two tones. */
static float balanced_metric(const bfsk_rx_t *rx, uint32_t hop)
{
    const float raw = rx->metric[hop % BFSK_RING];
    const float e1  = 1.0f + raw; /* shares of the two tones, 0..2 */
    const float e0  = (1.0f - raw) * rx->balance;
    return (e1 - e0) / (e1 + e0 + METRIC_FLOOR);
}

/* The laptop and board clocks differ slightly. If bits look clearer one hop
 * later than one hop earlier, the bit clock is early, and vice versa. */
static int32_t track_timing(bfsk_rx_t *rx)
{
    const float late  = fabsf(balanced_metric(rx, rx->nextBitHop + 1U));
    const float early = fabsf(balanced_metric(rx, rx->nextBitHop - 1U));
    rx->timing        = TIMING_MEMORY * rx->timing + (late - early);
    if (fabsf(rx->timing) < TIMING_LIMIT)
    {
        return 0;
    }
    const int32_t step = (rx->timing > 0.0f) ? 1 : -1;
    rx->timing         = 0.0f;
    return step;
}

/* Unshuffle a full block and feed it to the Viterbi decoder. */
static void decode_block(bfsk_rx_t *rx)
{
    int8_t *coded = &rx->coded[rx->codedFill];
    fec_deinterleave(rx->block, coded, rx->blockSize);
    for (uint32_t i = 0U; i < rx->blockSize; i += 2U)
    {
        fec_viterbi_step(&rx->viterbi, coded[i], coded[i + 1U]);
    }
    rx->codedFill += rx->blockSize;
    rx->blockFill = 0U;
}

/* Encode the decoded text again and compare it with what was heard. */
static void assess_quality(bfsk_rx_t *rx, uint32_t bytes)
{
    uint32_t state   = 0U;
    uint32_t last[2] = {0U, 0U}; /* repairs in the two previous characters */
    memset(rx->doubtful, 0, sizeof(rx->doubtful));
    rx->codedBits    = bytes * 16U;
    rx->repairedBits = 0U;
    for (uint32_t i = 0U; i < bytes; i++)
    {
        uint32_t repairs = 0U;
        for (uint32_t b = 0U; b < 8U; b++)
        {
            const uint32_t sent  = fec_encode_step(&state, ((uint32_t)rx->payload[i] >> (7U - b)) & 1U);
            const int8_t *heard  = &rx->coded[(i * 8U + b) * 2U];
            const uint32_t first = (heard[0] > 0) ? 1U : 0U;
            const uint32_t other = (heard[1] > 0) ? 1U : 0U;
            repairs += (first != (sent >> 1)) ? 1U : 0U;
            repairs += (other != (sent & 1U)) ? 1U : 0U;
        }
        rx->repairedBits += repairs;
        /* A wrong decision spreads over neighbouring characters, so judge each
         * one together with its neighbours. */
        if (i >= 1U && i <= BFSK_MAX_PAYLOAD)
        {
            rx->doubtful[i - 1U] = (last[0] + last[1] + repairs >= DOUBTFUL_REPAIRS) ? 1U : 0U;
        }
        last[0] = last[1];
        last[1] = repairs;
    }
}

static bfsk_rx_event_t finish_header(bfsk_rx_t *rx)
{
    uint8_t header[2];
    fec_viterbi_finish(&rx->viterbi, 1, header);
    if (fec_crc8(0xFFU, header[0]) != header[1])
    {
        const bool confident = rx->score >= SYNC_CONFIDENT;
        start_search(rx);
        return confident ? BFSK_RX_BAD_HEADER : BFSK_RX_NONE;
    }
    rx->state     = BFSK_STATE_BODY;
    rx->length    = header[0];
    rx->bitsLeft  = 2U * (8U * (rx->length + 2U) + FEC_TAIL_BITS);
    rx->blockSize = fec_block_size(rx->bitsLeft);
    rx->codedFill = 0U;
    fec_viterbi_start(&rx->viterbi);
    return BFSK_RX_SYNC;
}

static bfsk_rx_event_t finish_body(bfsk_rx_t *rx)
{
    fec_viterbi_finish(&rx->viterbi, 1, rx->payload);
    assess_quality(rx, rx->length + 2U);

    uint16_t crc = fec_crc16(0xFFFFU, (uint8_t)rx->length);
    for (uint32_t i = 0U; i < rx->length; i++)
    {
        crc = fec_crc16(crc, rx->payload[i]);
    }
    const uint32_t sentCrc = ((uint32_t)rx->payload[rx->length] << 8) | rx->payload[rx->length + 1U];
    rx->received            = rx->length;
    rx->payload[rx->length] = 0U;
    start_search(rx);
    return (crc == sentCrc) ? BFSK_RX_FRAME_OK : BFSK_RX_CRC_FAIL;
}

/* The tones are gone: deliver whatever the complete blocks contain. */
static bfsk_rx_event_t finish_lost(bfsk_rx_t *rx)
{
    if (rx->state == BFSK_STATE_HEADER)
    {
        start_search(rx);
        return BFSK_RX_NONE;
    }
    const uint32_t steps = rx->viterbi.steps;
    uint32_t bytes       = (steps > FEC_TAIL_BITS) ? (steps - FEC_TAIL_BITS) / 8U : 0U;
    if (bytes > rx->length)
    {
        bytes = rx->length;
    }
    fec_viterbi_finish(&rx->viterbi, 0, rx->payload);
    assess_quality(rx, bytes);
    if (bytes > 0U)
    {
        rx->doubtful[bytes - 1U] = 1U; /* no later bits to confirm the last one */
    }
    rx->received       = bytes;
    rx->payload[bytes] = 0U;
    start_search(rx);
    return BFSK_RX_SIGNAL_LOST;
}

static bfsk_rx_event_t take_bit(bfsk_rx_t *rx)
{
    const float energy = rx->energy[rx->nextBitHop % BFSK_RING];
    rx->quietSymbols   = (energy < rx->syncEnergy * LOST_ENERGY_RATIO) ? rx->quietSymbols + 1U : 0U;
    if (rx->quietSymbols >= LOST_SYMBOLS)
    {
        return finish_lost(rx);
    }

    rx->block[rx->blockFill++] = (int8_t)(127.0f * balanced_metric(rx, rx->nextBitHop));
    if (rx->blockFill < rx->blockSize)
    {
        return BFSK_RX_NONE;
    }
    decode_block(rx);
    if (rx->state == BFSK_STATE_HEADER)
    {
        return finish_header(rx);
    }
    rx->bitsLeft -= rx->blockSize;
    if (rx->bitsLeft == 0U)
    {
        return finish_body(rx);
    }
    rx->blockSize = fec_block_size(rx->bitsLeft);
    return BFSK_RX_NONE;
}

static bfsk_rx_event_t process_hop(bfsk_rx_t *rx)
{
    update_metric(rx);
    if (rx->state != BFSK_STATE_BODY && find_sync(rx))
    {
        start_header(rx);
    }
    /* Each bit is handled one hop late, so that timing tracking can look ahead. */
    if (rx->state == BFSK_STATE_SEARCH || rx->hop != rx->nextBitHop + 1U)
    {
        return BFSK_RX_NONE;
    }
    const int32_t step          = track_timing(rx);
    const bfsk_rx_event_t event = take_bit(rx);
    rx->nextBitHop += BFSK_HOPS_PER_SYMBOL + (uint32_t)step;
    return event;
}

bfsk_rx_event_t bfsk_rx_push(bfsk_rx_t *rx, int32_t sample)
{
    /* [1] Multiply by each tone and add up. A matching tone piles up, anything
     * else averages out. cos + sin together make it phase-independent. */
    const float x  = (float)sample * PCM_SCALE;
    const uint32_t p = rx->tonePhase;
    float *acc     = rx->hops[rx->hop % BFSK_HOPS_PER_SYMBOL];

    if (rx->hopFill == 0U)
    {
        memset(acc, 0, sizeof(rx->hops[0]));
    }
    acc[0] += x * rx->cos0[p];
    acc[1] += x * rx->sin0[p];
    acc[2] += x * rx->cos1[p];
    acc[3] += x * rx->sin1[p];
    rx->tonePhase = (p + 1U) % BFSK_TONE_TABLE;

    if (++rx->hopFill < BFSK_HOP_SAMPLES)
    {
        return BFSK_RX_NONE;
    }
    rx->hopFill = 0U;
    const bfsk_rx_event_t event = process_hop(rx);
    rx->hop++;
    return event;
}
