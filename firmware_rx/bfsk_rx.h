/*
 * bfsk_rx.h - streaming BFSK receiver (microphone samples in, messages out).
 *
 * Plain C with no NXP dependencies, so the exact same code runs on the board
 * and in the PC tests (tests/test_bfsk_rx.py).
 *
 *   sample -> [1] correlate with 1800 / 2400 Hz, in 1/8-symbol "hops"
 *          -> [2] soft metric d: -1 = surely bit 0, +1 = surely bit 1
 *          -> [3] SEARCH: match the last 27 symbols to preamble + Barker-11
 *          -> [4] HEADER: 44 coded bits -> payload length, checked by CRC-8
 *          -> [5] BODY:   coded blocks -> Viterbi -> text, checked by CRC-16
 *
 * Frame format: host_tx/modem_protocol.py and fec.h.
 */
#ifndef BFSK_RX_H_
#define BFSK_RX_H_

#include <stdint.h>

#include "fec.h"

#define BFSK_FS_HZ           16000U
#define BFSK_BAUD            100U
#define BFSK_F0_HZ           1800U /* bit 0 */
#define BFSK_F1_HZ           2400U /* bit 1 */
#define BFSK_HOPS_PER_SYMBOL 8U
#define BFSK_HOP_SAMPLES     (BFSK_FS_HZ / BFSK_BAUD / BFSK_HOPS_PER_SYMBOL) /* 20 */
#define BFSK_SYNC_SYMBOLS    27U  /* 16 preamble + 11 Barker */
#define BFSK_HEADER_BITS     44U
#define BFSK_MAX_PAYLOAD     255U
#define BFSK_TONE_TABLE      80U  /* both tones repeat exactly every 80 samples */
#define BFSK_RING            256U /* power of two, > 27 symbols * 8 hops */

typedef enum
{
    BFSK_RX_NONE = 0,    /* nothing to report (almost every call)          */
    BFSK_RX_SYNC,        /* frame found and its length is known            */
    BFSK_RX_FRAME_OK,    /* payload[0..length-1] is valid                  */
    BFSK_RX_CRC_FAIL,    /* payload[] is complete but could not be repaired */
    BFSK_RX_SIGNAL_LOST, /* tones vanished; payload[] is partial           */
    BFSK_RX_BAD_HEADER,  /* frame start heard, but its header was unreadable */
} bfsk_rx_event_t;

typedef enum
{
    BFSK_STATE_SEARCH = 0,
    BFSK_STATE_HEADER,
    BFSK_STATE_BODY,
} bfsk_rx_state_t;

typedef struct
{
    /* [1] correlators */
    float cos0[BFSK_TONE_TABLE], sin0[BFSK_TONE_TABLE];
    float cos1[BFSK_TONE_TABLE], sin1[BFSK_TONE_TABLE];
    uint32_t tonePhase;                  /* index into the tables          */
    uint32_t hopFill;                    /* samples in the current hop     */
    float hops[BFSK_HOPS_PER_SYMBOL][4]; /* I0 Q0 I1 Q1 of the last 8 hops */

    /* [2] history, indexed by hop number */
    float metric[BFSK_RING];
    float energy[BFSK_RING];             /* total of both tones            */
    uint32_t hop;

    /* [3] best sync candidate so far */
    float bestScore;                     /* 0 = no candidate               */
    uint32_t bestHop;

    /* [4] + [5] current frame */
    bfsk_rx_state_t state;
    uint32_t nextBitHop;                 /* hop at which the next bit ends */
    float timing;                        /* > 0: bits end later than we think */
    float balance;                       /* 2400/1800 Hz energy ratio that
                                          * separates a 1 from a 0 here    */
    float syncEnergy;
    uint32_t quietSymbols;
    uint32_t bitsLeft;                   /* coded body bits still to come  */
    uint32_t blockSize;
    uint32_t blockFill;
    int8_t block[FEC_MAX_BLOCK];         /* soft bits in on-air order      */
    uint32_t codedFill;
    int8_t coded[2U * FEC_MAX_STEPS];    /* soft bits in code order        */
    fec_viterbi_t viterbi;

    /* results */
    float score;                         /* sync quality of this frame, 0-1 */
    uint32_t length;
    uint32_t received;                   /* payload bytes delivered        */
    uint8_t payload[FEC_MAX_DATA + 1U];  /* NUL-terminated for printing    */

    /* quality report */
    uint32_t syncErrors;                 /* wrong bits out of the 27       */
    float toneDb[2];                     /* loudness of [0] 1800 and [1] 2400 Hz
                                          * over the sync word, dB below full scale */
    float clarityDb[2];                  /* how far each tone stands above the other
                                          * one during its own bits; near 0 = errors */
    uint32_t codedBits;                  /* coded bits that were decoded   */
    uint32_t repairedBits;               /* of those, how many disagree with the
                                          * decoded text. CRC ok: the exact number
                                          * of bit errors on air. Else: an estimate. */
    uint8_t doubtful[BFSK_MAX_PAYLOAD + 1U]; /* 1 = payload[i] may be wrong */
} bfsk_rx_t;

void bfsk_rx_init(bfsk_rx_t *rx);

/* Feed one microphone sample (full 32-bit scale). */
bfsk_rx_event_t bfsk_rx_push(bfsk_rx_t *rx, int32_t sample);

#endif /* BFSK_RX_H_ */
