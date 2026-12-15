/*
 * fec.h - error detection and correction for frame format v2.
 *
 * The same format is implemented in host_tx/modem_protocol.py. Change both or
 * neither. Plain C, no NXP dependencies.
 *
 * Code: convolutional, rate 1/2, constraint length 7, polynomials 171/133
 * (octal), second output inverted. Decoder: soft-decision Viterbi.
 */
#ifndef FEC_H_
#define FEC_H_

#include <stdint.h>

#define FEC_STATES     64U
#define FEC_TAIL_BITS  6U    /* zero bits that bring the encoder back to state 0 */
#define FEC_MAX_DATA   257U  /* 255 characters + CRC-16                          */
#define FEC_MAX_STEPS  (FEC_MAX_DATA * 8U + FEC_TAIL_BITS)
#define FEC_BLOCK_BITS 128U  /* interleaver block                                */
#define FEC_MAX_BLOCK  (2U * FEC_BLOCK_BITS)

uint8_t fec_crc8(uint8_t crc, uint8_t byte);     /* poly 0x07   */
uint16_t fec_crc16(uint16_t crc, uint8_t byte);  /* poly 0x1021 */

/* Coded bits in the next interleaver block when `remaining` are still to come. */
uint32_t fec_block_size(uint32_t remaining);

/* Undo the transmitter's shuffling: in[] is in on-air order. */
void fec_deinterleave(const int8_t *in, int8_t *out, uint32_t count);

typedef struct
{
    int32_t metric[FEC_STATES];
    uint8_t sent[FEC_STATES];       /* pair sent when entering a state from its
                                     * even predecessor; the odd one sends the opposite */
    uint64_t choice[FEC_MAX_STEPS]; /* one bit per state: which predecessor won */
    uint32_t steps;
} fec_viterbi_t;

void fec_viterbi_start(fec_viterbi_t *v);

/* Feed one pair of soft values, -127 (surely 0) ... +127 (surely 1). */
void fec_viterbi_step(fec_viterbi_t *v, int8_t first, int8_t second);

/* Trace the best path back. complete = 1 if the tail bits have been fed.
 * Writes steps / 8 whole bytes, MSB first. */
void fec_viterbi_finish(const fec_viterbi_t *v, int complete, uint8_t *bytes);

/* One encoder step, used to count which received bits had to be repaired.
 * Returns the two sent bits as 0bAB (A was sent first). */
uint32_t fec_encode_step(uint32_t *state, uint32_t bit);

#endif /* FEC_H_ */
