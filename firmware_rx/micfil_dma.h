/*
 * micfil_dma.h - SPK0641 PDM mic capture on FRDM-MCXN236 using eDMA.
 *
 * The DMA engine endlessly fills a ring of MICFIL_NUM_BLOCKS blocks, each
 * MICFIL_BLOCK_SAMPLES samples long, with no CPU involvement. The CPU just
 * asks "is there a new block?" from the main loop.
 *
 * NOTE: the MCXN236 PDM FIFO is 32 bits wide (FSL_FEATURE_PDM_FIFO_WIDTH = 4),
 * so every sample is an int32_t, NOT an int16_t.
 */
#ifndef MICFIL_DMA_H_
#define MICFIL_DMA_H_
 
#include <stdint.h>
#include <stdbool.h>
 
#define MICFIL_SAMPLE_RATE_HZ   16000U
#define MICFIL_BLOCK_SAMPLES    128U   /* 128 / 16000 = 8 ms per block          */
#define MICFIL_NUM_BLOCKS       16U    /* ring depth: 16 x 8 ms = 128 ms of slack */
 
/* Initialise clocks-dependent PDM + eDMA and start capturing forever.
 * Call BOARD_InitHardware() first. Returns false if setup failed. */
bool micfil_dma_init(void);
 
/* Non-blocking. Returns a pointer to the oldest unread block
 * (MICFIL_BLOCK_SAMPLES int32_t values), or NULL if nothing new yet.
 * The block stays valid for about (MICFIL_NUM_BLOCKS - 1) * 8 ms. */
const int32_t *micfil_dma_get_block(void);
 
uint32_t micfil_dma_blocks_produced(void); /* total blocks DMA has finished   */
uint32_t micfil_dma_blocks_dropped(void);  /* blocks lost because CPU was slow */
uint32_t micfil_dma_fifo_errors(void);     /* PDM FIFO overflow events         */
 
#endif /* MICFIL_DMA_H_ */
 
