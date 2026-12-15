/*
 * micfil_dma.c - PDM mic -> eDMA -> ring of blocks (no CPU per sample).
 *
 * Setup sequence mirrors NXP's pdm_edma_transfer example for this board,
 * except the DMA runs a looping chain of MICFIL_NUM_BLOCKS transfers.
 */
#include "micfil_dma.h"
 
#include "board.h"
#include "clock_config.h"
#include "fsl_debug_console.h"
#include "fsl_edma.h"
#include "fsl_pdm.h"
#include "fsl_pdm_edma.h"
 
/* ---- Board / driver settings (values taken from NXP's frdmmcxn236 app.h) ---- */
#define MIC_PDM               PDM
#define MIC_PDM_ERROR_IRQn    PDM_EVENT_IRQn
#define MIC_PDM_CLK_FREQ      CLOCK_GetMicfilClkFreq()
#define MIC_FIFO_WATERMARK    (4U)
#define MIC_QUALITY_MODE      kPDM_QualityModeHigh
#define MIC_CIC_OSR           (0U)
#define MIC_CHANNEL           (1U)                 /* onboard mic; channel 0 reads only zeros */
#define MIC_GAIN              kPDM_DfOutputGain4   /* tune later (0..15)      */
 
#define MIC_EDMA              DMA0
#define MIC_EDMA_CHANNEL      (0U)
#define MIC_EDMA_REQUEST      kDma0RequestMuxMicfil0FifoRequest
 
#define BLOCK_BYTES           (MICFIL_BLOCK_SAMPLES * sizeof(int32_t))
 
/* ---- Memory ---- */
/* The ring itself: NUM_BLOCKS rows of BLOCK_SAMPLES int32 each. */
AT_NONCACHEABLE_SECTION_ALIGN(static int32_t s_ring[MICFIL_NUM_BLOCKS][MICFIL_BLOCK_SAMPLES], 4);
AT_NONCACHEABLE_SECTION_ALIGN(static pdm_edma_handle_t s_pdmHandle, 4);
AT_NONCACHEABLE_SECTION_ALIGN(static edma_handle_t s_dmaHandle, 4);
/* eDMA "transfer control descriptors": one per block, must be 32-byte aligned. */
AT_QUICKACCESS_SECTION_DATA_ALIGN(static edma_tcd_t s_tcd[MICFIL_NUM_BLOCKS], 32U);
 
/* One descriptor per block, chained in a circle (filled in micfil_dma_init). */
static pdm_edma_transfer_t s_xfer[MICFIL_NUM_BLOCKS];
 
/* ---- Shared between ISR and main loop ---- */
static volatile uint32_t s_produced   = 0U; /* blocks DMA has completed */
static volatile uint32_t s_fifoErrors = 0U;
static uint32_t s_consumed = 0U;            /* blocks main loop has read */
static uint32_t s_dropped  = 0U;
 
static const pdm_config_t s_pdmConfig = {
    .enableDoze        = false,
    .fifoWatermark     = MIC_FIFO_WATERMARK,
    .qualityMode       = MIC_QUALITY_MODE,
    .cicOverSampleRate = MIC_CIC_OSR,
};
 
static const pdm_channel_config_t s_channelConfig = {
    .outputCutOffFreq = kPDM_DcRemoverCutOff40Hz, /* removes DC offset; 40 Hz << 1800 Hz */
    .gain             = MIC_GAIN,
};
 
/* Called by the driver (in interrupt context) every time ONE block is full. */
static void micDmaCallback(PDM_Type *base, pdm_edma_handle_t *handle, status_t status, void *userData)
{
    s_produced++;
}
 
/* PDM error interrupt: FIFO overflow means the DMA could not keep up. */
void PDM_EVENT_IRQHandler(void)
{
    uint32_t status = PDM_GetFifoStatus(MIC_PDM);
    if (status != 0U)
    {
        PDM_ClearFIFOStatus(MIC_PDM, status);
        s_fifoErrors++;
    }
    status = PDM_GetRangeStatus(MIC_PDM);
    if (status != 0U)
    {
        PDM_ClearRangeStatus(MIC_PDM, status);
    }
    SDK_ISR_EXIT_BARRIER;
}
 
bool micfil_dma_init(void)
{
    edma_config_t dmaConfig = {0};
 
    /* 1. eDMA controller + channel, routed to the PDM FIFO request. */
    EDMA_GetDefaultConfig(&dmaConfig);
    EDMA_Init(MIC_EDMA, &dmaConfig);
    EDMA_CreateHandle(&s_dmaHandle, MIC_EDMA, MIC_EDMA_CHANNEL);
#if defined(FSL_FEATURE_EDMA_HAS_CHANNEL_MUX) && FSL_FEATURE_EDMA_HAS_CHANNEL_MUX
    EDMA_SetChannelMux(MIC_EDMA, MIC_EDMA_CHANNEL, MIC_EDMA_REQUEST);
#endif
 
    /* 2. PDM peripheral. */
    PDM_Init(MIC_PDM, &s_pdmConfig);
    PDM_TransferCreateHandleEDMA(MIC_PDM, &s_pdmHandle, micDmaCallback, NULL, &s_dmaHandle);
    PDM_TransferInstallEDMATCDMemory(&s_pdmHandle, s_tcd, MICFIL_NUM_BLOCKS);
    PDM_TransferSetChannelConfigEDMA(MIC_PDM, &s_pdmHandle, MIC_CHANNEL, &s_channelConfig);
 
    if (PDM_SetSampleRateConfig(MIC_PDM, MIC_PDM_CLK_FREQ, MICFIL_SAMPLE_RATE_HZ) != kStatus_Success)
    {
        PRINTF("PDM sample-rate config failed\r\n");
        return false;
    }
    PDM_EnableInterrupts(MIC_PDM, kPDM_ErrorInterruptEnable);
    EnableIRQ(MIC_PDM_ERROR_IRQn);
 
    /* 3. Build a circular linked list of transfers: 0 -> 1 -> 2 -> 3 -> 0 ... */
    for (uint32_t i = 0U; i < MICFIL_NUM_BLOCKS; i++)
    {
        s_xfer[i].data         = (volatile uint8_t *)s_ring[i];
        s_xfer[i].dataSize     = BLOCK_BYTES;
        s_xfer[i].linkTransfer = &s_xfer[(i + 1U) % MICFIL_NUM_BLOCKS];
    }
 
    /* 4. Go. This returns immediately; the DMA now runs forever. */
    return (PDM_TransferReceiveEDMA(MIC_PDM, &s_pdmHandle, &s_xfer[0]) == kStatus_Success);
}
 
const int32_t *micfil_dma_get_block(void)
{
    uint32_t produced = s_produced; /* snapshot once; ISR may bump it any time */
 
    if (produced == s_consumed)
    {
        return NULL; /* nothing new */
    }
 
    /* If the DMA has lapped us, the oldest blocks are already overwritten.
     * Skip to the newest complete block and remember how many we lost. */
    if ((produced - s_consumed) >= MICFIL_NUM_BLOCKS)
    {
        uint32_t newest = produced - 1U;
        s_dropped += newest - s_consumed;
        s_consumed = newest;
    }
 
    const int32_t *block = s_ring[s_consumed % MICFIL_NUM_BLOCKS];
    s_consumed++;
    return block;
}
 
uint32_t micfil_dma_blocks_produced(void) { return s_produced; }
uint32_t micfil_dma_blocks_dropped(void)  { return s_dropped; }
uint32_t micfil_dma_fifo_errors(void)     { return s_fifoErrors; }
 
