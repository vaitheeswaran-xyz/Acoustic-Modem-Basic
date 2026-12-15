/*
 * phase2_main.c - Phase 2 bring-up: live peak meter + sample-rate check.
 *
 * What you should see on /dev/ttyACM0:
 *   1. A rate check after 2 s: blocks should be ~250 (128 samples @ 16 kHz = 125 blocks/s).
 *   2. Every 250 ms: raw peak of the 32-bit samples. Quiet room = small number,
 *      clap / tone from laptop = big number.
 */
#include <stdint.h>
#include <stdlib.h>

#include "pin_mux.h"
#include "clock_config.h"
#include "board.h"
#include "fsl_pdm.h"
#include "fsl_debug_console.h"
#include "micfil_dma.h"

static volatile uint32_t s_ms = 0U; /* millisecond counter bumped by SysTick */

void SysTick_Handler(void)
{
    s_ms++;
}

int main(void)
{
    CLOCK_SetClkDiv(kCLOCK_DivFlexcom4Clk, 4u);
    CLOCK_AttachClk(BOARD_DEBUG_UART_CLK_ATTACH);

    BOARD_InitPins();
    BOARD_InitBootClocks();
    BOARD_InitDebugConsole();
    CLOCK_SetupExtClocking(24000000U);
    const pll_setup_t pll1Setup = {
        .pllctrl = SCG_SPLLCTRL_SOURCE(0U) | SCG_SPLLCTRL_SELI(15U) | SCG_SPLLCTRL_SELP(31U),
        .pllndiv = SCG_SPLLNDIV_NDIV(25U),
        .pllpdiv = SCG_SPLLPDIV_PDIV(2U),
        .pllmdiv = SCG_SPLLMDIV_MDIV(512U),
        .pllRate = 122880000U,
    };
    CLOCK_SetPLL1Freq(&pll1Setup);
    CLOCK_SetClkDiv(kCLOCK_DivPLL1Clk0, 10U);
    CLOCK_AttachClk(kPLL1_CLK0_to_MICFILF);
    CLOCK_SetClkDiv(kCLOCK_DivMicfilFClk, 1U);
    PRINTF("\r\nPhase 2: PDM mic eDMA capture\r\n");

    if (!micfil_dma_init())
    {
        PRINTF("micfil_dma_init FAILED\r\n");
        while (1)
        {
        }
    }

    SysTick_Config(SystemCoreClock / 1000U); /* 1 ms tick */
    PRINTF("core clock = %u Hz\r\n", (unsigned)SystemCoreClock);

    uint32_t startMs = s_ms;
    uint32_t startBlocks = micfil_dma_blocks_produced();
    bool rateChecked = false;
    bool rawDumped = false;
    uint32_t lastPrintMs = s_ms;
    int32_t peakRaw = 0;

    while (1)
    {
        const int32_t *block = micfil_dma_get_block();

        if (block != NULL)
        {
            /* One-time dump of raw words so we can see how the 32-bit
             * sample is laid out (24-bit right-aligned? left-aligned?). */
            if (!rawDumped)
            {
                rawDumped = true;
                PRINTF("first raw words:");
                for (int i = 0; i < 8; i++)
                {
                    PRINTF(" 0x%08X", (unsigned)block[i]);
                }
                PRINTF("\r\n");
            }

            /* Track the largest |sample| seen since the last print. */
            for (uint32_t i = 0U; i < MICFIL_BLOCK_SAMPLES; i++)
            {
                int32_t a = abs(block[i]);
                if (a > peakRaw)
                {
                    peakRaw = a;
                }
            }
        }

        uint32_t now = s_ms;

        /* Sample-rate sanity check, once, after 2 seconds. */
        if (!rateChecked && (now - startMs) >= 2000U)
        {
            rateChecked = true;
            PRINTF("rate check: %u blocks in %u ms (expect %u)\r\n",
                   (unsigned)(micfil_dma_blocks_produced() - startBlocks),
                   (unsigned)(now - startMs),
                   (unsigned)((now - startMs) * MICFIL_SAMPLE_RATE_HZ / MICFIL_BLOCK_SAMPLES / 1000U));
        }

        /* Print the peak 4 times a second (UART is slow, don't print more). */
        if ((now - lastPrintMs) >= 250U)
        {
            lastPrintMs = now;
            PRINTF("peak=%d  dropped=%u  fifoErr=%u\r\n",
                   (int)peakRaw,
                   (unsigned)micfil_dma_blocks_dropped(),
                   (unsigned)micfil_dma_fifo_errors());
            peakRaw = 0;
        }
    }
}
