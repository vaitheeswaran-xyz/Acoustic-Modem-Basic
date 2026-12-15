/*
 * main.c - acoustic modem receiver for the FRDM-MCXN236.
 *
 *   mic -> PDM + eDMA ring (micfil_dma.c) -> receiver (bfsk_rx.c, fec.c) -> UART
 *
 * On /dev/ttyACM0 (115200 baud) you should see a status line every 5 s, and
 *   [sync] ...   when a message starts and its header is readable
 *   [RX] ...     when it ends: the text if the CRC is ok, otherwise the damaged
 *                text with a quality report
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>

#include "pin_mux.h"
#include "clock_config.h"
#include "board.h"
#include "fsl_debug_console.h"
#include "micfil_dma.h"
#include "bfsk_rx.h"

#if MICFIL_SAMPLE_RATE_HZ != BFSK_FS_HZ
#error "mic and receiver sample rates differ"
#endif

#define STATUS_PERIOD_MS 5000U

static volatile uint32_t s_ms = 0U;
static bfsk_rx_t s_rx;

void SysTick_Handler(void)
{
    s_ms++;
}

/* Same clock tree as phase2_main.c: 24 MHz crystal -> PLL1 122.88 MHz -> /10
 * = 12.288 MHz for the mic, an exact multiple of 16 kHz. */
static void init_hardware(void)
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
}

static void print_text(void)
{
    PUTCHAR('"');
    for (uint32_t i = 0U; i < s_rx.received; i++)
    {
        const uint8_t c = s_rx.payload[i];
        PUTCHAR((c >= 0x20U && c < 0x7FU) ? c : '.');
    }
    PRINTF("\"\r\n");
}

/* The text as received, with a ^ under every character that may be wrong. */
static void print_marked_text(void)
{
    PRINTF("  text     : ");
    print_text();
    PRINTF("  doubtful :  ");
    for (uint32_t i = 0U; i < s_rx.received; i++)
    {
        PUTCHAR(s_rx.doubtful[i] ? '^' : ' ');
    }
    PRINTF("\r\n");
}

/* The SDK's small PRINTF prints negative %d values as huge positive numbers. */
static void print_signed(float value)
{
    const int rounded = (int)(value + ((value < 0.0f) ? -0.5f : 0.5f));
    PRINTF("%s%u", (rounded < 0) ? "-" : "", (unsigned)abs(rounded));
}

static void print_tone(uint32_t freqHz, uint32_t bit)
{
    PRINTF("%u Hz ", (unsigned)freqHz);
    print_signed(s_rx.toneDb[bit]);
    PRINTF(" dB (clarity ");
    print_signed(s_rx.clarityDb[bit]);
    PRINTF(")");
}

/* e.g. "1800 Hz -38 dB (clarity 4), 2400 Hz -31 dB (clarity 15)" */
static void print_tones(void)
{
    print_tone(BFSK_F0_HZ, 0U);
    PRINTF(", ");
    print_tone(BFSK_F1_HZ, 1U);
    PRINTF("\r\n");
}

static void print_sync_quality(void)
{
    PRINTF("  sync     : %u%% match, %u of %u start bits wrong\r\n", (unsigned)(s_rx.score * 100.0f),
           (unsigned)s_rx.syncErrors, (unsigned)BFSK_SYNC_SYMBOLS);
    PRINTF("  tones    : ");
    print_tones();
}

/* Prints e.g. "2.7% (3 of 112)". */
static void print_bit_errors(void)
{
    const uint32_t permille = s_rx.codedBits ? (s_rx.repairedBits * 1000U) / s_rx.codedBits : 0U;
    PRINTF("%u.%u%% (%u of %u)", (unsigned)(permille / 10U), (unsigned)(permille % 10U),
           (unsigned)s_rx.repairedBits, (unsigned)s_rx.codedBits);
}

/* The CRC is ok, so the decoded text is what was sent, and comparing it with
 * what was heard gives the true bit error rate on air. */
static void print_good(void)
{
    PRINTF("[RX] CRC ok, %u bytes, repaired bits ", (unsigned)s_rx.length);
    print_bit_errors();
    PRINTF(": ");
    print_text();
}

/* Here the text itself is uncertain, so the bit error rate is only an estimate. */
static void print_damaged(void)
{
    print_marked_text();
    print_sync_quality();
    PRINTF("  est. BER : ~");
    print_bit_errors();
    PRINTF("\r\n");
}

static void report(bfsk_rx_event_t event)
{
    switch (event)
    {
        case BFSK_RX_SYNC:
            PRINTF("[sync] %u bytes coming, score=%u%%, ", (unsigned)s_rx.length, (unsigned)(s_rx.score * 100.0f));
            print_tones();
            break;
        case BFSK_RX_FRAME_OK:
            print_good();
            break;
        case BFSK_RX_CRC_FAIL:
            PRINTF("[RX] CRC FAILED, %u bytes - beyond repair, text below is unverified\r\n", (unsigned)s_rx.length);
            print_damaged();
            break;
        case BFSK_RX_SIGNAL_LOST:
            PRINTF("[RX] SIGNAL LOST - got %u of %u bytes, unverified\r\n", (unsigned)s_rx.received,
                   (unsigned)s_rx.length);
            print_damaged();
            break;
        case BFSK_RX_BAD_HEADER:
            PRINTF("[RX] BAD HEADER - heard a message start, but not its length\r\n");
            break;
        default:
            break;
    }
}

int main(void)
{
    init_hardware();
    PRINTF("\r\nAcoustic modem receiver, format v2, %u/%u Hz, %u baud\r\n", (unsigned)BFSK_F0_HZ, (unsigned)BFSK_F1_HZ,
           (unsigned)BFSK_BAUD);

    bfsk_rx_init(&s_rx);
    SysTick_Config(SystemCoreClock / 1000U);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk; /* cycle counter, for the CPU load figure */
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    if (!micfil_dma_init())
    {
        PRINTF("micfil_dma_init FAILED\r\n");
        while (1)
        {
        }
    }

    uint32_t lastStatusMs = s_ms;
    uint32_t lastDropped  = 0U;
    uint32_t blocks       = 0U;
    uint32_t busyCycles   = 0U;
    uint32_t slowest      = 0U; /* cycles for the slowest single sample (a decoded block) */
    int32_t peak          = 0;

    while (1)
    {
        const int32_t *block = micfil_dma_get_block();
        if (block != NULL)
        {
            /* Missing samples would shift every later bit, so start clean. */
            const uint32_t dropped = micfil_dma_blocks_dropped();
            if (dropped != lastDropped)
            {
                lastDropped = dropped;
                bfsk_rx_init(&s_rx);
                PRINTF("[drop] receiver restarted\r\n");
            }

            for (uint32_t i = 0U; i < MICFIL_BLOCK_SAMPLES; i++)
            {
                const int32_t sample = block[i];
                const int32_t level  = abs(sample);
                if (level > peak)
                {
                    peak = level;
                }
                const uint32_t t0           = DWT->CYCCNT;
                const bfsk_rx_event_t event = bfsk_rx_push(&s_rx, sample);
                const uint32_t cycles       = DWT->CYCCNT - t0;
                busyCycles += cycles;
                if (cycles > slowest)
                {
                    slowest = cycles;
                }
                report(event);
            }
            blocks++;
        }

        if ((s_ms - lastStatusMs) >= STATUS_PERIOD_MS)
        {
            lastStatusMs = s_ms;
            /* load = cycles used / cycles available in that many 8 ms blocks */
            const uint32_t available = blocks * (SystemCoreClock / (MICFIL_SAMPLE_RATE_HZ / MICFIL_BLOCK_SAMPLES));
            PRINTF("[status] peak=%u/1000 rxload=%u/1000 slowest=%uus dropped=%u fifoErr=%u\r\n",
                   (unsigned)(peak / 2147484), (unsigned)(available ? busyCycles / (available / 1000U) : 0U),
                   (unsigned)(slowest / (SystemCoreClock / 1000000U)),
                   (unsigned)lastDropped, (unsigned)micfil_dma_fifo_errors());
            peak       = 0;
            blocks     = 0U;
            busyCycles = 0U;
        }
    }
}
