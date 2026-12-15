/* Test-only wrapper so Python can run the real receiver over a whole buffer. */
#include <math.h>
#include <string.h>
#include "../bfsk_rx.h"

static bfsk_rx_t s_rx;

typedef struct
{
    int32_t event;
    uint32_t sampleIndex;
    float score;
    uint32_t length;
    uint8_t payload[256];
    uint32_t received, codedBits, repairedBits, syncErrors;
    uint8_t doubtful[256];
    float toneDb[2], clarityDb[2];
} shim_event_t;

int shim_run(const int32_t *x, uint32_t n, shim_event_t *out, int maxOut)
{
    int count = 0;
    bfsk_rx_init(&s_rx);
    for (uint32_t i = 0; i < n; i++)
    {
        bfsk_rx_event_t e = bfsk_rx_push(&s_rx, x[i]);
        if (e != BFSK_RX_NONE && count < maxOut)
        {
            out[count].event = e;
            out[count].sampleIndex = i;
            out[count].score = s_rx.score;
            out[count].length = s_rx.length;
            memcpy(out[count].payload, s_rx.payload, 256);
            out[count].received       = s_rx.received;
            out[count].codedBits      = s_rx.codedBits;
            out[count].repairedBits   = s_rx.repairedBits;
            out[count].syncErrors     = s_rx.syncErrors;
            memcpy(out[count].doubtful, s_rx.doubtful, 256);
            memcpy(out[count].toneDb, s_rx.toneDb, sizeof(s_rx.toneDb));
            memcpy(out[count].clarityDb, s_rx.clarityDb, sizeof(s_rx.clarityDb));
            count++;
        }
    }
    return count;
}

/* After shim_run: 1 if the soft-metric history holds no NaN or infinity. */
int shim_metrics_finite(void)
{
    for (uint32_t i = 0; i < BFSK_RING; i++)
    {
        if (!isfinite(s_rx.metric[i]))
        {
            return 0;
        }
    }
    return 1;
}
