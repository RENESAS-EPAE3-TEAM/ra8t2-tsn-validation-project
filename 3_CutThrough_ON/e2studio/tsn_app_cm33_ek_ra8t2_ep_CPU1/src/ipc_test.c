/***********************************************************************************************************************
 * File Name    : ipc_test.c
 * Description  : Step 4 test of the inter-core channel (ipc_shm.h), run from the CPU1 console.
 *
 *   CPU1 sends ECHO_REQ with a sequence number and its DWT cycle stamp, CPU0 sends each one back.
 *   CPU1 checks every reply (in order, payload intact) and measures the round trip on its own clock.
 *   CPU1 starts the test because the console is on CPU1; both ring directions are exercised either way.
 *
 *   "ipc"                       shared block state, CPU0 alive tick and echo count
 *   "ipc test [count] [window]" count messages (default 1000000), at most window in flight (default 1,
 *                               i.e. pure round-trip latency; up to IPC_RING_SLOTS for throughput)
 **********************************************************************************************************************/
#include "ipc_test.h"
#include "ipc_shm.h"
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT/SEGGER_RTT.h"

#define IPC_TEST_DEFAULT_COUNT  (1000000UL)
#define IPC_TEST_YIELD_EVERY    (256U)      /* let same-priority tasks (gPTP) run during a long test */
#define IPC_TEST_HIST_BINS      (5U)

/* Upper bound of each latency bucket; the last bucket is everything above the previous bound.
 * Separates the channel itself (us range) from CPU1 being preempted by an ISR or a task (up to a tick). */
static const uint32_t s_hist_limit_ns[IPC_TEST_HIST_BINS - 1U] = { 5000U, 20000U, 100000U, 500000U };

static void ipc_cycle_counter_enable (void)
{
    DCB->DEMCR |= DCB_DEMCR_TRCENA_Msk;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint32_t ipc_cycles_to_ns (uint32_t cycles)
{
    return (uint32_t) (((uint64_t) cycles * 1000000000ULL) / SystemCoreClock);
}

void ipc_test_print_status (void)
{
    SEGGER_RTT_printf(0, "ipc: base 0x%08X magic 0x%08X %s\r\n", (unsigned) IPC_SHM_BASE,
                      (unsigned) IPC_SHM->magic, ipc_shm_ready() ? "ready" : "NOT ready");
    if (!ipc_shm_ready())
    {
        return;
    }

    SEGGER_RTT_printf(0, "ipc: cpu0 tick %u echo %u\r\n",
                      (unsigned) IPC_SHM->cpu0_tick, (unsigned) IPC_SHM->cpu0_echo_count);
    SEGGER_RTT_printf(0, "ipc: to_cpu0 h%u t%u to_cpu1 h%u t%u\r\n",
                      (unsigned) IPC_SHM->to_cpu0.head, (unsigned) IPC_SHM->to_cpu0.tail,
                      (unsigned) IPC_SHM->to_cpu1.head, (unsigned) IPC_SHM->to_cpu1.tail);
}

void ipc_test_run (uint32_t count, uint32_t window)
{
    ipc_msg_t msg;
    uint32_t  sent      = 0U;
    uint32_t  recv      = 0U;
    uint32_t  out_order = 0U;
    uint32_t  bad       = 0U;
    uint32_t  lat_min   = UINT32_MAX;
    uint32_t  lat_max   = 0U;
    uint64_t  lat_sum   = 0U;
    uint32_t  stale     = 0U;
    uint32_t  hist[IPC_TEST_HIST_BINS] = {0};   /* round trips per bucket, see s_hist_limit_ns */

    if (!ipc_shm_ready())
    {
        ipc_test_print_status();
        return;
    }

    if (0U == count)
    {
        count = IPC_TEST_DEFAULT_COUNT;
    }
    if ((0U == window) || (window > IPC_RING_SLOTS))
    {
        window = (0U == window) ? 1U : IPC_RING_SLOTS;
    }

    /* Replies left over from an aborted run would look out of order. */
    while (ipc_ring_pop(&IPC_SHM->to_cpu1, &msg))
    {
        stale++;
    }

    ipc_cycle_counter_enable();

    uint32_t hist_limit_cyc[IPC_TEST_HIST_BINS - 1U];
    for (uint32_t i = 0U; i < (IPC_TEST_HIST_BINS - 1U); i++)
    {
        hist_limit_cyc[i] = (uint32_t) (((uint64_t) s_hist_limit_ns[i] * SystemCoreClock) / 1000000000ULL);
    }

    SEGGER_RTT_printf(0, "ipc test: %u msgs, window %u, core %u Hz\r\n",
                      (unsigned) count, (unsigned) window, (unsigned) SystemCoreClock);

    uint32_t echo_before = IPC_SHM->cpu0_echo_count;
    uint32_t t_start     = DWT->CYCCNT;
    uint32_t t_last_rx   = t_start;
    uint32_t ms_start    = xTaskGetTickCount();

    while (recv < count)
    {
        while ((sent < count) && ((sent - recv) < window))
        {
            msg.type    = IPC_MSG_ECHO_REQ;
            msg.seq     = sent;
            msg.word[0] = DWT->CYCCNT;
            msg.word[1] = ~sent;
            msg.word[2] = sent * 2654435761U;   /* payload check */
            if (!ipc_ring_push(&IPC_SHM->to_cpu0, &msg))
            {
                break;
            }
            sent++;
        }

        if (ipc_ring_pop(&IPC_SHM->to_cpu1, &msg))
        {
            uint32_t now = DWT->CYCCNT;
            uint32_t lat = now - msg.word[0];

            if ((IPC_MSG_ECHO_RSP != msg.type) || (msg.word[1] != ~msg.seq) ||
                (msg.word[2] != (msg.seq * 2654435761U)))
            {
                bad++;
            }
            if (msg.seq != recv)
            {
                out_order++;
            }

            lat_min  = (lat < lat_min) ? lat : lat_min;
            lat_max  = (lat > lat_max) ? lat : lat_max;
            lat_sum += lat;
            recv++;

            uint32_t bin = 0U;
            while ((bin < (IPC_TEST_HIST_BINS - 1U)) && (lat > hist_limit_cyc[bin]))
            {
                bin++;
            }
            hist[bin]++;
            t_last_rx = now;

            if (0U == (recv % IPC_TEST_YIELD_EVERY))
            {
                taskYIELD();
            }
        }
        else if ((DWT->CYCCNT - t_last_rx) > SystemCoreClock)
        {
            /* 1 s with no reply: CPU0 is not echoing. */
            break;
        }
    }

    uint32_t ms = xTaskGetTickCount() - ms_start;

    SEGGER_RTT_printf(0, "ipc test: sent %u recv %u lost %u\r\n",
                      (unsigned) sent, (unsigned) recv, (unsigned) (sent - recv));
    SEGGER_RTT_printf(0, "ipc test: out_of_order %u bad %u stale %u\r\n",
                      (unsigned) out_order, (unsigned) bad, (unsigned) stale);
    SEGGER_RTT_printf(0, "ipc test: cpu0 echoed %u\r\n",
                      (unsigned) (IPC_SHM->cpu0_echo_count - echo_before));
    if (recv > 0U)
    {
        SEGGER_RTT_printf(0, "ipc test: rtt ns min %u avg %u max %u\r\n",
                          (unsigned) ipc_cycles_to_ns(lat_min),
                          (unsigned) ipc_cycles_to_ns((uint32_t) (lat_sum / recv)),
                          (unsigned) ipc_cycles_to_ns(lat_max));
        SEGGER_RTT_printf(0, "ipc test: <=5us %u <=20us %u <=100us %u\r\n",
                          (unsigned) hist[0], (unsigned) hist[1], (unsigned) hist[2]);
        SEGGER_RTT_printf(0, "ipc test: <=500us %u >500us %u\r\n", (unsigned) hist[3], (unsigned) hist[4]);
    }
    SEGGER_RTT_printf(0, "ipc test: %u ms, %u msg/s\r\n", (unsigned) ms,
                      (unsigned) ((0U == ms) ? 0U : (uint32_t) (((uint64_t) recv * 1000U) / ms)));
    SEGGER_RTT_printf(0, "ipc test: %s\r\n",
                      ((recv == count) && (0U == out_order) && (0U == bad)) ? "PASS" : "FAIL");
}
