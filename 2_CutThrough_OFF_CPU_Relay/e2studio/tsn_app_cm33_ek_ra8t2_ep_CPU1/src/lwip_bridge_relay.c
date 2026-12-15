/***********************************************************************************************************************
 * File Name    : lwip_bridge_relay.c
 * Description  : Bridge role -- raw L2 frame relay, see lwip_bridge_relay.h.
 *
 *   Relays both directions (port0<->port1), not just port0->port1: IP
 *   traffic is not actually one-way even when the application data only
 *   flows GM->Slave, because the GM's lwIP stack must ARP-resolve the
 *   Slave's IP first. That ARP request goes downstream (port0->port1, fine),
 *   but the Slave's ARP reply comes back upstream (port1->port0) -- a
 *   one-way relay silently drops it, so the GM's ARP resolution never
 *   completes and it can never actually send data. Confirmed by testing:
 *   with a one-way relay, "[traffic-udp]"/"[traffic-tcp]" on the Slave
 *   stayed at 0 forever even with the GM's "enable lwip" confirmed running.
 **********************************************************************************************************************/
#include "lwip_bridge_relay.h"
#include "hw_adapt.h"
#include "app_ether.h"
#include "lwip/init.h"
#include "lwip_shared_ether.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "data_sets.h"        /* read_time_value(): synchronized gPTP clock */
#include "types.h"
#include "app_features_cfg.h"
#if APP_FEATURE_JOINT_BUILD
 #include "joint_feature.h"
#endif
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"
#include <string.h>

extern uint8_t g_ether0_mac_address[6];
extern uint8_t g_ether1_mac_address[6];

#define BRIDGE_RELAY_PORT_A  (0U)
#define BRIDGE_RELAY_PORT_B  (1U)
#define ETHERTYPE_IPV4       (0x0800U)   /* real lwIP application traffic */

static bool     s_hooked_up = false;
static uint32_t s_relay_frames[2] = {0};   /* [0]=rx on A, [1]=rx on B -- IPv4 only, see below */

/* ---- Non-real-time transmit queue -------------------------------------------------------------------------------------
 * The RX pump task also carries gPTP and the Joint FEEDBACKs; sending from it (53 us in the driver per frame, under the TX
 * mutex that gPTP and Joint share) made the real-time traffic wait for the laptop's. Now the handlers only copy the frame
 * into one of NRT_QUEUE_DEPTH slots (or drop it when none is free), and this task sends. Priority 1 (the lowest used, equal
 * to the console and the lwIP main thread), and a send is only started in the part of the 1 ms cycle where the Joint and
 * gPTP transmitters are not at work: not in [NRT_BUSY_FROM_NS, NRT_BUSY_TO_NS). Where the frame leaves the port is
 * decided by the TAS gate of its class anyway; this is only about the CPU and the TX mutex. */
#define NRT_QUEUE_DEPTH      (16U)
#define NRT_FRAME_MAX        (1536U)
#define NRT_TASK_PRIORITY    (1)
#define NRT_TASK_STACK_WORDS (512U)
#define NRT_BUSY_FROM_NS     (100000UL)      /* the Joint COMMANDs start at 405 us and their FEEDBACKs follow until 850 us; a send that starts later than ~240 us can still be inside the driver (TX mutex held, task preempted) when the first COMMAND wants the mutex */
#define NRT_BUSY_TO_NS       (910000UL)
#define NRT_CYCLE_NS         (1000000UL)

typedef struct st_nrt_meta
{
    uint16_t len;
    uint8_t  tx_port;
    uint8_t  pad;
} nrt_meta_t;

static uint8_t *     s_nrt_pool;
static nrt_meta_t *  s_nrt_meta;
static QueueHandle_t s_nrt_free;
static QueueHandle_t s_nrt_full;
static uint32_t      s_nrt_dropped;
static uint32_t      s_nrt_peak;
static bool          s_nrt_ready;

/* Token bucket, 1/1000 frame units, refilled once per millisecond tick. Only the RX pump task calls nrt_enqueue(). */
#define NRT_BURST_MILLI      (4000UL)
/* In DTCM, zero at start (no initialiser: an initialised static grows .data and the gPTP servo of this project has been
 * seen to react to such layout changes). s_nrt_rate_set 0 = the default rate. */
static volatile uint32_t s_nrt_rate_pps BSP_PLACE_IN_SECTION(".stcm");
static volatile bool     s_nrt_rate_set BSP_PLACE_IN_SECTION(".stcm");
static uint32_t          s_nrt_tokens   BSP_PLACE_IN_SECTION(".stcm");
static TickType_t        s_nrt_last_tick BSP_PLACE_IN_SECTION(".stcm");
static uint32_t          s_nrt_policed  BSP_PLACE_IN_SECTION(".stcm");

void     lwip_nrt_set_rate(uint32_t pps) { s_nrt_rate_pps = pps; s_nrt_rate_set = true; }
uint32_t lwip_nrt_get_rate(void)         { return s_nrt_rate_set ? s_nrt_rate_pps : LWIP_NRT_DEFAULT_PPS; }
uint32_t lwip_nrt_policed(void)          { return s_nrt_policed; }

static bool nrt_police(void)
{
    uint32_t rate = lwip_nrt_get_rate();

    if (0U == rate) { return true; }

    TickType_t now = xTaskGetTickCount();
    uint32_t   ms  = (uint32_t) (now - s_nrt_last_tick);

    if (0U != ms)
    {
        s_nrt_last_tick = now;
        uint32_t add = (ms > 1000U) ? NRT_BURST_MILLI : (ms * rate);        /* rate frames/s = rate milli-frames per ms */

        s_nrt_tokens += add;
        if (s_nrt_tokens > NRT_BURST_MILLI) { s_nrt_tokens = NRT_BURST_MILLI; }
    }

    if (s_nrt_tokens < 1000U) { return false; }

    s_nrt_tokens -= 1000U;
    return true;
}

uint32_t lwip_nrt_dropped(void) { return s_nrt_dropped; }
uint32_t lwip_nrt_peak(void)    { return s_nrt_peak; }

static void nrt_enqueue(const uint8_t * frame, uint16_t len, uint8_t tx_port)
{
    uint8_t idx;

    if (!nrt_police())
    {
        s_nrt_policed++;
        return;
    }

    if ((!s_nrt_ready) || (len > NRT_FRAME_MAX) || (pdTRUE != xQueueReceive(s_nrt_free, &idx, 0)))
    {
        s_nrt_dropped++;
        return;
    }

    memcpy(&s_nrt_pool[(uint32_t) idx * NRT_FRAME_MAX], frame, len);
    s_nrt_meta[idx].len     = len;
    s_nrt_meta[idx].tx_port = tx_port;
    (void) xQueueSend(s_nrt_full, &idx, 0);

    uint32_t queued = (uint32_t) uxQueueMessagesWaiting(s_nrt_full);

    if (queued > s_nrt_peak) { s_nrt_peak = queued; }
}

static void nrt_task(void * pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    for (;;)
    {
        uint8_t idx;

        if (pdTRUE != xQueueReceive(s_nrt_full, &idx, portMAX_DELAY)) { continue; }

        TickType_t t0 = xTaskGetTickCount();

        for (;;)
        {
            uint32_t sec = 0U, nsec = 0U;

            if (err_successful != read_time_value(0U, &sec, &nsec)) { break; }

            uint32_t phase = nsec % NRT_CYCLE_NS;

            if ((phase < NRT_BUSY_FROM_NS) || (phase >= NRT_BUSY_TO_NS)) { break; }
            if ((xTaskGetTickCount() - t0) > 2U) { break; }          /* never wait longer than that */
            taskYIELD();
        }

        (void) app_ether_tx(s_nrt_meta[idx].tx_port, &s_nrt_pool[(uint32_t) idx * NRT_FRAME_MAX], s_nrt_meta[idx].len,
                            APP_ETHER_CLASS_LWIP);
        (void) xQueueSend(s_nrt_free, &idx, 0);
        vTaskDelay(1);      /* one frame per tick: a burst of frames back to back would still be on the wire when the Joint gate opens */
    }
}

static void nrt_start(void)
{
    if (s_nrt_ready) { return; }

    s_nrt_tokens    = NRT_BURST_MILLI;
    s_nrt_last_tick = xTaskGetTickCount();

    s_nrt_pool = (uint8_t *) pvPortMalloc((size_t) NRT_QUEUE_DEPTH * NRT_FRAME_MAX);
    s_nrt_meta = (nrt_meta_t *) pvPortMalloc(sizeof(nrt_meta_t) * NRT_QUEUE_DEPTH);
    s_nrt_free = xQueueCreate(NRT_QUEUE_DEPTH, sizeof(uint8_t));
    s_nrt_full = xQueueCreate(NRT_QUEUE_DEPTH, sizeof(uint8_t));

    if ((NULL == s_nrt_pool) || (NULL == s_nrt_meta) || (NULL == s_nrt_free) || (NULL == s_nrt_full) ||
        (pdPASS != xTaskCreate(nrt_task, "nrt tx", NRT_TASK_STACK_WORDS, NULL, NRT_TASK_PRIORITY, NULL)))
    {
        SEGGER_RTT_printf(0, "lwIP: non-real-time TX queue could not be created\r\n");
        return;
    }

    for (uint8_t i = 0U; i < NRT_QUEUE_DEPTH; i++) { (void) xQueueSend(s_nrt_free, &i, 0); }
    s_nrt_ready = true;
}

/* ---- Non-real-time host (Bridge): a laptop's iperf UDP can be aimed at every board ---------------------------------
 * The Bridge has no lwIP netif, so this is just enough of a host to be a UDP target: the address 192.168.10.(10 + the
 * Joint slot), an ARP answer for it, and a count of the datagrams that arrive for it. Replies go out the port they came
 * in on, through the same IPV 1 path as every other lwIP frame (and so under the same rate limiter). */
#define NRT_HOST_BASE   (10U)

static uint32_t s_udp_rx;
static uint32_t s_udp_lost;
static int32_t  s_udp_last_seq = -1;

bool lwip_nrt_host_ip(uint8_t ip[4])
{
#if APP_FEATURE_JOINT_BUILD
    uint8_t id = joint_feature_get_own_id();

    if (JOINT_ID_UNASSIGNED != id)
    {
        ip[0] = 192U; ip[1] = 168U; ip[2] = 10U; ip[3] = (uint8_t) (NRT_HOST_BASE + id);
        return true;
    }
#endif
    (void) ip;
    return false;
}

uint32_t lwip_nrt_host_udp_rx(void)   { return s_udp_rx; }
uint32_t lwip_nrt_host_udp_lost(void) { return s_udp_lost; }

static uint32_t be32(const uint8_t * p)
{
    return ((uint32_t) p[0] << 24) | ((uint32_t) p[1] << 16) | ((uint32_t) p[2] << 8) | (uint32_t) p[3];
}

/* Returns true when the frame was for this host (and is consumed). */
static bool nrt_local_host(const uint8_t * f, uint16_t len, uint16_t port)
{
    uint8_t ip[4];

    if ((len < 42U) || (!lwip_nrt_host_ip(ip))) { return false; }

    const uint8_t * my_mac = (1U == port) ? g_ether1_mac_address : g_ether0_mac_address;
    uint16_t        et     = (uint16_t) (((uint16_t) f[12] << 8) | f[13]);

    if (0x0806U == et)                                  /* ARP request for this host's address */
    {
        if ((0U == f[20]) && (1U == f[21]) && (0 == memcmp(&f[38], ip, 4U)))
        {
            uint8_t r[60] = {0};

            memcpy(&r[0], &f[22], 6U);                  /* to the asker */
            memcpy(&r[6], my_mac, 6U);
            r[12] = 0x08U; r[13] = 0x06U;               /* ARP */
            r[15] = 0x01U; r[16] = 0x08U;               /* Ethernet, IPv4 */
            r[18] = 6U;    r[19] = 4U;
            r[21] = 2U;                                 /* reply */
            memcpy(&r[22], my_mac, 6U);  memcpy(&r[28], ip, 4U);
            memcpy(&r[32], &f[22], 6U);  memcpy(&r[38], &f[28], 4U);
            nrt_enqueue(r, 60U, (uint8_t) port);
            return true;
        }
        return false;
    }

    if ((0x0800U == et) && (0 == memcmp(&f[30], ip, 4U)))          /* IPv4 for this host */
    {
        if (17U == f[23])                               /* UDP */
        {
            uint16_t off = (uint16_t) (14U + ((uint16_t) (f[14] & 0x0FU) * 4U) + 8U);    /* UDP payload */

            s_udp_rx++;
            lwip_udp_src_note(f, len);
            if (len >= (uint16_t) (off + 12U))
            {
                /* iperf2: signed 32-bit datagram id first (a negative one ends the stream). iperf3: seconds, then
                 * microseconds, then the packet counter; seconds are a Unix time, far above any datagram id. */
                uint32_t first = be32(&f[off]);
                int32_t  seq   = (first > 100000000UL) ? (int32_t) be32(&f[off + 8U]) : (int32_t) first;

                if (seq < 0)
                {
                    s_udp_last_seq = -1;
                }
                else
                {
                    if ((s_udp_last_seq >= 0) && (seq > (s_udp_last_seq + 1)))
                    {
                        s_udp_lost += (uint32_t) (seq - s_udp_last_seq - 1);
                    }
                    if (seq > s_udp_last_seq) { s_udp_last_seq = seq; }
                }
            }
        }
        return true;                                    /* UDP / ICMP / TCP for this host: not forwarded */
    }

    return false;
}

/* rx_synced_ns is the hardware reception instant app_ether.c hands every handler. Unused here: the arrival
 * phase of lwIP traffic is already measured, by class, in app_ether.c's own slot counters, and a relay has
 * nothing to compare it against. */
static void lwip_bridge_relay_handler(uint8_t *frame, uint16_t len, uint16_t port, uint32_t rx_synced_ns)
{
    uint16_t tx_port;
    uint8_t  dir;

    FSP_PARAMETER_NOT_USED(rx_synced_ns);

    if (nrt_local_host(frame, len, port)) { return; }

    if (BRIDGE_RELAY_PORT_A == port)
    {
        tx_port = BRIDGE_RELAY_PORT_B;
        dir     = 0;
    }
    else if (BRIDGE_RELAY_PORT_B == port)
    {
        tx_port = BRIDGE_RELAY_PORT_A;
        dir     = 1;
    }
    else
    {
        return;
    }

    /* Only count real IPv4 traffic (lwIP's own UDP/TCP data) in the printed
     * stats -- ARP (0x0806) is protocol housekeeping, not "lwIP traffic", and
     * counting it inflates the numbers with something that isn't actually
     * the GM's application data. gPTP frames (0x88F7) never reach this
     * handler at all -- app_ether.c's RX pump classifies EtherType before
     * dispatching and only calls this handler when it is NOT PTP (see
     * app_ether.c's app_ether_rx_dispatch()). ARP itself is still relayed
     * below regardless (needed for the GM's ARP resolution to complete --
     * see this file's header comment), just not counted. */
    uint16_t ethertype = (len >= 14U) ? (uint16_t) (((uint16_t) frame[12] << 8) | frame[13]) : 0U;
    if (ETHERTYPE_IPV4 == ethertype)
    {
        s_relay_frames[dir]++;
    }

    /* Same TX path as lwip_shared_ether.c: app_ether_tx() writes straight
     * through R_RMAC_WriteWithIpv() with IPV 1 (ESWM Q1) -- send_frame() and
     * the TX-timestamp state machine it drives for PTP frames are never
     * touched by relayed traffic. */
    nrt_enqueue(frame, len, (uint8_t) tx_port);
}

void lwip_bridge_relay_init(void)
{
    if (s_hooked_up)
    {
        return;
    }

    /* Bridge has no netif and never calls lwip_init() itself (per spec: raw
     * relay only, no IP stack needed) -- but lwip_init() is also what sets up
     * the baremetal sys-port's timer instance (rm_lwip_sys_baremetal_timer_setup(),
     * called from sys_timeouts_init()). Without it, sys_now() (used by
     * lwip_bridge_relay_print_stats()'s caller in main_thread_entry.c)
     * dereferences a NULL gp_lwip_sys_baremetal_instance and hard-faults.
     * Calling it here is harmless -- it only initializes pools/timers, no
     * netif gets created since none is ever added for this role. */
    lwip_init();
    nrt_start();

    /* Through app_ether.c's RX pump rather than hw_adapt.c directly: it
     * classifies every frame itself and only reaches the lwIP handler for
     * whatever is neither PTP nor a Joint EtherType (see app_ether.h). Joint
     * EtherTypes are therefore NOT relayed by this handler -- with
     * APP_FEATURE_JOINT_HW_FORWARD_BUILD on, the ESWM VLAN100 transit entry
     * installed by tas.c carries them across the bridge in hardware. */
    app_ether_set_lwip_handler(lwip_bridge_relay_handler);
    s_hooked_up = true;

    SEGGER_RTT_printf(0, "lwIP: bridge relay up, port%u <-> port%u\r\n",
                       BRIDGE_RELAY_PORT_A, BRIDGE_RELAY_PORT_B);
}

/* ---- GM gateway: a laptop on port 0 ------------------------------------------------------------------------------ */
static uint32_t s_gm_relay[2];

static void lwip_gm_gateway_handler(uint8_t *frame, uint16_t len, uint16_t port, uint32_t rx_synced_ns)
{
    uint16_t et = (len >= 14U) ? (uint16_t) (((uint16_t) frame[12] << 8) | frame[13]) : 0U;

    if (1U == port)                                     /* from the chain */
    {
        bool to_me = (0 == memcmp(frame, g_ether1_mac_address, 6U));
        bool group = (0U != (frame[0] & 1U));           /* broadcast or multicast: lwIP wants it, so may the laptop */

        if (to_me || group) { lwip_shared_ether_input(frame, len, port, rx_synced_ns); }
        if (!to_me)
        {
            if (0x0800U == et) { s_gm_relay[1]++; }
            nrt_enqueue(frame, len, 0U);
        }
    }
    else if (0U == port)                                /* from the laptop */
    {
        if (0x0800U == et) { s_gm_relay[0]++; }
        nrt_enqueue(frame, len, 1U);
    }
}

void lwip_gm_gateway_init(void)
{
    nrt_start();
    app_ether_set_lwip_handler(lwip_gm_gateway_handler);        /* after lwip_shared_ether_hookup() */
    SEGGER_RTT_printf(0, "lwIP: GM gateway up, laptop on port0 <-> chain on port1\r\n");
}

uint32_t lwip_gm_gateway_count(uint8_t direction)
{
    return s_gm_relay[direction & 1U];
}

void lwip_bridge_relay_print_stats(void)
{
    SEGGER_RTT_printf(0, LOG_BANNER "[LwIP] NRT Frames\r\n");
    SEGGER_RTT_printf(0, "rx port%u -> tx port%u: %u frames\r\n",
                       BRIDGE_RELAY_PORT_A, BRIDGE_RELAY_PORT_B, s_relay_frames[0]);
    SEGGER_RTT_printf(0, "rx port%u -> tx port%u: %u frames\r\n",
                       BRIDGE_RELAY_PORT_B, BRIDGE_RELAY_PORT_A, s_relay_frames[1]);
    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

uint32_t lwip_bridge_relay_count(uint8_t direction)
{
    return s_relay_frames[direction & 1U];
}
