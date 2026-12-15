/***********************************************************************************************************************
 * File Name    : app_ether.c
 * Description  : Application-layer Ethernet TX entry point and RX pump/classifier -- see app_ether.h.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "app_ether.h"
#include "gptp_thread.h"       /* extern const ether_instance_t g_ether0/g_ether1; pulls in r_ether_api.h/r_rmac.h */
#include "hw_adapt.h"          /* gptp_recv_func(), gptp_register_rx_pump() */
#include "device_properties.h" /* NUMBER_OF_ETHERNET_PORTS */
#include "tas.h"               /* TAS_CYCLE_TIME_NS, TAS_LWIP_WINDOW_*: the schedule this measures against */
#include "log_format.h"        /* LOG_BANNER: frames the `slot` summary like every other status block */
#include "FreeRTOS.h"
#include "task.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

/* modify 2026-10-07: FSP 6.7.0 beta.0's shared TX mutex (hw_adapt.c, created in gptp_initialize()) -- gPTP's
 * own send_frame() and this file's app_ether_tx() both write the same g_ether0/g_ether1 instances from
 * different tasks; this serializes them the same way upstream's sample app (profinet_rt.c/profinet_nrt.c)
 * does around R_RMAC_Write(). */
#if ((2 == BSP_CFG_RTOS) && (1 == configUSE_MUTEXES))
#include "semphr.h"
extern SemaphoreHandle_t g_tx_MutexHandle;
#endif

/* Matches the gPTP read task this one replaces (rm_gptp_sys_freertos_cfg.h): same priority, so Joint's task
 * at 6 still yields to frame reception, and the same stack, which has to cover gptp_recv_func()'s call into
 * the 802.1AS parser on top of the receive buffer below. */
#define APP_ETHER_RX_TASK_PRIORITY    (7)
#define APP_ETHER_RX_TASK_STACK_WORDS (10240U / sizeof(StackType_t))

/* The RX interrupt is the normal wake-up; this timeout only bounds how long a lost or coalesced interrupt
 * could stall reception. */
#define APP_ETHER_RX_IDLE_POLL_MS     (2U)

/* 2026-10-08 miss investigation: [rx-dbg] line when one RX drain takes >= 5 ms. 0 compiles it out. */
#define JOINT_MISS_DEBUG_RX           (0)

/* hw_adapt.c's gptp_recv_func() keeps its own private GPTP_MAXIMUM_ETHERNET_FRAME_SIZE (not exported); this
 * mirrors that value for the equivalent stack buffer here. Both must stay in sync with the RMAC's maximum
 * frame size. */
#define APP_ETHER_MAX_FRAME_SIZE  (1514U)

/* RX copy buffer for the non-zerocopy path: must be >= ether_cfg_t::ether_buffer_size of both ether instances
 * (module.driver.ether.ether_buffer_size, 1536 in configuration.xml). */
#define APP_ETHER_RX_BUFFER_SIZE  (1536U)

#define APP_ETHER_ETH_HEADER_LEN         (14U)
#define APP_ETHER_VLAN_TPID              (0x8100U)
#define APP_ETHER_PTP_ETHERTYPE          (0x88F7U)
#define APP_ETHER_JOINT_CMD_ETHERTYPE    (0x88B5U)
#define APP_ETHER_JOINT_FB_ETHERTYPE     (0x88B6U)
#define APP_ETHER_IPV4_ETHERTYPE         (0x0800U)   /* the only EtherType the slot measurement bins */

/* Per-queue live view (see s_q_last_phase). Joint's header is 4 bytes right after the EtherType: version,
 * msg_type, joint_id, stream_id (joint_protocol.h). stream_id equals the ESWM queue the sender used, and is the
 * only place a receiver can read it -- a bridge de-tags every frame it forwards. */
#define APP_ETHER_JOINT_MSG_TYPE_OFFSET  (1U)
#define APP_ETHER_JOINT_STREAM_OFFSET    (3U)
#define APP_ETHER_JOINT_HEADER_LEN       (4U)
#define APP_ETHER_JOINT_MSG_COMMAND      (3U)
#define APP_ETHER_JOINT_MSG_FEEDBACK     (4U)
#define APP_ETHER_QUEUE_LWIP             (1U)
#define APP_ETHER_QUEUE_RT_FIRST         (2U)
#define APP_ETHER_QUEUE_RT_LAST          (7U)
#define APP_ETHER_QUEUE_TABLE_SIZE       (APP_ETHER_QUEUE_RT_LAST + 1U)

/* A converted RX instant is reduced to this, not to one TAS cycle: handlers measure microsecond intervals
 * against a peer's timestamp and need a value that survives a cycle boundary, while the slot measurement
 * takes its own remainder over TAS_CYCLE_TIME_NS. 1e9 is an exact multiple of 1e6, so reducing twice gives
 * the same phase as reducing once. */
#define APP_ETHER_ONE_SECOND_NS          (1000000000UL)

/* TAS slot measurement. One nanosecond field is enough: a second divides exactly into 1 ms cycles, so the
 * seconds part never shifts the phase.
 *
 * THE GATE AND THE TIMESTAMP RUN ON DIFFERENT TIMERS, and the phase has to be converted between them before
 * the remainder over one cycle means anything. The two ends are set from two different config fields and they
 * do not agree:
 *
 *   gate control list  EATASC.TASTS <- tas_cfg.gptp_timer_number  = TAS_GPTP_TIMER (tas.h) = 1
 *                                      (r_layer3_switch.c ConfigureTAS)              SYNCRHONIZED_CLOCK_TIMER
 *   RX/TX timestamp    MTRC.DTN     <- gptp_timer_numbers[channel] = 0
 *                                      (r_layer3_switch.c Open, ra_gen/common_data.c) LOCAL_CLOCK_TIMER
 *
 * Timer 0 is the free-running local clock; the gPTP servo never corrects it. Timer 1 is the one the servo
 * disciplines. So a frame stamped on timer 0 and binned against a schedule that runs on timer 1 shows a phase
 * that marches at the rate difference between them -- which is the servo's own correction rate, a property of
 * THIS board, not of the sending board's gate. That is what the earlier "the TAS cycle drifts" reading
 * measured: ~0.7 ppm on the 1-hop bridge, ~9.4 ppm on the 2-hop slave, i.e. exactly how hard each board's
 * servo is pulling. The gate schedule itself is anchored to timer 1 and need not be drifting at all.
 *
 * app_ether_rx_synced_ns() therefore samples both timers together (get_clock_value_all(), one __disable_irq()
 * around both reads) and shifts the frame's timestamp by t1 - t0 before anything takes a remainder. Sampling
 * the offset at dispatch time rather than at reception costs the drift accumulated over that gap: a few ppm
 * across a few milliseconds, i.e. nanoseconds against a 200 us window.
 *
 * That converted instant is now also handed to the registered frame handlers (app_ether_frame_handler_t in
 * app_ether.h), because a handler reading the clock for itself would be timestamping its own scheduling, not
 * the frame's arrival. The slot measurement and the application therefore share one number from one read.
 *
 * Do NOT "fix" this by setting gptp_timer_numbers to 1 instead. MTRC.DTN also selects the timer that stamps
 * the Sync and Pdelay frames the servo computes its own offset from -- moving it puts the servo's input on
 * the clock the servo drives.
 *
 * With the conversion in place the number this file reports is the gate's, proven on the rig by moving and
 * narrowing the window -- see the note above TAS_LWIP_WINDOW_START_NS in tas.h for the measurement. The
 * question of whether these phases mean anything is closed.
 *
 * READ THIS BEFORE TRUSTING A NUMBER: the gate only acts on transmission. Nothing gates reception. So the
 * phase of a frame arriving here is evidence about the PEER that sent it -- its egress port, its schedule,
 * its gate -- and says nothing about this board's own transmission. A peer with TAS off, a peer transmitting
 * out a port missing from its g_tas_ports, or traffic the switch forwards in hardware (which carries the
 * switch's own priority, not an IPV this software chose, and lands in the permanently open Q5) will all show
 * a phase that wanders freely through the cycle. That pattern means "not gated", not "gated wrongly".
 *
 * ONLY IPv4 is measured. gPTP was dropped to keep the PTP RX path free of work it does not need, and ARP is
 * filtered out because it is protocol housekeeping that happens once and then reads as a permanent off-by-one
 * against lwip_bridge_relay.c's counter, which has always been IPv4-only. So Q1/lwIP is the whole experiment:
 * the window is 200-400 us, and a phase outside it, or a min/max pair straddling an edge, means the gate did
 * not hold the sending board's UDP traffic.
 *
 * Arrival is departure plus PHY and propagation delay -- a few hundred nanoseconds against a 200 us window,
 * left uncorrected.
 *
 * The live line is throttled to one per class per port per period, and the period is deliberately long: this
 * is a sampled view for watching a phase move, not a record. `slot` prints the counters, which take every
 * frame, and that is what a measurement should be read from. At 500 ms the two classes on two ports could put
 * eight lines a second on the console next to the Joint stats, which drowned both. */
#define APP_ETHER_SLOT_LOG_PERIOD_MS  (5000U)

/* The two traffic classes the gate schedule gives a window to, measured side by side. gPTP (Q0) is
 * deliberately absent: nothing is added to the RX path that carries sync.
 *
 * Keeping both live matters for reading the result, not just for convenience. Q1/lwIP is already proven --
 * its phase was made to follow a moved window on the rig -- so in any run where Q1 still reports correctly
 * and Q2 does not, the fault is in Q2's path and not in the measurement. The control travels with the
 * experiment. */
typedef enum e_app_ether_slot_class
{
    APP_ETHER_SLOT_CLASS_LWIP  = 0,
    APP_ETHER_SLOT_CLASS_JOINT = 1,
    APP_ETHER_SLOT_CLASS_COUNT = 2,
} app_ether_slot_class_t;

#define APP_ETHER_SLOT_CLASS_NONE     (-1)

/* ######## WHY THE SECOND CLASS'S COUNTERS LIVE IN DTCM -- DO NOT "TIDY" THIS INTO ONE 2-D ARRAY ########
 *
 * Adding 48 bytes of ordinary .bss to this file stops the 2-hop slave's gPTP servo converging. That is not
 * folklore any more, it is a measured result: a build whose app_ether.c was byte-for-byte the working
 * version plus `volatile uint32_t g_bss_probe[12]` -- inert, never read, nothing in the RX or TX path near
 * it -- came up with high jitter that never settled. Moving those same 48 bytes into DTCM fixed it.
 *
 * The maps in map_archive/ pin it down further. The failing dual-class build and the failing probe build
 * differ in only thirteen .bss objects, all inside app_ether.o and the few app objects after it, all by four
 * bytes; every FSP and ra_gen object, including all twelve ESWM/GWCA DMA descriptor chains and ucHeap, sits
 * at an identical address in both. So the trigger is the layout of the RAM .bss region itself. The mechanism
 * is still unknown -- D-cache is off, RAM is 578 KB used of 1.87 MB, and raising the main stack changes
 * nothing because 0x2000 is a multiple of every alignment that could matter.
 *
 * DTCM (0x20000000, 128 KB) is a separate region and was entirely unused. __dtcm_zero$$ collects *(.dtcm)
 * and Debug/bsp_linker_info.h lists it in the startup zero table, so these are zeroed at reset exactly like
 * .bss. Because nothing else lives there, adding to it moves no other object.
 *
 * Hence the shape below: class 0 keeps the original .bss arrays at the addresses the known-good build gives
 * them, byte for byte, and class 1 is a parallel set in DTCM. Collapsing the two into `[2][2]` arrays in
 * .bss is exactly the change that breaks the slave. Moving BOTH sets to DTCM would shrink .bss by 48 bytes
 * instead of growing it, which is a direction nothing has tested.
 *
 * DTCM is core-local: DMA and the switch's AXI master cannot reach it. Counters and flags are fine. Frame
 * buffers and descriptor chains must stay in RAM.
 * ##################################################################################################### */

static app_ether_frame_handler_t s_joint_handler = NULL;
static app_ether_frame_handler_t s_lwip_handler  = NULL;
static TaskHandle_t              s_rx_task       = NULL;

/* modify 2026-10-26: PTP frames are handed to their own task (PTP RX task) instead of being parsed in the RX task.
 *
 * gptp_recv_func() runs the whole 802.1AS machine and the messages it answers (Pdelay_Resp, the forwarded
 * Sync) wait for their TX timestamp, i.e. until the frame has left the port through the Q0 gate. Measured with
 * the cycle counter on the rig: the RX task spent up to 822 us in a single Sync on the bridge (27% of them over
 * 400 us) and up to 915 us in a Pdelay_Req. A Joint COMMAND or FEEDBACK that arrived meanwhile was handled that
 * late, its reply missed the RT window (closes at 850 us) and went out one cycle later: the remaining
 * ~0.01-0.7% of the 1 ms transactions. The RX task now only copies the frame (queue below) and keeps
 * serving Joint; the PTP RX task runs below it. Both handles live in DTCM so the .bss layout does not move. */
#define APP_ETHER_PTP_TASK_PRIORITY   (6)
#define APP_ETHER_PTP_QUEUE_DEPTH     (8U)

typedef struct st_app_ether_ptp_item
{
    rmac_timestamp_t ts;
    uint16_t         len;
    uint16_t         port;
    uint8_t          data[512];    /* APP_ETHER_PTP_RX_BUFFER_SIZE: longer frames are dropped before this */
} app_ether_ptp_item_t;

static QueueHandle_t s_ptp_queue BSP_PLACE_IN_SECTION(".stcm");
static TaskHandle_t  s_ptp_task  BSP_PLACE_IN_SECTION(".stcm");

/* ---- Suspect PTP frames (debug, 2026-09-29) ---------------------------------------------------------------
 * hw_adapt.c's gptp_recv_func() copies every PTP frame into a static 512-byte buffer (s_rx_frame) without
 * checking its length. On the Slave a ~1400-byte "PTP" frame -- a valid 76-byte Follow_Up followed by zeros --
 * overwrote s_ether_instances, g_ptp_clock_timer and g_domains behind that buffer, and the next
 * processing_master_time() call jumped through a zeroed function pointer (HardFault in AppEtherRx).
 *
 * app_ether_ptp_check() therefore drops any PTP frame longer than that buffer, and records the last suspect
 * frame for the "ptp" console command so the source of these frames can be found. It also counts PTP frames
 * whose length does not match their own messageLength field, which catches the same corruption when the
 * result happens to stay under 512 bytes (those are only counted, not dropped).
 *
 * In DTCM, not .bss, so the .bss layout of this file does not move (see the DTCM note above). */
#define APP_ETHER_PTP_RX_BUFFER_SIZE   (512U)   /* sizeof(s_rx_frame) in gptp_recv_func() */
#define APP_ETHER_PTP_MIN_FRAME_LEN    (60U)    /* Ethernet minimum without FCS; short PTP messages are padded */
#define APP_ETHER_PTP_FCS_TOLERANCE    (4U)     /* accept a trailing FCS in the reported length */
#define APP_ETHER_PTP_CAPTURE_HEAD     (64U)    /* bytes kept from the start of the suspect frame */
#define APP_ETHER_PTP_CAPTURE_TAIL     (32U)    /* bytes kept from the end of the suspect frame */

typedef struct st_app_ether_ptp_check
{
    uint32_t oversize_count;                        /* frame_len > 512: dropped */
    uint32_t mismatch_count;                        /* frame_len does not match messageLength */
    uint32_t last_tick;                             /* xTaskGetTickCount() when the last suspect frame arrived */
    uint16_t last_len;                              /* frame_len reported for it */
    uint16_t last_port;
    uint16_t last_msg_len;                          /* its PTP messageLength field */
    uint8_t  head[APP_ETHER_PTP_CAPTURE_HEAD];
    uint8_t  tail[APP_ETHER_PTP_CAPTURE_TAIL];
} app_ether_ptp_check_t;

static app_ether_ptp_check_t s_ptp_check BSP_PLACE_IN_SECTION(".stcm");

/* Kept per port. Only the ports in tas.c's g_tas_ports are gated, so a board with one gated and one ungated
 * link produces two completely different pictures -- throttling or counting the two together hides exactly
 * the thing being looked for. */
static uint32_t   s_slot_in[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_out[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_untimed[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_min_ns[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_max_ns[NUMBER_OF_ETHERNET_PORTS];
static TickType_t s_slot_last_log[NUMBER_OF_ETHERNET_PORTS];

/* Class 1 (Joint), in DTCM so that .bss above keeps the exact addresses of the known-good build. */
static uint32_t   s_slot_in_j[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_out_j[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_untimed_j[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_min_ns_j[NUMBER_OF_ETHERNET_PORTS];
static uint32_t   s_slot_max_ns_j[NUMBER_OF_ETHERNET_PORTS];
static TickType_t s_slot_last_log_j[NUMBER_OF_ETHERNET_PORTS];

/* Newest arrival phase of each queue Q1..Q7 on each port, stored as phase + 1 so that 0 means "nothing since the
 * last print". Q1 is lwIP, Q2..Q7 are the Joint channels told apart by the stream_id in the Joint header. The
 * live [TAS time slot] block prints every non-zero entry of a port together and clears them. Q0 (gPTP) is
 * deliberately not here: nothing is added to the RX path that carries sync.
 *
 * Written and read only from the RX task (app_ether_record_slot), so it needs no lock. In DTCM, not .bss, for
 * the layout reason in the note above: the .bss arrays around it must keep their addresses. */
static uint32_t s_q_last_phase[APP_ETHER_QUEUE_TABLE_SIZE][NUMBER_OF_ETHERNET_PORTS] BSP_PLACE_IN_SECTION(".stcm");

/* Indexed by app_ether_slot_class_t. `* const` so the tables themselves are rodata in flash and cost no RAM
 * at all -- only the pointed-to arrays occupy memory, and they are already declared above. */
static uint32_t   * const s_p_in[APP_ETHER_SLOT_CLASS_COUNT]       = { s_slot_in,       s_slot_in_j       };
static uint32_t   * const s_p_out[APP_ETHER_SLOT_CLASS_COUNT]      = { s_slot_out,      s_slot_out_j      };
static uint32_t   * const s_p_untimed[APP_ETHER_SLOT_CLASS_COUNT]  = { s_slot_untimed,  s_slot_untimed_j  };
static uint32_t   * const s_p_min_ns[APP_ETHER_SLOT_CLASS_COUNT]   = { s_slot_min_ns,   s_slot_min_ns_j   };
static uint32_t   * const s_p_max_ns[APP_ETHER_SLOT_CLASS_COUNT]   = { s_slot_max_ns,   s_slot_max_ns_j   };
static TickType_t * const s_p_last_log[APP_ETHER_SLOT_CLASS_COUNT] = { s_slot_last_log, s_slot_last_log_j };

static const uint32_t s_slot_win_start[APP_ETHER_SLOT_CLASS_COUNT] =
{ TAS_LWIP_WINDOW_START_NS, TAS_RT_WINDOW_START_NS };
static const uint32_t s_slot_win_end[APP_ETHER_SLOT_CLASS_COUNT] =
{ TAS_LWIP_WINDOW_END_NS, TAS_RT_WINDOW_END_NS };
static const char * const s_slot_label[APP_ETHER_SLOT_CLASS_COUNT] =
{ "lwIP  Q1", "Joint Q2" };

/* Which measured class an EtherType belongs to, or APP_ETHER_SLOT_CLASS_NONE. The EtherType handed in has
 * already been resolved past a VLAN tag by the caller, which Joint needs: a C-tagged Joint frame reads as
 * 0x8100 at offset 12.
 *
 * Joint binds both of its EtherTypes to one class on purpose. 0x88B5 carries every Joint stream except
 * the cut-through one; 0x88B6 (JOINT_ETHERTYPE_CT) carries the Q2 COMMAND/FEEDBACK that a bridge may
 * forward by MFWD cut-through. Both belong to the RT window, and the window is what is under test.
 *
 * ARP is excluded from lwIP for the same reason it always was: it resolves once at startup and then reads as
 * a permanent off-by-one against lwip_bridge_relay.c's IPv4-only counter on every board downstream of the
 * resolution. */
static int32_t app_ether_slot_class_of(uint16_t ethertype)
{
    if (APP_ETHER_IPV4_ETHERTYPE == ethertype)
    {
        return APP_ETHER_SLOT_CLASS_LWIP;
    }

    if ((APP_ETHER_JOINT_CMD_ETHERTYPE == ethertype) || (APP_ETHER_JOINT_FB_ETHERTYPE == ethertype))
    {
        return APP_ETHER_SLOT_CLASS_JOINT;
    }

    return APP_ETHER_SLOT_CLASS_NONE;
}

/* Same port->instance mapping joint_feature.c's (now-removed) joint_ether_for_port() used -- there is only
 * one gPTP-owned ether_instance_t per physical port, and every TX class writes through it. */
static const ether_instance_t * app_ether_instance_for_port(uint16_t port)
{
    switch (port)
    {
        case 0U:  return &g_ether0;
        case 1U:  return &g_ether1;
        default:  return NULL;
    }
}

/* Converts one hardware RX timestamp from the timer that stamped it (0) to the timer the gate schedule runs
 * on (1) -- see the clock-domain note at the top of this file -- and returns it as sub-second nanoseconds.
 * Returns 0 for a frame whose descriptor carried no timestamp; such a frame arrives with both fields zeroed
 * (see the tsv check in r_rmac.c), which is why a zero pair is reported as untimed rather than as instant 0.
 *
 * Both timers are read inside one __disable_irq(), so the difference between them is instantaneous. Only the
 * nanoseconds fields are used: the seconds difference between the two timers is a whole number of seconds,
 * which is an exact multiple of TAS_CYCLE_TIME_NS and so cannot shift a phase, and is also irrelevant to any
 * microsecond-scale interval taken modulo 1e9. (t1.nanoseconds - t0.nanoseconds) carries the sub-second part
 * including when the two straddle a second boundary -- the result is then off by 1e9, which is again a whole
 * number of cycles.
 *
 * Sampling the offset at dispatch time rather than at reception costs the drift accumulated over that gap: a
 * few ppm across a few milliseconds, i.e. nanoseconds.
 *
 * Called ONCE per frame by app_ether_rx_dispatch(), which hands the result to both the slot measurement and
 * the registered handler. That is one __disable_irq() per frame, the same as before this value was exported
 * -- the slot measurement used to make the call itself. */
static uint32_t app_ether_rx_synced_ns(const rmac_timestamp_t * p_timestamp)
{
    st_timestamp_t local_now  = {0};   /* timer 0, LOCAL_CLOCK_TIMER -- what stamped this frame  */
    st_timestamp_t synced_now = {0};   /* timer 1, SYNCRHONIZED_CLOCK_TIMER -- what the gate runs on */
    int64_t        corrected;

    if ((NULL == p_timestamp) || ((0U == p_timestamp->ns) && (0U == p_timestamp->sec_lower)))
    {
        return 0U;
    }

    get_clock_value_all(&local_now, &synced_now);

    corrected  = (int64_t) p_timestamp->ns
               + ((int64_t) synced_now.nanoseconds - (int64_t) local_now.nanoseconds);
    corrected %= (int64_t) APP_ETHER_ONE_SECOND_NS;
    if (corrected < 0)
    {
        corrected += (int64_t) APP_ETHER_ONE_SECOND_NS;
    }

    /* 0 is the untimed sentinel, so never hand it back for a frame that really was stamped. One nanosecond of
     * error, once per second per port at worst, against windows measured in hundreds of microseconds. */
    return (0U == (uint32_t) corrected) ? 1U : (uint32_t) corrected;
}

/* One block per port per APP_ETHER_SLOT_LOG_PERIOD_MS: enough to watch a phase drift across the cycle, few
 * enough that printing cannot disturb what it measures. The counters take every frame regardless.
 *
 * `queue` is the ESWM queue the sender used: 1 for lwIP, the stream_id (2..7) for a Joint COMMAND/FEEDBACK, and
 * 0 when it cannot be told (other Joint messages, or a stream_id out of range). The block lists one line for
 * every queue that has been heard since the last block, so Q1..Q7 appear together inside one frame.
 *
 * rx_synced_ns comes from app_ether_rx_synced_ns() above, already in the gate's clock domain; 0 means the
 * frame carried no hardware timestamp. */
static void app_ether_record_slot(uint32_t rx_synced_ns,
                                  uint16_t port,
                                  uint16_t ethertype,
                                  uint8_t  queue)
{
    int32_t    cls;
    uint32_t   phase;
    uint32_t   seen;
    bool       in_window;
    TickType_t now;

    if (port >= NUMBER_OF_ETHERNET_PORTS)
    {
        return;
    }

    cls = app_ether_slot_class_of(ethertype);
    if (APP_ETHER_SLOT_CLASS_NONE == cls)
    {
        return;
    }

    if (0U == rx_synced_ns)
    {
        s_p_untimed[cls][port]++;

        return;
    }

    phase     = rx_synced_ns % TAS_CYCLE_TIME_NS;
    seen      = s_p_in[cls][port] + s_p_out[cls][port];
    in_window = (phase >= s_slot_win_start[cls]) && (phase < s_slot_win_end[cls]);

    if ((0U == seen) || (phase < s_p_min_ns[cls][port]))
    {
        s_p_min_ns[cls][port] = phase;
    }

    if ((0U == seen) || (phase > s_p_max_ns[cls][port]))
    {
        s_p_max_ns[cls][port] = phase;
    }

    if (in_window)
    {
        s_p_in[cls][port]++;
    }
    else
    {
        s_p_out[cls][port]++;
    }

    if ((queue >= APP_ETHER_QUEUE_LWIP) && (queue <= APP_ETHER_QUEUE_RT_LAST))
    {
        s_q_last_phase[queue][port] = phase + 1U;
    }

    /* The LIVE line is Joint only. Both classes are still counted, and `slot` still prints both -- this is
     * about what streams past on its own. Q1/lwIP remains the control for the measurement, but a control is
     * something to consult when a result looks wrong, not something that has to scroll continuously: on a
     * bridge the two classes on two ports put four lines in every reporting period next to the numbers
     * actually under test. Run `slot` to see it. */
    if ((APP_ETHER_SLOT_CLASS_JOINT != cls) || dash_is_screen())    /* the status screen has its own TX phase check */
    {
        return;
    }

    now = xTaskGetTickCount();

    /* Throttled per class as well as per port: Joint runs ~20 frames/s against the UDP probe's 1/s, so a
     * shared throttle would let Joint crowd lwIP out of the live view entirely. */
    if ((now - s_p_last_log[cls][port]) < pdMS_TO_TICKS(APP_ETHER_SLOT_LOG_PERIOD_MS))
    {
        return;
    }

    s_p_last_log[cls][port] = now;

    /* Banner-title-data pattern, same rule as every other block in this project: open with LOG_BANNER and a
     * bare "[TAS time slot]" title line, then one data line per queue heard since the last block (Q1 lwIP,
     * Q2..Q7 Joint), then LOG_BANNER_END. Each line is judged against its own window: Q1 against the lwIP
     * window, Q2..Q7 against the RT window (they share one in tas.c). */
    SEGGER_RTT_printf(0, LOG_BANNER "[TAS time slot]\r\n");

    for (uint32_t q = APP_ETHER_QUEUE_LWIP; q <= APP_ETHER_QUEUE_RT_LAST; q++)
    {
        uint32_t stored = s_q_last_phase[q][port];
        uint32_t q_phase;
        uint32_t q_cls;

        if (0U == stored)
        {
            continue;
        }

        s_q_last_phase[q][port] = 0U;
        q_phase = stored - 1U;
        q_cls   = (APP_ETHER_QUEUE_LWIP == q) ? APP_ETHER_SLOT_CLASS_LWIP : APP_ETHER_SLOT_CLASS_JOINT;

        SEGGER_RTT_printf(0, "%s Q%lu port=%u tx = %lu.%03lu us -> %s\r\n",
                          (APP_ETHER_QUEUE_LWIP == q) ? "lwIP " : "Joint", (unsigned long) q, port,
                          (unsigned long) (q_phase / 1000U), (unsigned long) (q_phase % 1000U),
                          ((q_phase >= s_slot_win_start[q_cls]) && (q_phase < s_slot_win_end[q_cls])) ? "Expected" : "OUTSIDE");
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/* Classifies one already-received frame and dispatches it -- called once per frame from app_ether_rx_poll(),
 * on the gPTP RX task's context, same as gptp_recv_func() and the registered handlers.
 *
 * Mirrors the length guard hw_adapt.c's gptp_recv_func() used before this patch: a frame shorter than an
 * Ethernet header cannot carry a real EtherType, so it falls straight through to the PTP path exactly as it
 * always did. Frames that do carry a length >= 14 EtherType are matched against 0x88F7 first, unchanged --
 * only once that fails does classification look past one VLAN tag for the Joint EtherTypes, same as the
 * (now-removed) app_frame_router.c used to. */
/* Checks a frame that is about to go to gptp_recv_func() (see s_ptp_check). Returns true when the frame must be
 * dropped because it would overflow gptp_recv_func()'s 512-byte buffer. */
static bool app_ether_ptp_check(const uint8_t * p_frame, uint16_t frame_len, uint16_t port_number)
{
    bool     oversize = (frame_len > APP_ETHER_PTP_RX_BUFFER_SIZE);
    bool     mismatch = false;
    uint16_t msg_len  = 0U;

    /* messageLength is bytes 2..3 of the PTP header, big-endian. The frame is that plus the Ethernet header,
     * padded to the Ethernet minimum, optionally with FCS. */
    if (frame_len >= (APP_ETHER_ETH_HEADER_LEN + 4U))
    {
        uint32_t expected;

        msg_len  = (uint16_t) (((uint16_t) p_frame[APP_ETHER_ETH_HEADER_LEN + 2U] << 8) |
                               p_frame[APP_ETHER_ETH_HEADER_LEN + 3U]);
        expected = APP_ETHER_ETH_HEADER_LEN + (uint32_t) msg_len;
        if (expected < APP_ETHER_PTP_MIN_FRAME_LEN)
        {
            expected = APP_ETHER_PTP_MIN_FRAME_LEN;
        }

        mismatch = (frame_len < (APP_ETHER_ETH_HEADER_LEN + (uint32_t) msg_len)) ||
                   (frame_len > (expected + APP_ETHER_PTP_FCS_TOLERANCE));
    }

    if (oversize || mismatch)
    {
        uint16_t head_len = (frame_len < APP_ETHER_PTP_CAPTURE_HEAD) ? frame_len : (uint16_t) APP_ETHER_PTP_CAPTURE_HEAD;
        uint16_t tail_len = (frame_len < APP_ETHER_PTP_CAPTURE_TAIL) ? frame_len : (uint16_t) APP_ETHER_PTP_CAPTURE_TAIL;

        s_ptp_check.oversize_count += oversize ? 1U : 0U;
        s_ptp_check.mismatch_count += mismatch ? 1U : 0U;
        s_ptp_check.last_tick       = (uint32_t) xTaskGetTickCount();
        s_ptp_check.last_len        = frame_len;
        s_ptp_check.last_port       = port_number;
        s_ptp_check.last_msg_len    = msg_len;
        memset(s_ptp_check.head, 0, sizeof(s_ptp_check.head));
        memset(s_ptp_check.tail, 0, sizeof(s_ptp_check.tail));
        memcpy(s_ptp_check.head, p_frame, head_len);
        memcpy(s_ptp_check.tail, &p_frame[frame_len - tail_len], tail_len);
    }

    return oversize;
}

static void app_ether_rx_dispatch(uint8_t * p_frame, uint16_t frame_len, uint16_t port_number,
                                  rmac_timestamp_t * p_timestamp)
{
    if (NULL == p_frame)
    {
        return;
    }

    if (frame_len >= APP_ETHER_ETH_HEADER_LEN)
    {
        uint16_t ethertype = (uint16_t) (((uint16_t) p_frame[12] << 8) | p_frame[13]);

        if (APP_ETHER_PTP_ETHERTYPE != ethertype)
        {
            /* Converted once here and shared by the slot measurement and the handler, so the two can never
             * disagree about when a frame arrived, and so the clock is read once per frame rather than once
             * per consumer. PTP is deliberately left out of this: it returns below without the call. */
            uint32_t rx_synced_ns = app_ether_rx_synced_ns(p_timestamp);

            /* Joint frames are C-tagged when the switch hardware-forwarding build is on (see
             * joint_feature.c), so look past one VLAN tag before deciding. The handler still receives the
             * ORIGINAL frame and re-parses the tag itself -- this is a classification peek only. */
            uint32_t payload_offset = APP_ETHER_ETH_HEADER_LEN;
            uint8_t  queue          = 0U;

            if ((APP_ETHER_VLAN_TPID == ethertype) && (frame_len >= (APP_ETHER_ETH_HEADER_LEN + 4U)))
            {
                ethertype      = (uint16_t) (((uint16_t) p_frame[16] << 8) | p_frame[17]);
                payload_offset = APP_ETHER_ETH_HEADER_LEN + 4U;
            }

            /* Which ESWM queue the sender used, for the per-queue slot view: lwIP is Q1; a Joint COMMAND or
             * FEEDBACK carries it as stream_id (2..7). Anything else stays 0 and is only counted in the
             * class totals, exactly as before. A peek only -- the handler still gets the original frame. */
            if (APP_ETHER_IPV4_ETHERTYPE == ethertype)
            {
                queue = (uint8_t) APP_ETHER_QUEUE_LWIP;
            }
            else if (((APP_ETHER_JOINT_CMD_ETHERTYPE == ethertype) || (APP_ETHER_JOINT_FB_ETHERTYPE == ethertype)) &&
                     (frame_len >= (payload_offset + APP_ETHER_JOINT_HEADER_LEN)))
            {
                uint8_t msg_type = p_frame[payload_offset + APP_ETHER_JOINT_MSG_TYPE_OFFSET];
                uint8_t stream   = p_frame[payload_offset + APP_ETHER_JOINT_STREAM_OFFSET];

                if (((APP_ETHER_JOINT_MSG_COMMAND == msg_type) || (APP_ETHER_JOINT_MSG_FEEDBACK == msg_type)) &&
                    (stream >= APP_ETHER_QUEUE_RT_FIRST) && (stream <= APP_ETHER_QUEUE_RT_LAST))
                {
                    queue = stream;
                }
            }

            /* Binning happens BEFORE the handler split, not inside one arm of it. It used to sit in the else
             * arm, which was invisible while only lwIP was measured and meant a Joint frame returned from the
             * arm below without ever being counted. `ethertype` here is already resolved past a VLAN tag,
             * which is what the Joint classifier needs. Frames of neither class are rejected by
             * app_ether_slot_class_of() on its second comparison. */
            app_ether_record_slot(rx_synced_ns, port_number, ethertype, queue);

            if ((APP_ETHER_JOINT_CMD_ETHERTYPE == ethertype) || (APP_ETHER_JOINT_FB_ETHERTYPE == ethertype))
            {
                if (NULL != s_joint_handler)
                {
                    s_joint_handler(p_frame, frame_len, port_number, rx_synced_ns);
                }
            }
            else
            {
                if (NULL != s_lwip_handler)
                {
                    s_lwip_handler(p_frame, frame_len, port_number, rx_synced_ns);
                }
            }

            return;
        }
    }

    /* PTP is deliberately not binned -- nothing is added to the path that carries sync. gptp_recv_func()
     * is externally linked (hw_adapt.c/h), called directly here. */
    if (app_ether_ptp_check(p_frame, frame_len, port_number))
    {
        return;    /* longer than gptp_recv_func()'s buffer: passing it on would overwrite memory behind it */
    }

    if (NULL != s_ptp_queue)
    {
        app_ether_ptp_item_t item;            /* on the RX task's stack (10 KB), not .bss: the queue copies it */

        item.ts   = *p_timestamp;
        item.len  = frame_len;
        item.port = port_number;
        memcpy(item.data, p_frame, frame_len);

        /* Full queue: drop. gPTP repeats every message and tolerates a loss; waiting here is what must not
         * happen. */
        (void) xQueueSend(s_ptp_queue, &item, 0U);
        return;
    }

    gptp_recv_func(p_frame, frame_len, port_number, p_timestamp);
}

/* The RX pump -- see app_ether.h. Reproduces hw_adapt.c's gptp_read() loop exactly: same per-port
 * GetRxTimestamp/read/bufferRelease sequence and the same zerocopy-vs-copy branch, just with
 * app_ether_rx_dispatch() in place of the unconditional gptp_recv_func() call gptp_read() used to make. Like
 * the vendor loop, the receive buffer for the non-zerocopy path lives on the stack, not as a static/global --
 * this project cannot afford another ~1 KB of BSS (see app_ether.h / app_ether_tx()'s own note). */
void app_ether_rx_poll(void)
{
    rmac_timestamp_t timestamp = {0};
    /* Non-zerocopy read copies the whole received frame (up to ether_cfg_t::ether_buffer_size, 1536) into
     * this buffer; RMAC_CFG_READ_BUFFER_SIZE_CHECK is off, so the driver does not check it. Sized to the driver
     * buffer, not to APP_ETHER_MAX_FRAME_SIZE, so a frame reported with FCS cannot run past it. Stack, not .bss. */
    uint8_t           recv_buffer[APP_ETHER_RX_BUFFER_SIZE];
    uint8_t         * p_recv_buff_address = NULL;
    uint32_t          recv_length         = 0;

    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        const ether_instance_t * p_ether = app_ether_instance_for_port(port);

        if (NULL == p_ether)
        {
            continue;
        }

        /* This task runs from boot, but the RMAC channel is opened by the gPTP middleware
         * (rm_gptp_eswm_init()), which may not have run yet -- reading a closed channel is not this module's
         * call to make. */
        if (0U == ((rmac_instance_ctrl_t *) p_ether->p_ctrl)->open)
        {
            continue;
        }

        fsp_err_t err = FSP_SUCCESS;

        ether_zerocopy_t zero_copy_mode = p_ether->p_cfg->zerocopy;
        uint16_t          channel        = p_ether->p_cfg->channel;

        while (FSP_SUCCESS == err)
        {
            R_RMAC_GetRxTimestamp(p_ether->p_ctrl, &timestamp);

            if (ETHER_ZEROCOPY_ENABLE == zero_copy_mode)
            {
                err = p_ether->p_api->read(p_ether->p_ctrl, (void *) &p_recv_buff_address, &recv_length);
            }
            else
            {
                err = p_ether->p_api->read(p_ether->p_ctrl, (void *) recv_buffer, &recv_length);
                p_recv_buff_address = recv_buffer;
            }

            if (FSP_SUCCESS == err)
            {
                app_ether_rx_dispatch(p_recv_buff_address, (uint16_t) recv_length, channel, &timestamp);
            }

            if (ETHER_ZEROCOPY_ENABLE == zero_copy_mode)
            {
                err = p_ether->p_api->bufferRelease(p_ether->p_ctrl);
            }
        }
    }
}

/* RMAC RX-completion callback, configured on both ether instances (module.driver.ether.p_callback). Runs in
 * the GWCA data interrupt, so it only wakes the RX task -- every frame is read and classified at task level,
 * where blocking on a descriptor or spending time in the 802.1AS parser is safe. */
void app_ether_rx_callback(ether_callback_args_t * p_args)
{
    BaseType_t higher_priority_task_woken = pdFALSE;

    if ((NULL == p_args) || (ETHER_EVENT_RX_COMPLETE != p_args->event) || (NULL == s_rx_task))
    {
        return;
    }

    vTaskNotifyGiveFromISR(s_rx_task, &higher_priority_task_woken);
    portYIELD_FROM_ISR(higher_priority_task_woken);
}

static void app_ether_rx_task(void * pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    while (1)
    {
        (void) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(APP_ETHER_RX_IDLE_POLL_MS));
#if defined(JOINT_MISS_DEBUG_RX) && (JOINT_MISS_DEBUG_RX)
        /* 2026-10-08 miss investigation: how long one drain of the RX queue takes. A frame that arrived on
         * time but was handled ~100 ms late means this task was held somewhere inside the drain. */
        TickType_t t0 = xTaskGetTickCount();
        app_ether_rx_poll();
        TickType_t dt = xTaskGetTickCount() - t0;
        if (dt >= pdMS_TO_TICKS(5U))
        {
            static uint32_t s_slow;
            s_slow++;
            if ((s_slow <= 40U) || (0U == (s_slow % 10U)))
            {
                SEGGER_RTT_printf(0, "[rx-dbg] RX drain took %lu ms (n=%lu)\r\n",
                                  (unsigned long) (dt * portTICK_PERIOD_MS), (unsigned long) s_slow);
            }
        }
#else
        app_ether_rx_poll();
#endif
    }
}

/* Nothing calls gptp_read() any more -- gptp_gm_ep.c stopped creating the porting layer's read task, which was
 * its only caller. This stub is registered anyway, as a guard: should that task ever come back, or should this
 * hw_adapt.c be reused elsewhere, gptp_read() must not fall into its own loop. That loop hands every frame to
 * gptp_recv_func(), whose EtherType demux was removed when this module took classification over, so non-PTP
 * frames would reach the 802.1AS parser and its unguarded Pdelay path. The stub does nothing precisely because
 * app_ether_rx_task() is the reader now: a second reader on one RX queue steals frames from the first. */
static void app_ether_rx_middleware_stub(void)
{
}

/* PTP RX task: parses what app_ether_rx_dispatch() queued. Free to block (TX timestamp waits, the TX mutex). */
static void app_ether_ptp_task(void * pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    app_ether_ptp_item_t item;

    while (1)
    {
        if (pdPASS == xQueueReceive(s_ptp_queue, &item, portMAX_DELAY))
        {
            gptp_recv_func(item.data, item.len, item.port, &item.ts);
        }
    }
}

void app_ether_rx_init(void)
{
    if (NULL != s_rx_task)
    {
        return;
    }

    /* Before the RX task exists, so that its first PTP frame already finds the queue. If either allocation
     * fails the queue is dropped again and PTP is parsed in the RX task as before. */
    s_ptp_queue = xQueueCreate(APP_ETHER_PTP_QUEUE_DEPTH, sizeof(app_ether_ptp_item_t));
    if (NULL != s_ptp_queue)
    {
        if (pdPASS != xTaskCreate(app_ether_ptp_task, "AppEtherPtp", APP_ETHER_RX_TASK_STACK_WORDS, NULL,
                                  APP_ETHER_PTP_TASK_PRIORITY, &s_ptp_task))
        {
            vQueueDelete(s_ptp_queue);
            s_ptp_queue = NULL;
            s_ptp_task  = NULL;
        }
    }

    if (pdPASS != xTaskCreate(app_ether_rx_task,
                              "AppEtherRx",
                              APP_ETHER_RX_TASK_STACK_WORDS,
                              NULL,
                              APP_ETHER_RX_TASK_PRIORITY,
                              &s_rx_task))
    {
        /* There is no second reader to fall back to, so say so loudly: this task is the only thing that
         * receives. Reaching here means the heap was exhausted during startup. */
        s_rx_task = NULL;
        SEGGER_RTT_printf(0, "[app_ether] RX task creation failed - no frames will be received\r\n");

        return;
    }

    gptp_register_rx_pump(app_ether_rx_middleware_stub);
}

void app_ether_rx_slot_reset(void)
{
    taskENTER_CRITICAL();

    for (uint32_t cls = 0U; cls < APP_ETHER_SLOT_CLASS_COUNT; cls++)
    {
        for (uint32_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
        {
            s_p_in[cls][port]       = 0U;
            s_p_out[cls][port]      = 0U;
            s_p_untimed[cls][port]  = 0U;
            s_p_min_ns[cls][port]   = 0U;
            s_p_max_ns[cls][port]   = 0U;
            s_p_last_log[cls][port] = 0U;
        }
    }

    taskEXIT_CRITICAL();
}

void app_ether_rx_slot_print(void)
{
    uint32_t in[APP_ETHER_SLOT_CLASS_COUNT][NUMBER_OF_ETHERNET_PORTS];
    uint32_t out[APP_ETHER_SLOT_CLASS_COUNT][NUMBER_OF_ETHERNET_PORTS];
    uint32_t untimed[APP_ETHER_SLOT_CLASS_COUNT][NUMBER_OF_ETHERNET_PORTS];
    uint32_t min_ns[APP_ETHER_SLOT_CLASS_COUNT][NUMBER_OF_ETHERNET_PORTS];
    uint32_t max_ns[APP_ETHER_SLOT_CLASS_COUNT][NUMBER_OF_ETHERNET_PORTS];

    /* Locals on the console task's stack, not statics -- this file's .bss must not grow, see the DTCM note
     * above. The RX task writes the counters between frames, so copy them in one go and let the printout be
     * one consistent sample rather than a mix of two. */
    taskENTER_CRITICAL();

    for (uint32_t cls = 0U; cls < APP_ETHER_SLOT_CLASS_COUNT; cls++)
    {
        for (uint32_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
        {
            in[cls][port]      = s_p_in[cls][port];
            out[cls][port]     = s_p_out[cls][port];
            untimed[cls][port] = s_p_untimed[cls][port];
            min_ns[cls][port]  = s_p_min_ns[cls][port];
            max_ns[cls][port]  = s_p_max_ns[cls][port];
        }
    }

    taskEXIT_CRITICAL();

    /* Two lines per port, framed. Everything the preamble used to restate on every `slot` -- that the phase
     * belongs to the peer's transmit instant, that only IPv4 is binned, the cycle and window constants, the
     * timer0->timer1 conversion -- is documented at the top of this file and does not need reprinting.
     * app_ether_slot_name() still names the window on each per-frame [TAS time slot] line. Tag renamed from
     * "[slot]" 2026-09-27, same rename as the live per-frame line below, so `grep` finds every TAS-slot line
     * with one tag. */
    SEGGER_RTT_printf(0, LOG_BANNER "[TAS time slot] summary\r\n");

    for (uint32_t cls = 0U; cls < APP_ETHER_SLOT_CLASS_COUNT; cls++)
    {
        for (uint32_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
        {
            if (0U == (in[cls][port] + out[cls][port] + untimed[cls][port]))
            {
                continue;
            }

            SEGGER_RTT_printf(0, "%s rx port%lu win %lu-%lu us: inside=%lu outside=%lu untimed=%lu\r\n",
                              s_slot_label[cls], (unsigned long) port,
                              (unsigned long) (s_slot_win_start[cls] / 1000U),
                              (unsigned long) (s_slot_win_end[cls] / 1000U),
                              (unsigned long) in[cls][port], (unsigned long) out[cls][port],
                              (unsigned long) untimed[cls][port]);

            if (0U == (in[cls][port] + out[cls][port]))
            {
                continue;
            }

            SEGGER_RTT_printf(0, "%s rx port%lu           : phase min=%lu.%03lu us max=%lu.%03lu us\r\n",
                              s_slot_label[cls], (unsigned long) port,
                              (unsigned long) (min_ns[cls][port] / 1000U),
                              (unsigned long) (min_ns[cls][port] % 1000U),
                              (unsigned long) (max_ns[cls][port] / 1000U),
                              (unsigned long) (max_ns[cls][port] % 1000U));
        }
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/* Prints n bytes as hex, 16 per line, each line built on the stack and sent with one printf. */
static void app_ether_print_hex(const char * p_label, uint32_t offset, const uint8_t * p_data, uint32_t n)
{
    static const char hex[] = "0123456789ABCDEF";

    for (uint32_t i = 0U; i < n; i += 16U)
    {
        char     line[16U * 3U + 1U];
        uint32_t k = 0U;

        for (uint32_t j = i; (j < (i + 16U)) && (j < n); j++)
        {
            line[k++] = hex[p_data[j] >> 4];
            line[k++] = hex[p_data[j] & 0x0FU];
            line[k++] = ' ';
        }
        line[k] = '\0';

        SEGGER_RTT_printf(0, "%s +%04lu: %s\r\n", p_label, (unsigned long) (offset + i), line);
    }
}

void app_ether_ptp_check_print(void)
{
    app_ether_ptp_check_t c = s_ptp_check;    /* snapshot: the RX task may update it meanwhile */

    SEGGER_RTT_printf(0, LOG_BANNER "[PTP check]\r\n");
    SEGGER_RTT_printf(0, "oversize(>%u, dropped)=%lu  len/messageLength mismatch=%lu\r\n",
                      APP_ETHER_PTP_RX_BUFFER_SIZE, (unsigned long) c.oversize_count,
                      (unsigned long) c.mismatch_count);

    if ((0U != c.oversize_count) || (0U != c.mismatch_count))
    {
        uint16_t tail_len = (c.last_len < APP_ETHER_PTP_CAPTURE_TAIL) ? c.last_len : (uint16_t) APP_ETHER_PTP_CAPTURE_TAIL;

        SEGGER_RTT_printf(0, "last: tick=%lu ms port=%u len=%u messageLength=%u\r\n",
                          (unsigned long) c.last_tick, c.last_port, c.last_len, c.last_msg_len);
        app_ether_print_hex("head", 0U, c.head,
                            (c.last_len < APP_ETHER_PTP_CAPTURE_HEAD) ? c.last_len : APP_ETHER_PTP_CAPTURE_HEAD);
        app_ether_print_hex("tail", (uint32_t) (c.last_len - tail_len), c.tail, tail_len);
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

void app_ether_ptp_check_reset(void)
{
    memset(&s_ptp_check, 0, sizeof(s_ptp_check));
}

void app_ether_set_joint_handler(app_ether_frame_handler_t handler)
{
    s_joint_handler = handler;
}

void app_ether_set_lwip_handler(app_ether_frame_handler_t handler)
{
    s_lwip_handler = handler;
}

/* lwIP rate limit, see app_ether.h. Token bucket: one token per FreeRTOS tick (1 ms), at most
 * APP_ETHER_LWIP_BURST. DTCM like every other new static here (the .bss layout must not move). Stored inverted
 * so that the zero-initialised default is "limit on". */
static uint32_t   s_lwip_tokens    BSP_PLACE_IN_SECTION(".stcm");
static TickType_t s_lwip_last_tick BSP_PLACE_IN_SECTION(".stcm");
static uint32_t   s_lwip_dropped   BSP_PLACE_IN_SECTION(".stcm");
static bool       s_lwip_limit_off BSP_PLACE_IN_SECTION(".stcm");

void app_ether_lwip_limit(bool enable)
{
    s_lwip_limit_off = !enable;
}

bool app_ether_lwip_limit_get(void)
{
    return !s_lwip_limit_off;
}

uint32_t app_ether_lwip_dropped(void)
{
    return s_lwip_dropped;
}

fsp_err_t app_ether_tx(uint16_t port, const void * p_frame, uint16_t frame_len, app_ether_class_t tx_class)
{
    const ether_instance_t * p_ether = app_ether_instance_for_port(port);

    if (NULL == p_ether)
    {
        return FSP_ERR_INVALID_CHANNEL;
    }

    if (NULL == p_frame)
    {
        return FSP_ERR_ASSERTION;
    }

    if ((APP_ETHER_CLASS_LWIP == tx_class) && (!s_lwip_limit_off))
    {
        bool allowed;

        taskENTER_CRITICAL();
        TickType_t now = xTaskGetTickCount();
        uint32_t   add = (uint32_t) (now - s_lwip_last_tick);

        if (0U != add)
        {
            s_lwip_tokens    = (add >= APP_ETHER_LWIP_BURST) ? APP_ETHER_LWIP_BURST
                                                              : ((s_lwip_tokens + add > APP_ETHER_LWIP_BURST) ?
                                                                 APP_ETHER_LWIP_BURST : (s_lwip_tokens + add));
            s_lwip_last_tick = now;
        }

        allowed = (0U != s_lwip_tokens);
        if (allowed) { s_lwip_tokens--; } else { s_lwip_dropped++; }
        taskEXIT_CRITICAL();

        if (!allowed)
        {
            return FSP_ERR_ETHER_ERROR_TRANSMIT_BUFFER_FULL;
        }
    }

    /* modify 2026-10-07: R_RMAC_WriteWithIpv() (this project's own hand patch to r_rmac.c) is gone -- FSP
     * 6.7.0 beta.0 replaced it with an official (still "TEMP_FIX"-labelled) mechanism: poke write_cfg_ipv
     * directly on the instance control block immediately before the plain write() call.
     * r_rmac_set_tx_buffer() consumes it into the descriptor's IPV field and clears it back to 0
     * afterward, so -- same as the old wrapper -- this has to be set fresh on every call, immediately
     * before the write it applies to (no public setter exists; R_RMAC_SetWriteConfig() does not touch
     * this field, only tx_timestamp_enable).
     *
     * The poke MUST be inside the mutex: write_cfg_ipv is one field per instance, shared with gPTP's
     * send_frame()/gptp_write(). Set before the Take, a gPTP write landing in between would consume this
     * caller's IPV (and clear it), and this write would then go out on IPV 0. */
    rmac_instance_ctrl_t * p_instance_ctrl = (rmac_instance_ctrl_t *) p_ether->p_ctrl;

#if ((2 == BSP_CFG_RTOS) && (1 == configUSE_MUTEXES))
    if (NULL != g_tx_MutexHandle)
    {
        xSemaphoreTake(g_tx_MutexHandle, portMAX_DELAY);
    }
#endif

    p_instance_ctrl->write_cfg_ipv = (uint8_t) ((uint8_t) tx_class & RMAC_DESCRIPTOR_FIELD_IPV_MASK);

    /* p_frame cast to non-const: the write path doesn't modify it, the FSP ether_api shape just predates
     * const-correct writes. This is the one place that cast happens, so every caller above it (lwIP,
     * Joint) can keep taking a const frame pointer. */
    fsp_err_t err = p_ether->p_api->write(p_ether->p_ctrl, (void *) p_frame, frame_len);

#if ((2 == BSP_CFG_RTOS) && (1 == configUSE_MUTEXES))
    if (NULL != g_tx_MutexHandle)
    {
        xSemaphoreGive(g_tx_MutexHandle);
    }
#endif

    return err;
}
