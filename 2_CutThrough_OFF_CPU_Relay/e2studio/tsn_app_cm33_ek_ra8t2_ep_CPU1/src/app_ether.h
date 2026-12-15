/***********************************************************************************************************************
 * File Name    : app_ether.h
 * Description  : Application-layer Ethernet TX entry point for everything except gPTP, and the RX pump/
 *                classifier that replaced app_frame_router.c.
 *
 *   gPTP, lwIP and the Joint robot demo all share the ONE RMAC channel that gPTP's R_RMAC_Open() owns -- a
 *   second Open() on the same channel is confirmed broken (it silently reconfigures the hardware out from
 *   under the first instance), so nothing here ever opens its own driver instance. app_ether_tx() instead
 *   resolves a port number to the gPTP-owned ether_instance_t and writes through it directly with
 *   R_RMAC_WriteWithIpv(), the RA ESWM extension that lets a caller pick the egress queue (INFO1.IPV) per
 *   frame.
 *
 *   This is deliberately NOT hw_adapt.c's send_frame(): that function also parses a PTP message-id byte out
 *   of whatever payload it is handed and drives the gPTP per-port TX-timestamp state machine on every call --
 *   correct for PTP frames, wrong for anything else. gPTP keeps using send_frame() unchanged; lwIP and Joint
 *   traffic comes through app_ether_tx() instead, so application traffic no longer runs through the gPTP
 *   middleware's frame path at all.
 *
 *   Queue assignment (ESWM internal priority / INFO1.IPV): gPTP = 0 (still send_frame() -> R_RMAC_Write(),
 *   untouched by this file), lwIP = 1, Joint = 2. r_rmac.c also infers IPV 1 from EtherType for IPv4/ARP/IPv6
 *   when the caller passes 0 -- lwIP passing 1 explicitly here is behaviourally identical to relying on that
 *   fallback, it just stops depending on it.
 *
 *   2026-09-27: Joint's synthetic Q3 contention stream (T5 in the handoff plan) added
 *   APP_ETHER_CLASS_JOINT_Q3 = 3. Same rules as Joint's Q2 traffic, different IPV --
 *   see joint_protocol.h's JOINT_STREAM_Q3 for how a receiver tells the two apart.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef APP_ETHER_H
#define APP_ETHER_H

#include <stdint.h>
#include "bsp_api.h"        /* fsp_err_t */
#include "r_ether_api.h"    /* ether_callback_args_t */

/* modify 2026-10-07: named IPV (ESWM internal priority / INFO1.IPV) constants, one per traffic class --
 * same naming idea as upstream FSP 6.7.0 beta.0's sample app (GPTP_IPV/PROFINET_RT_IPV/PROFINET_NRT_IPV
 * in its hw_adapt.c/profinet_rt.c/profinet_nrt.c), but gPTP's IPV had no name of its own here before this;
 * it was just "whatever R_RMAC_Write()'s implicit default happens to be" (see hw_adapt.c's gptp_write()
 * comment on why this project keeps GPTP_IPV=0 instead of adopting upstream's GPTP_IPV=1 verbatim --
 * LWIP_IPV is already 1 here, and the two would collide on the same queue).
 *
 * These are the single source of truth for each class's queue number; app_ether_class_t below is defined
 * in terms of them instead of repeating the numbers, so the two can never drift apart. GPTP_IPV is
 * documentation only -- nothing in this file sets it (gPTP keeps using send_frame()/gptp_write(),
 * untouched by app_ether_tx()), it just gives the implicit value 0 a name to read next to the others. */
#ifndef GPTP_IPV
#define GPTP_IPV                 (0U)   /* also defined in hw_adapt.h, where gptp_write() uses it */
#endif
#define LWIP_IPV                (1U)
#define JOINT_IPV                (2U)
#define JOINT_Q3_IPV              (3U)
#define JOINT_Q4_IPV              (4U)
#define JOINT_Q5_IPV              (5U)
#define JOINT_Q6_IPV              (6U)
#define JOINT_Q7_IPV              (7U)

typedef enum e_app_ether_class
{
    APP_ETHER_CLASS_LWIP     = LWIP_IPV,     /* ESWM Q1 */
    APP_ETHER_CLASS_JOINT    = JOINT_IPV,    /* ESWM Q2 */
    /* ESWM Q3-Q7 -- synthetic RT contention streams, see joint_protocol.h's
     * JOINT_STREAM_Q3..Q7. Deliberately contiguous with APP_ETHER_CLASS_JOINT_Q3
     * == 3: joint_feature.c indexes this range by arithmetic
     * (APP_ETHER_CLASS_JOINT_Q3 + stream_index), not a switch per queue. */
    APP_ETHER_CLASS_JOINT_Q3 = JOINT_Q3_IPV,
    APP_ETHER_CLASS_JOINT_Q4 = JOINT_Q4_IPV,
    APP_ETHER_CLASS_JOINT_Q5 = JOINT_Q5_IPV,
    APP_ETHER_CLASS_JOINT_Q6 = JOINT_Q6_IPV,
    APP_ETHER_CLASS_JOINT_Q7 = JOINT_Q7_IPV,
} app_ether_class_t;

/* Writes one frame out of the gPTP-owned ether_instance_t for the given port, at the ESWM queue tx_class
 * maps to. p_frame is handed straight to R_RMAC_WriteWithIpv() -- no copy is made, so the caller owns
 * buffering (this module holds no buffers and no state, by design: ~1 KB of extra BSS is enough to stop
 * the gPTP clock offset converging in this project). Never used for gPTP
 * traffic -- that stays on send_frame() (hw_adapt.c). */
fsp_err_t app_ether_tx(uint16_t port, const void * p_frame, uint16_t frame_len, app_ether_class_t tx_class);

/** lwIP (ESWM Q1) rate limit: app_ether_tx() lets through at most one APP_ETHER_CLASS_LWIP frame per millisecond
 *  (burst of APP_ETHER_LWIP_BURST) and drops the rest, returning FSP_ERR_ETHER_ERROR_TRANSMIT_BUFFER_FULL.
 *  Q1 is open 200 us of every 1 ms cycle, which drains about 1.6 full-size frames; a sender faster than that
 *  fills the queue (64 deep) and the stall reaches every class. On by default. */
#define APP_ETHER_LWIP_BURST    (4U)
void     app_ether_lwip_limit(bool enable);
bool     app_ether_lwip_limit_get(void);
uint32_t app_ether_lwip_dropped(void);

/***********************************************************************************************************************
 * RX side of the same inversion (Phase B): the application now owns the RX pump and the EtherType
 * classification, instead of borrowing hw_adapt.c's single non-PTP callback slot the way app_frame_router.c
 * used to.
 *
 * app_ether_rx_poll() replicates hw_adapt.c's gptp_read() loop (same per-port read/timestamp/bufferRelease
 * sequence, honouring ether_cfg_t::zerocopy exactly as before) and classifies every frame itself: EtherType
 * 0x88F7 goes to gptp_recv_func() (hw_adapt.h, now externally linked), the Joint EtherTypes (0x88B5/0x88B6,
 * looking past one VLAN tag) go to the registered Joint handler, everything else goes to the registered lwIP
 * handler.
 *
 * Reception runs on this module's own task, woken by the RMAC RX-completion interrupt through
 * app_ether_rx_callback() rather than by a 1 ms poll -- so RX is symmetric with app_ether_tx(): the
 * application owns both directions and the middleware is left holding neither.
 *
 * The middleware no longer reads at all: gptp_gm_ep.c stopped creating the porting layer's read task, whose
 * entire body was gptp_read(). app_ether_rx_init() still registers a do-nothing pump with gptp_read() as a
 * guard for the day that task comes back -- gptp_read()'s own loop hands every frame to gptp_recv_func(),
 * whose EtherType demux was removed when this module took classification over, so non-PTP frames would reach
 * the 802.1AS parser and its unguarded Pdelay path. Registering app_ether_rx_poll() as that pump would be
 * wrong for the opposite reason: two readers on one RX queue steal frames from each other.
 **********************************************************************************************************************/
/* rx_synced_ns is the frame's HARDWARE reception instant, as sub-second nanoseconds on the SYNCHRONIZED gPTP
 * timer (timer 1) -- the domain the TAS gate control list runs on and the one an application may safely
 * compare against a peer's timestamp. 0 means the descriptor carried no timestamp; it is never a valid phase
 * 0, so a handler can use it as a sentinel.
 *
 * WHY THIS IS IN THE SIGNATURE AT ALL. Anything that instead reads the clock inside its own handler is
 * timestamping the moment the RX TASK GOT SCHEDULED, not the moment the frame arrived. That task sits below
 * the gPTP RX task and runs on a notification from the RMAC RX-completion ISR, so such a number carries the
 * scheduling delay of every frame ahead of it in the same poll. For a latency measured in microseconds that
 * jitter is the dominant term, and it is indistinguishable from a real transport delay. joint_feature.c's
 * [joint-rt] counters were exactly that shape and were silenced for it.
 *
 * WHY SUB-SECOND IS ENOUGH, and why this is not an rmac_timestamp_t. The RMAC stamps on timer 0 (the free-
 * running local clock) while the gate runs on timer 1, so a raw stamp is in the wrong domain and every
 * consumer would have to repeat the conversion -- the conversion whose absence produced the "the TAS cycle
 * drifts" misreading. app_ether_rx_synced_ns() does it once, here, with the same code path the slot
 * measurement uses, so both consumers are wrong or right together. The converted value keeps only the
 * nanoseconds field, which is sound because the two timers differ by a whole number of seconds in their high
 * part; every interval anyone measures with this is microseconds, so subtraction modulo 1e9 recovers it. */
typedef void (* app_ether_frame_handler_t)(uint8_t * p_frame, uint16_t frame_len, uint16_t port_number,
                                           uint32_t rx_synced_ns);

/** Creates the RX task and takes reception away from the middleware. Call exactly once, unconditionally, at
 *  startup -- before anything can start the gPTP RX task (see app_feature_registry_init()). Idempotent. */
void app_ether_rx_init(void);

/** Reads and dispatches everything currently queued on every open port. Called by the RX task after each
 *  wake-up; safe to call before the RMAC is open, in which case it does nothing. */
void app_ether_rx_poll(void);

/** RMAC RX-completion callback, named in configuration.xml (module.driver.ether.p_callback) for both ether
 *  instances, so the Configurator generates its declaration into ra_gen/gptp_thread.h. Runs in interrupt
 *  context and only wakes the RX task. */
void app_ether_rx_callback(ether_callback_args_t * p_args);

/** Handler for the Joint EtherTypes (0x88B5/0x88B6, VLAN-tagged or not). Pass NULL to unregister. */
void app_ether_set_joint_handler(app_ether_frame_handler_t handler);

/** Handler for every other non-PTP frame. Pass NULL to unregister. */
void app_ether_set_lwip_handler(app_ether_frame_handler_t handler);

/***********************************************************************************************************************
 * TAS slot measurement
 *
 * Where a received frame sat inside the TAS cycle. The RX timestamp is taken on the free-running local gPTP
 * timer while the gate control list runs on the synchronized one, so app_ether.c converts between the two
 * before taking the phase -- see that file's header. After the conversion the phase maps onto the schedule in
 * tas.c, proven on the rig by moving the window and watching the phase follow it.
 *
 * TWO CLASSES, measured at the same time, each against its own window:
 *
 *   lwIP  Q1   EtherType 0x0800            against TAS_LWIP_WINDOW_*
 *   Joint Q2   EtherTypes 0x88B5/0x88B6    against TAS_RT_WINDOW_*
 *
 * The RT window is reported as Q2, not "Q2-Q7". tas.c does program the same gate entries into Q2 through Q7,
 * and as of 2026-09-27 Joint is no longer the only traffic using it -- its synthetic Q3 stream (T5) also
 * transmits into this window, on APP_ETHER_CLASS_JOINT_Q3 (IPV 3). Both are still binned into this one
 * measurement: the classifier keys on EtherType (JOINT_ETHERTYPE), not on IPV, so it cannot and does not need
 * to tell them apart -- the claim under test here ("does RT-class traffic land in its window") holds for
 * either queue equally. joint_feature.c's own [joint] log lines are what distinguish Q2 from Q3 traffic,
 * via joint_protocol.h's stream_id.
 *
 * Keeping both live is what makes a Joint result readable: Q1's phase has already been made to follow a moved
 * window, so if Q1 still reports correctly in a run where Q2 does not, the fault is in Q2's path and not in
 * the measurement. The control travels with the experiment.
 *
 * The lwIP counters are ordinary .bss; the Joint ones are in DTCM. That is not a style choice -- growing this
 * file's .bss by even 48 bytes stops the 2-hop slave's gPTP servo converging, measured with an inert probe
 * array. app_ether.c's declaration block has the evidence and the rule.
 *
 * For lwIP the 0x0800 filter is the same one lwip_bridge_relay.c uses, so a count here and a count there mean
 * the same thing. ARP is deliberately excluded: it resolves once at startup and otherwise shows up as a
 * permanent +1 on every board downstream of the resolution. For Joint both EtherTypes are binned together --
 * COMMAND outbound and FEEDBACK inbound are gated into the same window, and the window is what is under test.
 *
 * The gate only acts on transmission - nothing gates reception - so a phase measured here is evidence about
 * the PEER that sent the frame: its schedule, its egress port, its gate. It says nothing about this board's
 * own transmission. A peer with TAS off, a peer sending out a port that is not in its g_tas_ports, or traffic
 * the switch forwards in hardware (which keeps the switch's priority rather than an IPV chosen in software,
 * and lands in the permanently open Q5) all produce a phase that wanders freely through the cycle. That
 * pattern means the frame was never gated, not that it was gated into the wrong slot.
 *
 * gPTP is NOT measured, so that nothing is added to the RX path that carries sync. The claim under test is
 * whether each class's window holds the sending board's traffic of that class.
 *
 * One line per port per 500 ms, enough to watch a phase drift without the printing disturbing what it
 * measures. Counters take every frame. Arrival carries PHY and propagation delay, sub-microsecond against a
 * 200 us window, uncorrected.
 **********************************************************************************************************************/

/** Prints the Q1 window being checked against, and per port the inside/outside counts and min/max phase. */
void app_ether_rx_slot_print(void);

/** Clears the counters and lets every port log again immediately. Call before a measurement run. */
void app_ether_rx_slot_reset(void);

/** Debug (2026-09-29): PTP frames longer than gptp_recv_func()'s 512-byte buffer are dropped instead of
 *  overflowing it; these print / clear the counters and the capture of the last suspect frame ("ptp" command). */
void app_ether_ptp_check_print(void);
void app_ether_ptp_check_reset(void);

#endif /* APP_ETHER_H */
