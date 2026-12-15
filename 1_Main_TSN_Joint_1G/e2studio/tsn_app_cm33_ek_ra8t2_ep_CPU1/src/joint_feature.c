/***********************************************************************************************************************
 * File Name    : joint_feature.c
 * Description  : Multi-joint robot controller service -- see joint_feature.h for the design, joint_protocol.h
 *                for the wire format.
 *
 *   RX design: does NOT call g_etherN.p_api->read(). That always lost the race
 *   against gPTP's own background ptp_read_task, which polls the SAME RMAC RX
 *   queue every 1ms. Instead app_ether.c's app_ether_rx_poll() -- the RX pump
 *   it installs in hw_adapt.c's gptp_read() -- classifies every received
 *   frame by EtherType and steers JOINT_ETHERTYPE to the handler registered
 *   below via app_ether_set_joint_handler().
 *
 *   Thread-safety: the RX callback runs on ptp_read_task's context, not
 *   joint_task's. The callback only ever *parses and queues* -- it never
 *   transmits, because an RMAC write can wait for descriptors and would make
 *   Pdelay/Announce late. joint_task is therefore the single writer of
 *   s_tx_frame_buf, for every message type, in both roles. Mailboxes between
 *   the two are guarded with taskENTER_CRITICAL.
 *
 *   Nothing here knows the topology: ports come from gPTP's BMCA result and
 *   from the port a frame arrived on, peer MACs come from the frames
 *   themselves. See joint_feature.h.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "app_features_cfg.h"

#if APP_FEATURE_JOINT_BUILD

#include "joint_feature.h"
#include "gptp_thread.h"      /* extern const ether_instance_t g_ether0/g_ether1 */
#include "data_sets.h"        /* read_time_value(): synchronized gPTP clock */
#include "types.h"            /* st_domain_information_t, e_port_state_t */
#include "sync_8021_as.h"
#include "device_properties.h"/* NUMBER_OF_ETHERNET_PORTS */
#include "bmca.h"             /* st_master_selection_information_t: the grandmaster identity the send gate watches */
#include "gptp_gm_ep.h"       /* gptp_is_ready() */
#include "app_ether.h"        /* app_ether_tx(): shared-RMAC TX with ESWM IPV, replaces R_RMAC_WriteWithIpv() here;
                                * app_ether_set_joint_handler(): RX handler registration, replaces app_frame_router.h */
#include "tas.h"              /* TAS_CYCLE_TIME_NS, TAS_RT_WINDOW_START_NS: the gate this feature transmits into.
                                * Taken from the schedule itself so the aim point and the gate cannot drift apart. */
#include "bsp_api.h"          /* R_BSP_UniqueIdGet() */
#include "log_format.h"       /* LOG_BANNER / LOG_BANNER_END: frames the [joint] RT block like every other
                                * periodic status block, see joint_print_controller_stats()/joint_print_responder_stats() */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "hal_data.h"         /* g_timer0 / g_timer0_ctrl / g_timer0_cfg: GPT0: used only by the Joint pacing/apply timer */
#include "SEGGER_RTT/SEGGER_RTT.h"
#include <stdio.h>
#include <string.h>
#include <stddef.h>

/* Non-static, defined in ra_gen/gptp_thread.c, not declared in any header --
 * same pattern board_mac.c already uses. */
extern uint8_t g_ether0_mac_address[6];
extern uint8_t g_ether1_mac_address[6];

/* Non-static, defined in ra_gen/gptp_thread.c -- the BMCA result, same symbol
 * main_thread_entry.c reads to pick the LwIP role. */
extern st_domain_information_t g_domains[];
extern st_master_selection_information_t g_master_selection[];

/* Task priority 8: ABOVE app_ether's RX task (7) and the gPTP message-generation task (6). The Joint task
 * has to answer a COMMAND within the same TAS window it arrived in (a reply that misses the window waits a
 * whole 1 ms cycle), so when the RX task hands it a command it must run at once, not at the next tick.
 * Measured with one COMMAND per millisecond (2026-10-25), transactions that did not complete in time:
 * priority 6 (shared with the gPTP message generation, round-robin per tick): ~0.5 % on the bridge;
 * priority 7 (shared with the RX task): 1.5 % on the end board; priority 8: none on the end board in
 * ~300 000 cycles. The price is that this task can delay the RX task, so it must never block or spin: the
 * only wait in it is joint_tx_align(), a few microseconds in steady state (bounded, see
 * JOINT_TX_ALIGN_MAX_POLLS). */
#define JOINT_TASK_PRIORITY        (8)
#define JOINT_TASK_STACK_WORDS     (896)

/* One COMMAND per slot every TAS cycle (1 ms) = the FreeRTOS tick (configTICK_RATE_HZ 1000). The controller
 * runs on vTaskDelayUntil() so the period does not stretch by the time a cycle takes. This used to be 100 ms:
 * with all six channels (Q2-Q7) a 1 ms period meant 2 frames per joint per channel per cycle through boards
 * that also relay gPTP, and that correlated with the chain losing sync. Only the cut-through stream is
 * enabled by default now (1 command + 1 feedback per joint per cycle); re-check gPTP offsets before enabling
 * more channels at this rate. Everything that used to count cycles is expressed in ms below. */
#define JOINT_CYCLE_PERIOD_MS      (1U)

/* A responder is event driven (one wake-up per COMMAND), so its cycles are not a time base. It only needs to
 * come round this often when no command arrives, for the announce / timeout / topology checks. */
#define JOINT_RESPONDER_POLL_MS    (10U)

/* ~5s. Was 1s, which put two lines per slot per second on the console on top of
 * app_ether.c's [slot] lines, and at 10 Hz a one-second window adds only ten
 * samples -- so nine prints in ten repeated numbers that had barely moved. The
 * counters still take every frame; this is only how often they are shown. */
#define JOINT_STATS_PERIOD_MS      (5000U)
#define JOINT_STATS_PERIOD_CYCLES  (JOINT_STATS_PERIOD_MS / JOINT_CYCLE_PERIOD_MS)   /* controller: one cycle per period */

/* Collect ANNOUNCEs this long before handing out slots, so the initial
 * assignment can be sorted by UID and is therefore reproducible. Responders
 * that appear later just take the next free slot. */
#define JOINT_DISCOVERY_WINDOW_MS  (2000U)
#define JOINT_DISCOVERY_CYCLES     (JOINT_DISCOVERY_WINDOW_MS / JOINT_CYCLE_PERIOD_MS)

/* Responder re-announces this often while it has no slot, or after this long
 * without a command (covers a controller reboot). */
#define JOINT_ANNOUNCE_PERIOD_MS   (1000U)
#define JOINT_COMMAND_TIMEOUT_MS   (3000U)

#define JOINT_ETH_HEADER_LEN       (14U)
#define JOINT_VLAN_HEADER_LEN      (18U)
#define JOINT_VLAN_TPID            (0x8100U)
#define JOINT_VLAN_ID              (100U)
#define JOINT_VLAN_TCI             (JOINT_VLAN_ID)  /* PCP=0, DEI=0, VID=100 */
#if APP_FEATURE_JOINT_HW_FORWARD_BUILD
#define JOINT_FRAME_HEADER_LEN     JOINT_VLAN_HEADER_LEN
#else
#define JOINT_FRAME_HEADER_LEN     JOINT_ETH_HEADER_LEN
#endif
/* TEMPORARY, 2026-10-02: reverted to the original 60/64 (see history below) to measure
 * cut-through latency without 1500B serialization time dominating it -- a 1500B frame
 * alone costs ~121.6us/hop on the wire at 100 Mbps, which was masking the actual
 * relay/cut-through latency in the Q2-open-full measurement. Put back to 1500 (both
 * constants) once this latency check is done, if the frame-preemption experiment below
 * is still wanted -- this is a test knob, not a permanent reversion of that work.
 *
 * modify 2026-09-27 (history): both raised from 60/64 to 1500 for a frame-preemption test
 * only -- verifying FP needs REAL wire contention, and at the software send gap actually
 * measured between successive Q2-Q7 channels in one controller cycle (~37-39us, CPU
 * overhead in joint_channel_send_cmd(), not gate waiting) a 60-84B frame is already off
 * the wire (~6.7-9us at 100 Mbps) before the next channel's frame is even queued --
 * nothing to preempt. 1500B keeps every frame under module.driver.ether.ether_buffer_size
 * (1514, configuration.xml) and under the 1522B this project's TAS guard band is already
 * sized for (tas.c's g_rt_entries comment), so no TAS constant needs to change. At 1500B,
 * wire time is ~121.6us ((1500+20)*8/100 Mbps, preamble+IFG included) -- comfortably
 * longer than the 37-39us gap, so a later-queued higher-priority channel's frame now
 * arrives while an earlier, lower-priority one is still transmitting: the contention FP
 * is meant to resolve. The real protocol payload (joint_command_t/joint_feedback_t) stays
 * its own small size; only the wire padding grows -- joint_decode_frame()/parsers only
 * check a MINIMUM length, so the extra trailing zero bytes are inert. */
/* TEST KNOB 2026-10-07: 1000 B frames (~82us/hop on the wire at 100 Mbps) to tell store-and-forward from
 * cut-through by how the transit hop delay scales with frame length (~+75us vs ~0 going from 60 B).
 * Under JOINT_CT_MAX_FRAME_TIME_NS (100us) and the 1514 B RMAC buffer; .bss grows ~5.6 KB (recheck slave
 * gPTP offset convergence). Revert = 60U / 64U. */
#define JOINT_MIN_FRAME_LEN        (60U)
/* CM33 port: JOINT_MAX_PAYLOAD (the TX buffer size, compile time) is 1500 only when APP_FEATURE_FP_BUILD is 1, else 64.
 * The padding length itself stays the runtime knob s_min_frame_len ("joint ct len N"); the "fp" feature switches it to
 * JOINT_MIN_FRAME_LEN_FP through joint_feature_set_fp_stimulus(), so the large-frame shape is an A/B on one binary. */
#if APP_FEATURE_FP_BUILD
#define JOINT_MIN_FRAME_LEN_FP     (1500U)
#define JOINT_MAX_PAYLOAD          (1500U)
#else
#define JOINT_MAX_PAYLOAD          (64U)
#endif
#define JOINT_ONE_SECOND_NS        (1000000000ULL)

/* ESWM Q2, while gPTP stays Q0 and lwIP uses Q1 (the EtherType rule in
 * ra/fsp/src/r_rmac/r_rmac.c). tas.c's Schedule B opens Q2 for 450us at cycle
 * offset 400us. The queue number itself is now APP_ETHER_CLASS_JOINT
 * (app_ether.h) -- joint_write() no longer picks the IPV itself. */
#define JOINT_TAS_CYCLE_NS         (TAS_CYCLE_TIME_NS)
/* Each transaction is judged against one TAS cycle, which is also the command period: the FEEDBACK of a
 * COMMAND must be back at the controller (hardware RX instant) within this many microseconds of the COMMAND
 * being handed to the hardware, i.e. the command reached the responder AND its reply returned before the
 * next command goes out. A transaction over this is counted in feedback_deadline_miss_count and shown as
 * "late" on the controller's [joint] block. */
#define JOINT_RT_DEADLINE_US       (1000U)

/* 2026-10-08 miss investigation: [miss-dbg] / [fb-dbg] lines (controller: every MISS and every STALE
 * feedback with its cycle_id relation; responder: how long a FEEDBACK is held between the command's
 * hardware RX instant and the joint_tx() call). Rate limited. Set to 0 to compile them out. */
#define JOINT_MISS_DEBUG           (0)

/* ---- Phase-aligned transmit ------------------------------------------------
 *
 * Without this, the cyclic COMMAND is handed to the hardware at an uncontrolled
 * point in the TAS cycle: the cadence is vTaskDelay() on the FreeRTOS tick while
 * the gate list runs on the gPTP timer, and the two differ by ~4.2 ppm, so the
 * transmit phase creeps roughly 4.2 us per second and sweeps the whole cycle in
 * about four minutes. Measured on the rig: enqueue landed at ~950 us, i.e. in the
 * closed region, so every command sat ~450 us waiting for the gate.
 *
 * Aligning removes that wait instead of measuring it. The rule is one sentence:
 * hand the frame to the hardware only while the RT gate is OPEN.
 *
 * No lead. An earlier version aimed a few tens of microseconds BEFORE the window
 * so the frame was already queued when the gate opened, which put it on the wire
 * on the opening edge itself -- a handful of microseconds earlier, leaving the
 * next hop marginally more window. That is not worth what it costs: the requirement
 * is that Joint transmits inside its slot, and a frame handed over at 361 us is
 * handed over while the gate is shut. It then sits in a gated descriptor queue,
 * which is the exact mechanism that once cost this project gPTP sync (a full-cycle
 * CLOSE on Q1 filled the queue and head-of-line blocked everything sharing the
 * CPU-side chain, tas.c). Thirty-nine microseconds of it is harmless; making it
 * the design is not. It also made the log read as a violation of the very rule it
 * was implementing.
 *
 * The accept band is the whole window rather than a point at 400 us, less a tail
 * margin. Two cases it has to get right:
 *   - phase already inside the window: transmit NOW. Spinning on to the next
 *     cycle's opening edge while the gate is open would add a full millisecond
 *     for nothing.
 *   - phase in the tail: ETHA will not start a frame that cannot finish before
 *     the gate shuts, so a frame handed over at 849 us is held to the next cycle
 *     anyway. The margin keeps that out of the aim rather than discovering it as
 *     an occasional lost millisecond. 60 B at 100 Mbps is 6.7 us with preamble
 *     and IFG; 20 us covers it with room.
 *
 * In steady state none of that is exercised. The FreeRTOS tick period equals the
 * TAS cycle, so once the task locks onto the window it re-enters at almost the
 * same phase every cycle and the spin is a few microseconds.
 *
 * Cost: a spin of at most one cycle (1 ms) per transmitted command. At 10 Hz that
 * is 1% of the CPU worst case. It runs at JOINT_TASK_PRIORITY (6), below
 * app_ether's RX task (7), so it can never delay the path that carries gPTP; it
 * does block tasks below priority 6 for up to 1 ms, ten times a second.
 *
 * ONE AIM POLICY, WINDOW, for everything this board transmits into the RT
 * window -- Q2's cyclic COMMAND included, as of 2026-09-27. FEEDBACK and a
 * relayed frame were always WINDOW-only (they are already inside the open
 * window when produced -- 450 us wide, a hop costs tens of microseconds --
 * so delaying to the next window start would add a whole cycle for nothing).
 * ANNOUNCE and ASSIGN are not latency-critical and are left unaligned.
 *
 * Q2's COMMAND used to be PIN instead: a narrow 20 us band at the opening
 * edge, so its transmit instant held at ~400 us every cycle rather than
 * following the few-ppm creep between vTaskDelay()'s SysTick edge and the
 * gPTP timer the gate runs on. That was the right call when Q2 was the only
 * thing using this window. It stopped being one once Q3-Q7 (the synthetic T5
 * contention streams) joined it: six frames all narrowing to that same 20 us
 * band, in send order, meant whichever ones missed it -- reliably the later
 * ones in the sequence -- spun almost a full TAS cycle waiting for the band
 * to come back around, and that showed up as a real, non-zero
 * feedback_miss_count. Q2 is not special-cased against Q3-Q7 for the
 * upcoming frame-preemption work either (T6), which arbitrates all of Q2-Q7
 * as peers inside the window -- so PIN is retired outright, not kept as a
 * second, unused policy. Being anywhere inside TAS_RT_WINDOW_* is the only
 * requirement now, for every one of Q2-Q7.
 *
 * The tail margin keeps the aim clear of the closing edge: ETHA will not start a
 * frame that cannot finish before the gate shuts, so a frame handed over at 849 us
 * is held to the next cycle anyway. 60 B at 100 Mbps is 6.7 us with preamble and
 * IFG; 20 us covers it with room. */
#define JOINT_TX_TAIL_MARGIN_NS    (20000U)     /* keep clear of the closing edge */
#define JOINT_TX_AIM_START_NS      (TAS_RT_WINDOW_START_NS)
#define JOINT_TX_AIM_END_NS        (TAS_RT_WINDOW_END_NS - JOINT_TX_TAIL_MARGIN_NS)

/* Bounds the spin so a stopped or unsynchronized gPTP clock cannot hang the task.
 * Generous: one cycle of phase costs far fewer iterations than this. */
#define JOINT_TX_ALIGN_MAX_POLLS   (200000U)

/* WHAT THE [joint] LINE DELIBERATELY DOES NOT SAY.
 *
 * The line carries four things: the transmit instant, the receive instant, the
 * interval, and where each instant falls in the TAS window. Everything that used
 * to be printed beside them was removed, and each removal has a reason.
 *
 * No `late` column, and no deadline anywhere on the line. JOINT_RT_DEADLINE_US is
 * one TAS cycle, which is an arbitrary number until the contract is stated per hop
 * rather than per round trip -- and that needs the transmit instant carried in the
 * payload, i.e. a joint_protocol.h change. The counter still accumulates and
 * joint_feature_get_stats() still exposes it. Nothing prints it. A number that is
 * wrong in a plausible way is worse than no number.
 *
 * No min/max/jitter. They describe the gate's behaviour only if the transmit phase
 * actually visits the whole cycle, and with phase-aligned transmit it deliberately
 * does not -- it is parked just before the window opens. Under alignment min == max
 * means "the phase did not move", not "the path is deterministic". Turn alignment
 * off (joint_feature_set_tx_align()) and the phase sweeps again, at the few ppm
 * between the FreeRTOS tick and the gPTP timer, about four minutes per cycle.
 *
 * No frame counters unless one moved. Silence on that line means miss, crc and
 * stale are all unchanged since the last print.
 *
 * What the interval still contains, and what it does not: it measures a full
 * application round trip: joint_channel_send_cmd() timestamps
 * with the gPTP clock BEFORE joint_tx(), and the RMAC stamps the returning
 * FEEDBACK in hardware. On the 2-hop rig that path is
 *
 *   controller -> [Q2 gate] -> bridge RX task -> relay -> [Q2 gate]
 *              -> slave RX cb -> notify -> joint task -> [Q2 gate]
 *              -> bridge RX task -> relay -> [Q2 gate] -> controller RX hardware
 *
 * so four gate waits plus three task hops -- the fourth, this board's own RX task,
 * is no longer inside the measurement now that the far end of it is a hardware
 * timestamp. Q2 is open 400-850 us of a 1 ms cycle,
 * i.e. closed 550 us; with arrival phase uniform that is ~151 us mean and 550 us
 * worst case per hop, so ~605 us mean and ~2200 us worst case in gate waiting
 * alone. Judging that against JOINT_RT_DEADLINE_US of 1000 us makes the deadline
 * counter climb for structural reasons, not because anything is malfunctioning --
 * and a large e2e can just as easily mean the gate did its job and held a frame as
 * mean that something went wrong. The two are not separable in this number, which
 * is exactly why that counter is no longer on the line.
 *
 * Of the three things that had to be settled before it is worth printing again,
 * one is now done and two are not:
 *
 *   - DONE (2026-09-25): the receive instant is the hardware RX timestamp.
 *     app_ether_frame_handler_t now carries it, converted into the synchronized
 *     clock's domain, and joint_channel_handle_feedback() uses it instead of reading the
 *     clock itself. That removes RX task scheduling jitter from every sample --
 *     which was the largest term in the number, and the one that looked most like
 *     a transport delay. What remains inside the number is real: TAS queueing, the
 *     wire, and TX-side scheduling.
 *   - OPEN: the deadline still has to be stated per hop rather than per round
 *     trip, which needs the transmit instant carried in the payload, i.e. a
 *     joint_protocol.h change. Until then the round trip still spans four gate
 *     waits and JOINT_RT_DEADLINE_US is still an arbitrary one-cycle number.
 *   - DONE (2026-10-25): JOINT_CYCLE_PERIOD_MS is 1, one COMMAND per TAS cycle, and the round
 *     trip is checked against JOINT_RT_DEADLINE_US (see "late" on the controller line).
 *
 * The TAS slot measurement in app_ether.c is unaffected either way: that one is a
 * phase measurement against the gate schedule, it is proven, and it is what
 * answers "does Joint leave in its window". This line answers a different
 * question -- how long the round trip took, and from what phase it started. */

static const uint8_t s_broadcast_mac[6] = {0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU, 0xFFU};

/* ---- Controller state ----------------------------------------------------- */

typedef struct
{
    bool             in_use;
    bool             assigned;      /* ASSIGN sent, confirmed by a FEEDBACK */
    uint8_t          uid[JOINT_UID_LEN];
    uint8_t          mac[6];
    uint16_t         port;
    uint8_t          node_kind;     /* joint_node_kind_t, from its ANNOUNCE */
    uint8_t          hops;          /* gPTP steps from the grandmaster, from its ANNOUNCE: 1 = next to the controller */

    /* modify 2026-09-27: VESTIGIAL, kept declared and untouched on purpose.
     * These six fields used to be Q2's only command/feedback state; every
     * channel's (Q2-Q7) real state now lives in s_channel[][] (.dtcm) below,
     * generic across all six instead of Q2 alone. Nothing reads or writes
     * these anymore. They are not removed because removing them SHRINKS
     * s_joints[]'s .bss footprint, and this project has never isolated and
     * tested a shrink of this array -- only baseline and baseline+48 bytes
     * are proven safe (map_archive/README.md: "the failure is a layout
     * effect, not a size limit"). Deleting these six fields is a real, valid
     * future cleanup; it needs to be its OWN isolated, map-diffed, hardware-
     * tested change, not bundled into this refactor. */
    joint_command_t  command;
    joint_feedback_t feedback;
    uint32_t         last_cycle_id;
    uint64_t         last_cmd_enqueue_ns;
    bool             command_valid;
    bool             feedback_valid;
    bool             awaiting_feedback;
    joint_stats_t    stats;
} joint_state_t;

/* 2026-09-29: in DTCM like s_channel, so the slot count (JOINT_FEATURE_MAX_JOINTS) does not change the .bss
 * layout. CPU-only data (no DMA access), zero-initialized at startup like .bss. */
static joint_state_t s_joints[JOINT_FEATURE_MAX_JOINTS] BSP_PLACE_IN_SECTION(".stcm");

/* ANNOUNCEs parked by the RX callback for joint_task to act on. Deduplicated
 * by UID on insert, so a responder announcing every second while it waits for
 * its slot cannot fill the queue. */
typedef struct
{
    uint8_t  uid[JOINT_UID_LEN];
    uint8_t  mac[6];
    uint16_t port;
    uint8_t  node_kind;
    uint8_t  hops;
} joint_announce_rec_t;

static joint_announce_rec_t s_announce_queue[JOINT_FEATURE_MAX_JOINTS] BSP_PLACE_IN_SECTION(".stcm");   /* see s_joints */
static volatile uint8_t     s_announce_count;

/* ---- Responder state ------------------------------------------------------ */

typedef struct
{
    joint_command_t command;
    uint8_t         controller_mac[6];
    uint16_t        port;
    uint32_t        rx_synced_ns;       /* hardware RX instant of this command, for the [fb-dbg] hold measurement */
} joint_command_mailbox_t;

/* modify 2026-09-27: VESTIGIAL, same reasoning and same rule as joint_state_t's
 * six fields above -- superseded by s_channel_mailbox[]/s_channel_pending[]
 * (.dtcm, one slot per channel instead of Q2 alone), kept declared and
 * unwritten rather than removed, because removing a lone (non-array) .bss
 * object still shrinks this file's .bss footprint by the same untested class
 * of change.
 *
 * __attribute__((unused)) added 2026-09-27: silences -Wunused-variable now
 * that nothing in this file reads or writes either one. Does not touch size,
 * type, or placement -- both are still declared, still .bss, still exactly
 * where the linker already puts them; this only tells the compiler the
 * absence of a reference is deliberate. */
static joint_command_mailbox_t s_command_mailbox  __attribute__((unused));
static volatile bool           s_command_pending  __attribute__((unused));

/* The controller's MAC and port are deliberately NOT cached here: every reply
 * is addressed from the COMMAND frame that triggered it, so a controller that
 * moves ports or is replaced needs no state to be invalidated. */
static volatile uint8_t s_own_id = JOINT_ID_UNASSIGNED;

/* cmd_received_count/feedback_sent_count/crc_error_count: same VESTIGIAL
 * status as above, superseded by s_channel_responder_stats[]. announce_
 * sent_count/assign_count stay live -- discovery (ANNOUNCE/ASSIGN) is not
 * per-channel, see the file header, so it keeps its own counters here. */
static struct
{
    uint32_t cmd_received_count;
    uint32_t feedback_sent_count;
    uint32_t crc_error_count;
    uint32_t announce_sent_count;
    uint32_t assign_count;
} s_responder_stats;

/* ---- Shared --------------------------------------------------------------- */

static uint8_t           s_own_uid[JOINT_UID_LEN];
static TaskHandle_t      s_joint_task_handle = NULL;
/* Deliberately .bss, NOT .dtcm -- reverses the DTCM placement every other static
 * in this file uses (see every other DTCM block below), because .dtcm is
 * incompatible with zerocopy TX, not just an unrelated size tradeoff:
 *
 *   .dtcm resolves to the CPU-private TCM address (0x2000_0000, see
 *   memory_regions.lld's DTCM_START), which only the CPU can reach at that
 *   address. With ether_cfg zerocopy enabled, R_RMAC_WriteWithIpv() hands the
 *   TX descriptor this buffer's raw pointer for EDMAC (the ESWM/GWCA bus
 *   master) to read directly -- no CPU-side copy (r_rmac.c's r_rmac_write(),
 *   "In zerocopy mode, use a passed buffer"). Per RA8T2's HUM (Buses / CPU TCM
 *   sections), EDMAC is a separate bus master from the CPU and TCM is only
 *   bus-master-visible through a DIFFERENT alias address (0x2A00_0000+ for
 *   single-core); the plain 0x2000_0000 CPU address this array compiled to is
 *   not one EDMAC can fetch from. Every Joint frame (ANNOUNCE/ASSIGN/RT) sent
 *   this way was dead on arrival -- not a race, not queue-specific -- while
 *   gPTP's and lwIP's own TX buffers, which never lived in .dtcm, kept working.
 *   2026-09-28, confirmed by putting zerocopy TX buffers in bus-visible RAM.
 *
 *   Consequence: this DOES grow .bss by ~9 KB (6 rows x ~1.5 KB), the same
 *   class of change previously proven to stop the 2-hop slave's gPTP servo
 *   converging -- user chose this over dropping the zerocopy demo or patching
 *   FSP r_rmac.c for a TX-only non-zerocopy override. MUST be hardware-tested
 *   for servo convergence after flashing, not assumed safe from this size
 *   alone.
 *
 *   One row per RT queue (Q2-Q7), not one shared buffer: even with the .bss
 *   move, Q2..Q7 fire back-to-back inside one TAS window, and a single shared
 *   buffer would still let one queue's send overwrite another's frame while
 *   the HW is still reading it under zerocopy. */
static uint8_t           s_tx_frame_buf[6U][JOINT_MAX_PAYLOAD + JOINT_VLAN_HEADER_LEN]; /* 6U == JOINT_QUEUE_COUNT, defined further down -- used here before that point */
static uint8_t           s_default_target = JOINT_TARGET_ALL;
static joint_role_t      s_requested_role = JOINT_ROLE_AUTO;
static joint_role_t      s_active_role    = JOINT_ROLE_RESPONDER;
static joint_responder_callback_t s_responder_callback = NULL;
static void *                     s_responder_callback_context = NULL;

/* DTCM, not .bss: growing this file's .bss is the change that stops the 2-hop
 * slave's gPTP servo converging (app_ether.c's declaration block has the proof).
 * A runtime flag rather than a compile-time one on purpose -- it makes aligned
 * and unaligned an A/B on ONE binary, with no reflash and no layout change
 * between the two halves of the comparison.
 *
 * Stored INVERTED because .dtcm is zeroed at startup by the same table that
 * zeroes .bss, so a variable there cannot carry a non-zero initialiser. Zero
 * therefore has to mean the default, and the default is aligned. */
static volatile bool s_tx_align_off BSP_PLACE_IN_SECTION(".stcm");
/* Test knob ("joint phase <us>"): where in the TAS cycle the controller starts sending. 0 = JOINT_PACE_PHASE_NS. */
static volatile uint32_t s_pace_phase_ns BSP_PLACE_IN_SECTION(".stcm");

/* ---- Six real channels, Q2-Q7 (2026-09-27) ---------------------------------
 *
 * Grew out of a single synthetic, payload-less Q3 contention stream (T5,
 * same day) that was meant to measure whether TAS egress still follows queue
 * priority when two RT queues actually contend. Q2 is no longer a separate,
 * special-cased protocol with five channels of test filler alongside it: all
 * six are the same thing now. Every one of Q2-Q7 carries a real,
 * independently-submittable command (joint_feature_submit_command()) and a
 * real feedback the responder callback populates -- not a zeroed placeholder.
 * They differ from each other in exactly two respects: the wire stream_id
 * (JOINT_STREAM_Q2 + queue_index, joint_protocol.h) and the ESWM class it
 * transmits on (APP_ETHER_CLASS_JOINT + queue_index, app_ether.h) -- both
 * deliberately contiguous ranges so the mapping is arithmetic, never a
 * switch. Discovery (ANNOUNCE/ASSIGN, s_own_id, node_kind) stays exactly as
 * it was: one slot table shared by all six channels, not one per channel --
 * a board is one physical joint no matter how many channels it talks on.
 *
 * One set of functions below (joint_channel_*), parameterised by queue_index
 * (0 == Q2 .. JOINT_QUEUE_COUNT-1 == Q7), not one copy per queue -- six
 * separate copies of this would have been the better part of two thousand
 * lines for a change that is otherwise "add one more index".
 *
 * State is [queue_index][slot]: every channel can be in flight to every
 * discovered slot at once (joint_controller_cycle()'s per-slot loop drives
 * all six for whichever slot it is currently commanding), not one channel
 * pinned to one fixed target the way the original Q3 experiment worked.
 *
 * DTCM, not .bss, for the reason repeated at every other DTCM block in this
 * file: growing this file's .bss is the change proven to stop the 2-hop
 * slave's gPTP servo converging (app_ether.c's declaration block has the
 * evidence). rx_phase_ns/err_seen here are what used to be the separate
 * s_rt_rx_phase_ns[]/s_rt_err_seen[] arrays -- folded into this struct now
 * that Q2 shares it with Q3-Q7, rather than kept as a third parallel set. */
#define JOINT_QUEUE_COUNT  (6U)   /* Q2, Q3, Q4, Q5, Q6, Q7 */

/** stream_id/ESWM class for queue_index 0..JOINT_QUEUE_COUNT-1. Both ranges
 *  are contiguous starting at Q2 by construction (joint_protocol.h,
 *  app_ether.h) -- these two macros are the only place that fact is used. */
#define JOINT_QUEUE_STREAM_ID(q)  ((uint8_t) (JOINT_STREAM_Q2 + (q)))
#define JOINT_QUEUE_CLASS(q)      ((app_ether_class_t) (APP_ETHER_CLASS_JOINT + (q)))

typedef struct
{
    joint_command_t  command;
    bool             command_valid;      /* an explicit command was submitted for this channel+slot */
    joint_feedback_t feedback;
    bool             feedback_valid;
    bool             awaiting_feedback;
    uint32_t         last_cycle_id;
    uint64_t         last_cmd_enqueue_ns;
    joint_stats_t    stats;
    uint32_t         rx_phase_ns;        /* FEEDBACK's hardware arrival phase in the TAS cycle */
    uint32_t         err_seen;           /* miss+crc+stale as of the last print */
    uint32_t         rx_seq;             /* this channel's position in s_rx_seq, the last time it answered --
                                           * arrival ORDER across queues, not a timestamp. rx_phase_ns above is a
                                           * phase mod one TAS cycle, so it cannot tell two frames several cycles
                                           * apart which one truly arrived first; this can, cheaply, for verifying
                                           * frame preemption reorders Q2-Q7 by priority instead of send order. */
    uint32_t         rx_abs_ns;          /* rx_synced_ns UNMODDED -- the same synchronized-clock sub-second
                                           * instant rx_phase_ns is derived from, kept whole instead of reduced to
                                           * a TAS-cycle phase. seq says WHICH one was later; this says by HOW
                                           * MUCH, in real microseconds, across cycle boundaries -- rx_phase_ns
                                           * cannot, since two frames several cycles apart can share a phase. */
    uint32_t         dbg_stale_early;    /* JOINT_MISS_DEBUG: stale feedback whose cycle_id is NEWER than last_cycle_id */
    uint32_t         dbg_stale_late;     /* JOINT_MISS_DEBUG: stale feedback whose cycle_id is OLDER (really late) */
    uint32_t         prev_enqueue_phase_ns; /* send phase of the command before the last one (late-reply log) */
    uint16_t         ow_last_us;                /* one-way time GM -> that board of the last answered COMMAND (0 = not measured yet) */
    uint16_t         ow_max_us;                 /* worst one-way time since the statistics started */
    /* Hardware-stamp verdict: a miss is booked (pend) when the controller cycle starts and the FEEDBACK of the previous
     * COMMAND has not been handled yet. It is settled by the FEEDBACK itself, judged by its hardware arrival stamp:
     *   reached the GM hardware before the next COMMAND was sent -> CPU-late (the CPU handled it late), not lost;
     *   after it -> network-late (lost + error, as before);
     * and when no FEEDBACK for it shows up during a whole cycle -> lost. */
    uint32_t         pend_cyc;
    uint32_t         n_late_cpu;
    uint32_t         n_late_net;
    bool             pend;
} joint_channel_t;

static joint_channel_t s_channel[JOINT_QUEUE_COUNT][JOINT_FEATURE_MAX_JOINTS] BSP_PLACE_IN_SECTION(".stcm");

/* modify 2026-09-27: per-channel on/off for the controller's cyclic send, so a
 * performance test can isolate one or a few of Q2-Q7 instead of always
 * contending with all six. Reset to all-true in joint_feature_start() (so
 * plain "enable joint"/"enable all" keeps today's behaviour unchanged);
 * "enable joint q2 q3" (terminal_thread_entry.c) narrows it to just the
 * listed queues. Checked only in joint_controller_cycle()'s per-channel
 * loop -- the responder side answers whatever it receives regardless, there
 * is nothing to gate there. */
static bool s_channel_enabled[JOINT_QUEUE_COUNT] BSP_PLACE_IN_SECTION(".stcm");

/* Global across every channel and slot: incremented once per FEEDBACK actually
 * accepted (CRC and cycle_id both valid), so comparing two channels' rx_seq at
 * print time says which one answered more recently, regardless of which TAS
 * cycle each landed in. DTCM, not .bss, same reason as every other new static
 * in this file (see the s_channel block comment). */
static uint32_t s_rx_seq BSP_PLACE_IN_SECTION(".stcm");

/* The last late replies seen by the controller (a reply whose cycle_id is older than the command now in flight): when it
 * happened (RTOS tick = ms since boot), which slot, how many cycles late, where in the cycle it arrived and where the
 * command had been sent. Shown on the detailed status screen, so a rare loss can be tied to a time of day without a debugger. */
#define JOINT_LATE_LOG_N   (16U)
typedef struct
{
    uint32_t tick_ms;
    uint16_t rx_ph_us;        /* hardware arrival phase of the late reply */
    uint16_t sent_ph_us;      /* send phase of the newest command of this slot */
    uint16_t prev_sent_ph_us; /* send phase of the command before it (the one the late reply answers when 1 cycle late) */
    uint16_t handled_ph_us;   /* phase when the RX task handled the late reply */
    uint16_t entry_ph_us;     /* phase when the controller task started this cycle's send sequence */
    uint16_t prev_entry_ph_us;
    uint16_t prev_exit_ph_us; /* phase when the previous cycle's send sequence ended */
    uint8_t  slot;
    uint8_t  cycles_late;
    uint8_t  cpu;             /* 1 = the reply reached the hardware before the next command (CPU-late), 0 = network-late */
} joint_late_rec_t;
static joint_late_rec_t s_late_log[JOINT_LATE_LOG_N] BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_late_log_n BSP_PLACE_IN_SECTION(".stcm");
static volatile uint16_t s_ctl_entry_ph_us BSP_PLACE_IN_SECTION(".stcm");
static volatile uint16_t s_ctl_prev_entry_ph_us BSP_PLACE_IN_SECTION(".stcm");
static volatile uint16_t s_ctl_prev_exit_ph_us BSP_PLACE_IN_SECTION(".stcm");

/* Responder side: replies that left much later than the command arrived (command hardware-RX -> reply handed to the TX
 * path), with the phases, so a reply that went out a cycle late can be tied to its time of day. */
#define JOINT_SLOW_LOG_N   (16U)
#define JOINT_SLOW_HOLD_US (300U)
typedef struct { uint32_t tick_ms; uint16_t cmd_rx_ph_us; uint16_t start_ph_us; uint16_t tx_ph_us; uint16_t hold_us; uint8_t q; uint8_t pad; } joint_slow_rec_t;
static joint_slow_rec_t s_slow_log[JOINT_SLOW_LOG_N] BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_slow_log_n BSP_PLACE_IN_SECTION(".stcm");

/* ---- Real-time services (2026-10-26): paced send, synchronized apply, safe state ----------------------------
 *
 * One heap block (pvPortMalloc, first use) instead of statics: DTCM has ~270 bytes left and a .bss change is the
 * one proven to stop the 2-hop slave's servo converging, so only the pointer lives in DTCM.
 *
 * The timer is g_timer0 = GPT0, which the FSP configuration generated for lwIP's bare-metal port (periodic,
 * 1 ms). That port no longer opens it (rm_lwip_sys_baremetal.c: sys_jiffies() reads the FreeRTOS tick; before that,
 * enabling lwIP took GPT0 over and the pacing silently fell back to the tick): 300 MHz, so 3.3 ns of resolution, and its overflow vector
 * (IRQ 5, priority 1, which FreeRTOS allows to call ...FromISR) is already in the vector table. It is used as a
 * ONE-SHOT, re-armed each time from the gPTP clock, never as a free-running period: the MCU clock and the gPTP
 * clock differ by a few ppm, and a re-aimed one-shot cannot accumulate that. The controller uses it to pace its
 * COMMAND (JOINT_TIMER_PACE), a responder to take a command to the application at its apply instant
 * (JOINT_TIMER_APPLY); a board is one or the other, so one timer is enough. */
/* 2026-11-14: the controller is released BEFORE the gate opens. It used to be released 5 us after the opening edge, and the COMMAND then left
 * at that instant plus the wake-up and start-up time of the task (about 55 us, but 115 us when the start was late: 69 % of the late FEEDBACKs
 * answered a COMMAND sent at 500 us or later). Released JOINT_PACE_LEAD_NS early, the task is normally already waiting in joint_tx_align() when the
 * gate opens, so the COMMAND leaves at the opening edge (400 us) and a late start only moves it by what exceeds the lead. */
#define JOINT_PACE_LEAD_NS         (55000U)
#define JOINT_PACE_PHASE_NS        (TAS_RT_WINDOW_START_NS - JOINT_PACE_LEAD_NS)
#define JOINT_PACE_MIN_DELAY_NS    (100000U)     /* never re-arm sooner than this (a cycle is added instead) */
#define JOINT_PACE_TIMEOUT_MS      (3U)          /* the timer did not fire (clock invalid): send anyway, re-arm */
/* The apply instant is the first cycle boundary after (send phase + this lead). Every COMMAND of one cycle must get the
 * SAME boundary, or the board whose command is sent late in the burst applies one cycle after the others and is then
 * overtaken by the next cycle's command (a lost feedback and an "early" apply). Commands go out one after another, about
 * 62 us apart, from JOINT_PACE_PHASE_NS (405 us) up to the end of the RT window (TAS_RT_WINDOW_END_NS, 900 us). With the
 * old 300 us the cut-off was at 700 us: the 5th slot (avg 673, max 751 us) crossed it 0.12% of the time, a 6th slot would
 * have crossed it half of the time. The lead must put the cut-off beyond the window end; what is left (>= 150 us) still
 * covers the farthest board's receive time (51 us at 5 hops, worst seen 166 us). */
#define JOINT_APPLY_MIN_LEAD_NS    (120000U)
#define JOINT_APPLY_MAX_FUTURE_NS  (5000000U)    /* further ahead than this means "already passed" (mod 1 s) */
/* The synchronized apply (every board executes a command at the same gPTP instant, armed on GPT0) is switched OFF for
 * now: the command delay is being worked on first, and the apply is to be redone later (a hardware-triggered instant
 * instead of a timer interrupt, see the discussion of the +20 us tail). Off means: no apply instant is put in the
 * COMMAND, the responder hands a command to the application as soon as it has answered, GPT0 is not used on the
 * responder, and the apply lines are not on the status screen. Set to 1 to bring all of it back. */
#define JOINT_APPLY_ENABLED        (0)
#define JOINT_APPLY_HIST_BINS      (6U)
/* 1 = the late-reply log also records the settling period (a test knob: with the start-up probes there is nothing to
 * hide, and 1 shows at once if they stop working). */
#define JOINT_LATE_LOG_IN_SETTLING (0U)
#define JOINT_STATS_WARMUP_MS      (15000U)     /* statistics of a slot start this long after its first answer (or after a new election) */
#define JOINT_APPLY_TAIL_NS        (5000U)       /* an apply error at least this large is recorded with its position in the second */
#define JOINT_APPLY_ARM_COMP_NS    (5200U)       /* clock read + timer start + interrupt entry, taken off the delay (measured +3.7 us at 1.5) */
#define JOINT_SAFE_TIMEOUT_DEFAULT_MS (5U)       /* 5 cycles without a valid COMMAND */
#define JOINT_SAFE_RESUME_CMDS     (3U)          /* valid commands needed in a row to leave the safe state */
#define JOINT_SAFE_FAULT_REPORT    (200U)        /* feedbacks that carry the fault flag after resuming */

typedef enum { JOINT_TIMER_IDLE = 0, JOINT_TIMER_PACE = 1, JOINT_TIMER_APPLY = 2 } joint_timer_mode_t;

typedef struct
{
    timer_cfg_t            timer_cfg;                   /* copy of g_timer0_cfg: one-shot, our callback */
    SemaphoreHandle_t      pace_sem;
    uint32_t               timer_hz;
    volatile uint8_t       timer_mode;                  /* joint_timer_mode_t */
    bool                   timer_open;
    bool                   pace_on;
    bool                   apply_on;
    uint32_t               pace_fire_count;
    uint32_t               pace_timeout_count;

    volatile bool          apply_pending;
    joint_command_t        apply_cmd;
    uint8_t                apply_stream;
    uint32_t               apply_at_ns;
    uint32_t               apply_count;
    uint32_t               apply_late_count;            /* arrived after its own instant: applied at once, late */
    uint32_t               apply_early_count;           /* still waiting for its instant when a newer command arrived: applied at once, early */
    uint32_t               apply_hist[JOINT_APPLY_HIST_BINS];   /* |error| spread: <1, 1-2, 2-5, 5-10, 10-20, >=20 us */
    uint32_t               apply_tail_total;            /* commands with |error| >= JOINT_APPLY_TAIL_NS */
    uint16_t               apply_tail_ms[1000];         /* ... by millisecond of the second their instant fell in: shows a periodic cause */
    int32_t                apply_err_min_ns;            /* instant actually reached - instant asked for */
    int32_t                apply_err_max_ns;
    uint32_t               rx_lat_min_us;               /* controller's send instant -> this board's receive, UINT32_MAX = none yet */
    uint32_t               rx_lat_max_us;
    /* Responder: how many COMMANDs never arrived, from the gaps in the controller's cycle_id (it grows by one per
     * COMMAND per slot). The count of commands the controller sent minus the ones that got here, seen from this side;
     * 0 on every board while the controller reports "lost" means the commands arrived and the loss is on the way back. */
    uint32_t               cmd_gap[JOINT_QUEUE_COUNT];
    uint32_t               cmd_gap_last[JOINT_QUEUE_COUNT];
    bool                   cmd_gap_valid[JOINT_QUEUE_COUNT];
    /* Controller side, per slot: where in the TAS cycle the COMMAND was handed to the hardware. The apply instant is
     * the first cycle boundary after (that phase + JOINT_APPLY_MIN_LEAD_NS), so a send at or after
     * (cycle - lead) gets the boundary one cycle later than the other slots' commands of the same cycle. */
    uint32_t               tx_phase_max_ns[JOINT_FEATURE_MAX_JOINTS];
    uint64_t               tx_phase_sum_us[JOINT_FEATURE_MAX_JOINTS];
    uint32_t               tx_phase_n[JOINT_FEATURE_MAX_JOINTS];
    uint32_t               tx_phase_over[JOINT_FEATURE_MAX_JOINTS];     /* sends that got the later boundary */
    /* Controller: the loss / error / latency statistics of a channel start JOINT_STATS_WARMUP_MS after the slot first
     * answered, so what happens while the chain is still coming up (a command or two lost, a first round trip of a
     * second) is not shown as a problem for the rest of the run. warm_base_sent is the send count at that moment, so
     * "sent" on the screen counts from the same point (cmd_sent_count itself keeps running: it also drives the default
     * setpoint). live_ms: 0 = not answered yet. */
    uint32_t               live_ms[JOINT_QUEUE_COUNT][JOINT_FEATURE_MAX_JOINTS];
    uint32_t               warm_base_sent[JOINT_QUEUE_COUNT][JOINT_FEATURE_MAX_JOINTS];
    bool                   warm[JOINT_QUEUE_COUNT][JOINT_FEATURE_MAX_JOINTS];
    joint_apply_callback_t apply_cb;
    void *                 apply_ctx;

    uint32_t               safe_timeout_ms;
    TickType_t             last_cmd_tick[JOINT_QUEUE_COUNT];
    bool                   safe[JOINT_QUEUE_COUNT];
    uint32_t               safe_entries[JOINT_QUEUE_COUNT];
    uint32_t               safe_resume_base[JOINT_QUEUE_COUNT];
    uint16_t               fault_report[JOINT_QUEUE_COUNT];
    joint_command_t        last_cmd[JOINT_QUEUE_COUNT];
} joint_rt_t;

static joint_rt_t * s_rt BSP_PLACE_IN_SECTION(".stcm");

/* Task context only (allocates). The interrupt uses s_rt directly. */
static joint_rt_t * joint_rt(void)
{
    if (NULL == s_rt)
    {
        joint_rt_t * p_rt = (joint_rt_t *) pvPortMalloc(sizeof(joint_rt_t));

        if (NULL != p_rt)
        {
            memset(p_rt, 0, sizeof(*p_rt));
            p_rt->pace_on             = true;
            p_rt->apply_on            = (0 != JOINT_APPLY_ENABLED);
            p_rt->safe_timeout_ms     = JOINT_SAFE_TIMEOUT_DEFAULT_MS;
            p_rt->apply_err_min_ns    = INT32_MAX;
            p_rt->apply_err_max_ns    = INT32_MIN;
            p_rt->rx_lat_min_us       = UINT32_MAX;
            p_rt->pace_sem            = xSemaphoreCreateBinary();
            s_rt                      = p_rt;
        }
    }

    return s_rt;
}

/* Responder side: one mailbox per CHANNEL, not per slot -- a responder only
 * ever has one slot, itself, so the slot dimension collapses here the way it
 * does not on the controller side above. */
static joint_command_mailbox_t s_channel_mailbox[JOINT_QUEUE_COUNT];
static volatile bool           s_channel_pending[JOINT_QUEUE_COUNT] BSP_PLACE_IN_SECTION(".stcm");
static struct
{
    uint32_t cmd_received_count;
    uint32_t feedback_sent_count;
    uint32_t crc_error_count;

    /* modify 2026-09-27: (this board's rx_synced_ns - the COMMAND's
     * tx_instant_ns), i.e. GM-send to here-receive, computed directly from
     * the wire-carried timestamp -- no round trip needed. Replaces
     * fb_tx_phase_ns/fbtx on the printed line: that was this board's own
     * FEEDBACK transmit phase, useful for judging THIS board's TAS window
     * but not "how long did it take to get here", which is what actually
     * matters for a responder. */
    uint32_t last_gm_rx_latency_us;
} s_channel_responder_stats[JOINT_QUEUE_COUNT];

/* 2026-09-28 diagnostic, transit (bridge) nodes only: splits the GM-to-final-node
 * gm_latency number (which already includes this hop) into "GM -> this board's
 * RX" and "this board's RX -> this board handing the frame back to joint_write()"
 * -- the two hop-latency candidates raised while chasing the 2-hop RT latency
 * being multiple ms instead of the expected <1ms (single-Q2 test ruled out
 * Q2-Q7 contention as the cause, so the next question is where in THIS hop the
 * time goes: software relay delay vs something past joint_write() this board
 * cannot see, e.g. the TAS gate holding it). COMMAND frames only -- FEEDBACK
 * carries no tx_instant_ns to measure against. Read-only instrumentation, not a
 * fix: joint_relay_transit()'s forwarding behaviour is unchanged. */
static struct
{
    uint32_t gm_to_here_us;      /* GM tx_instant_ns -> this board's rx_synced_ns */
    uint32_t relay_submit_us;    /* this board's rx_synced_ns -> its own joint_write() call */
    uint32_t relay_count;
} s_relay_stats[JOINT_QUEUE_COUNT];

/* MFWD hardware cut-through offload, ported from the 29_09 sibling project (its joint_feature.c
 * "MFWD cut-through offload" block). Deliberately scoped to ONE stream, the unicast COMMAND/FEEDBACK
 * of JOINT_CT_STREAM, unlike that project where it is the only Joint stream: this project's Q2-Q7
 * (JOINT_QUEUE_COUNT=6) all go to the same destination MAC, and an MFWD rule can only match on
 * frame-header fields (dest MAC, EtherType, ingress port, RA8T2 UM 30.5.2.1.1) -- stream_id lives in
 * the payload, invisible to the switch.
 *
 * The stream is therefore separated by EtherType: the cut-through stream is sent with
 * JOINT_ETHERTYPE_CT (joint_ethertype_for()) and every other stream with JOINT_ETHERTYPE. The rule
 * matches JOINT_ETHERTYPE_CT only, so the other streams never reach it: they keep the CPU relay path
 * and their own egress queue regardless of s_ct_enabled.
 *
 * A cut-through frame does NOT use an ESWM queue on a bridge. MFWD hands it to ETHA's separate cut-through
 * descriptor queue (EACTDQDC) and the ETHA cut-through TX shaper (the ninth TAS gate, tas.c), all as
 * an express frame (UM 32.1, 32.5.1.4, 32.5.1.7.1). The stream's own queue (JOINT_CT_STREAM) is only
 * used when the CPU sends or relays it (controller, end boards, or a bridge with cut-through off).
 *
 * The part has 8 cut-through rules; this feature needs at most one per ingress port (a wildcard on the
 * EtherType, see the comment above joint_ct_find_rule()), so a chain of any length is forwarded in hardware.
 * The tables below are indexed flat by rule index (rule k = [k / JOINT_CT_SLOTS_PER_DIR][k %
 * JOINT_CT_SLOTS_PER_DIR]); the 2 x 4 shape is only the 8 entries the original per-direction split used. */
#define JOINT_CT_SLOTS_PER_DIR (4U)
static const uint8_t s_ct_rule_index[NUMBER_OF_ETHERNET_PORTS][JOINT_CT_SLOTS_PER_DIR] =
{
    { 0U, 1U, 2U, 3U },
    { 4U, 5U, 6U, 7U },
};
static uint8_t s_ct_learned_mac[NUMBER_OF_ETHERNET_PORTS][JOINT_CT_SLOTS_PER_DIR][6] BSP_PLACE_IN_SECTION(".stcm");
static bool    s_ct_rule_active[NUMBER_OF_ETHERNET_PORTS][JOINT_CT_SLOTS_PER_DIR]    BSP_PLACE_IN_SECTION(".stcm");
/* Do not rely on a C initializer in .dtcm -- see s_ct_enabled's assignment in joint_feature_start(). */
static bool    s_ct_enabled BSP_PLACE_IN_SECTION(".stcm");
static bool    s_ct_policy_initialized BSP_PLACE_IN_SECTION(".stcm");
/* 2026-10-07: FWCTTCi0.CTDFM mode for newly armed rules. false = CTDFM 0 = true cut-through (the default,
 * what "joint ct on" means); true = CTDFM 1 = the switch's own store-and-forward. Console: "joint ct cut" /
 * "joint ct sf" (re-arms: every rule is disarmed and re-learned). A/B knob for telling the two apart. */
static bool    s_ct_sf BSP_PLACE_IN_SECTION(".stcm");
static bool    s_ct_queue_ready BSP_PLACE_IN_SECTION(".stcm");   /* ETHA cut-through queue depth programmed */

/* 2026-10-07 debug knobs for getting a TRUE cut-through rule (CTDFM=0) to forward at all -- see "joint ct
 * mt|opt|regs" and "joint len" in terminal_thread_entry.c. Runtime so each attempt is a console command, not
 * a build+flash. All applied at the next arm (every setter disarms all rules first).
 *   s_ct_mt_ns : FWCTGC1i.CTMT, "Cut-Through Maximum time" in ns (UM 30.3.1.2.2); 0 = computed from the frame length
 *   s_ct_opt   : bit0 CTCME (mirror a copy to the CPU), bit1 CTEME (Ethernet mirroring),
 *                bit2 add the CPU port (CTDV bit2) as an extra destination (CPU is always store-and-forward)
 *   s_min_frame_len : wire length frames are padded to (default JOINT_MIN_FRAME_LEN) */
static uint32_t s_ct_mt_ns          BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_ct_opt            BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_min_frame_len     BSP_PLACE_IN_SECTION(".stcm");
static bool     s_tune_initialized  BSP_PLACE_IN_SECTION(".stcm");
static void joint_tune_init_once(void)
{
    if (!s_tune_initialized)
    {
        s_ct_mt_ns         = 0UL;           /* 0 = auto, see joint_ct_mt_ns() */
        s_ct_opt           = 0U;
        s_min_frame_len    = JOINT_MIN_FRAME_LEN;
        s_tune_initialized = true;
    }
}

/**********************************************************************************************************************
 * Ports, MACs, identity
 *********************************************************************************************************************/

static const uint8_t * joint_mac_for_port(uint16_t port)
{
    return (0U == port) ? g_ether0_mac_address : g_ether1_mac_address;
}

/* A port BMCA has put into service. Used to decide where to broadcast; a
 * disabled port has no neighbour so announcing on it is pure noise. */
static bool joint_port_active(uint16_t port)
{
    return (disabled_port != g_domains[0].selected_state[port]);
}

/* gPTP's BMCA result, read exactly the way main_thread_entry.c's detect_role()
 * reads it: GM is the board whose port0 is disabled and port1 is master.
 * Returns JOINT_ROLE_AUTO while the election has not settled. */
static joint_role_t joint_role_from_bmca(void)
{
    uint8_t const p0 = g_domains[0].selected_state[0];
    uint8_t const p1 = g_domains[0].selected_state[1];

    if ((disabled_port == p0) && (master_port == p1)) { return JOINT_ROLE_CONTROLLER; }
    if ((disabled_port == p0) && (slave_port == p1))  { return JOINT_ROLE_RESPONDER; }
    if ((slave_port == p0) && (master_port == p1))    { return JOINT_ROLE_RESPONDER; }

    return JOINT_ROLE_AUTO;             /* not settled */
}

/* Same port states, read for position instead of role: a board with a master
 * port still has something downstream of it, a board without one is the far
 * end of the chain. Sent in the ANNOUNCE so the controller can target the end
 * of the chain without being told the topology. */
static uint8_t joint_node_kind_from_bmca(void)
{
    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        if (master_port == g_domains[0].selected_state[port])
        {
            return JOINT_NODE_TRANSIT;
        }
    }

    return JOINT_NODE_END;
}

static void joint_load_own_uid(void)
{
    bsp_unique_id_t const * p_uid = R_BSP_UniqueIdGet();

    /* Last JOINT_UID_LEN bytes of the 16-byte factory UID -- the same source
     * board_mac.c derives the MAC from, so a UID printed here can be matched
     * against the MAC printed by the "mac" console command. */
    memcpy(s_own_uid, &p_uid->unique_id_bytes[16U - JOINT_UID_LEN], JOINT_UID_LEN);
}

/**********************************************************************************************************************
 * CRC
 *********************************************************************************************************************/

static uint16_t joint_crc16_ccitt(const uint8_t *p_data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;

    for (uint32_t i = 0U; i < length; i++)
    {
        crc ^= (uint16_t) p_data[i] << 8;
        for (uint8_t bit = 0U; bit < 8U; bit++)
        {
            uint32_t shifted = (uint32_t) crc << 1U;
            crc = (0U != (crc & 0x8000U)) ? (uint16_t) (shifted ^ 0x1021U) : (uint16_t) shifted;
        }
    }

    return crc;
}

/* crc_offset is offsetof(<message type>, crc): every message CRCs everything
 * in front of that field, header included. */
static void joint_seal(void *p_msg, uint32_t crc_offset)
{
    uint16_t crc = joint_crc16_ccitt((const uint8_t *) p_msg, crc_offset);
    memcpy((uint8_t *) p_msg + crc_offset, &crc, sizeof(crc));
}

static bool joint_crc_valid(const void *p_msg, uint32_t crc_offset)
{
    uint16_t crc;
    memcpy(&crc, (const uint8_t *) p_msg + crc_offset, sizeof(crc));

    return crc == joint_crc16_ccitt((const uint8_t *) p_msg, crc_offset);
}

/**********************************************************************************************************************
 * Time
 *********************************************************************************************************************/

/* The synchronized gPTP clock (timer 1), the same domain app_ether.c converts
 * hardware RX timestamps into. Used for the TX side only: it stamps a command
 * just before it is queued, so the interval it starts is an application
 * enqueue instant and still contains TAS queueing and TX task scheduling.
 *
 * The receive end of that interval no longer comes from here -- it is the
 * hardware RX timestamp app_ether.c hands the frame handler. See
 * joint_channel_handle_feedback(). */
static uint64_t joint_get_gptp_time_ns(void)
{
    uint32_t sec  = 0U;
    uint32_t nsec = 0U;

    read_time_value(0U, &sec, &nsec);
    return ((uint64_t) sec * JOINT_ONE_SECOND_NS) + nsec;
}

/**********************************************************************************************************************
 * TX
 *********************************************************************************************************************/

/* Spins until the TAS cycle phase is inside [JOINT_TX_AIM_START_NS, aim_end_ns),
 * so the frame that follows is handed to the hardware while the RT gate is open
 * rather than sitting behind a shut gate. Every caller passes JOINT_TX_AIM_END_NS
 * -- see the JOINT_TX_* block for why there is only the one policy now.
 *
 * Reads the SYNCHRONIZED clock, which is the one the gate control list runs on
 * (tas_cfg.gptp_timer_number = TAS_GPTP_TIMER). Aiming with the FreeRTOS tick
 * instead is what produced the drift this replaces.
 *
 * Returns without waiting when already inside the band, and gives up after
 * JOINT_TX_ALIGN_MAX_POLLS so a stopped clock degrades to the unaligned behaviour
 * rather than hanging the task.
 *
 * Must only be called from the Joint task (priority 6). Never from app_ether's RX
 * task (priority 7): spinning there would stall the path that carries gPTP, which
 * is why the relay in joint_relay_transit() is left unaligned. */
static void joint_tx_align(uint32_t aim_end_ns)
{
    uint32_t sec  = 0U;
    uint32_t nsec = 0U;

    if (s_tx_align_off)
    {
        return;
    }

    for (uint32_t polls = 0U; polls < JOINT_TX_ALIGN_MAX_POLLS; polls++)
    {
        read_time_value(0U, &sec, &nsec);
        (void) sec;                     /* phase is sub-second by construction */

        uint32_t phase = nsec % JOINT_TAS_CYCLE_NS;

        if ((phase >= JOINT_TX_AIM_START_NS) && (phase < aim_end_ns))
        {
            return;
        }
    }
}

/**********************************************************************************************************************
 * Real-time services: hardware timer, paced send, synchronized apply, safe state (see joint_rt_t)
 *********************************************************************************************************************/

static void joint_timer_arm_ns(uint32_t delay_ns)
{
    uint64_t counts = ((uint64_t) delay_ns * s_rt->timer_hz) / JOINT_ONE_SECOND_NS;

    if (counts < 16U) { counts = 16U; }

    /* One-shot: the timer is stopped after it expired, and R_GPT_PeriodSet() on a stopped timer loads the period and
     * clears the counter, so period + start is the whole re-arm. */
    (void) R_GPT_Stop(&g_timer0_ctrl);
    (void) R_GPT_PeriodSet(&g_timer0_ctrl, (uint32_t) counts);
    (void) R_GPT_Start(&g_timer0_ctrl);
}

/* Time to the next JOINT_PACE_PHASE_NS of the TAS cycle, given the sub-second part of the clock just read. */
static uint32_t joint_pace_delay_ns(uint32_t nsec)
{
    uint32_t phase = nsec % JOINT_TAS_CYCLE_NS;
    uint32_t target = (0U != s_pace_phase_ns) ? s_pace_phase_ns : JOINT_PACE_PHASE_NS;
    uint32_t delay = (target + JOINT_TAS_CYCLE_NS - phase) % JOINT_TAS_CYCLE_NS;

    return (delay < JOINT_PACE_MIN_DELAY_NS) ? (delay + JOINT_TAS_CYCLE_NS) : delay;
}

static void joint_apply_fire(uint32_t now_sub_ns, bool clock_ok)
{
    int64_t err = clock_ok ? ((int64_t) now_sub_ns - (int64_t) s_rt->apply_at_ns) : 0;

    if (err > (int64_t) (JOINT_ONE_SECOND_NS / 2U))        { err -= (int64_t) JOINT_ONE_SECOND_NS; }
    else if (err < -(int64_t) (JOINT_ONE_SECOND_NS / 2U))  { err += (int64_t) JOINT_ONE_SECOND_NS; }

    s_rt->apply_count++;
    if ((int32_t) err < s_rt->apply_err_min_ns) { s_rt->apply_err_min_ns = (int32_t) err; }
    if ((int32_t) err > s_rt->apply_err_max_ns) { s_rt->apply_err_max_ns = (int32_t) err; }

    if (clock_ok)
    {
        uint32_t mag = (err < 0) ? (uint32_t) (-err) : (uint32_t) err;
        uint32_t bin = (mag < 1000U) ? 0U : (mag < 2000U) ? 1U : (mag < 5000U) ? 2U : (mag < 10000U) ? 3U :
                       (mag < 20000U) ? 4U : 5U;

        s_rt->apply_hist[bin]++;
        if (mag >= JOINT_APPLY_TAIL_NS)
        {
            uint32_t ms = (s_rt->apply_at_ns / 1000000U) % 1000U;

            s_rt->apply_tail_total++;
            if (s_rt->apply_tail_ms[ms] < UINT16_MAX) { s_rt->apply_tail_ms[ms]++; }
        }
    }

    if (NULL != s_rt->apply_cb)
    {
        s_rt->apply_cb(&s_rt->apply_cmd, s_rt->apply_stream, s_rt->apply_ctx);
    }

    s_rt->apply_pending = false;
}

/* GPT0 overflow (one-shot expiry). Interrupt context, priority 1. */
static void joint_timer_callback(timer_callback_args_t * p_args)
{
    if ((NULL == s_rt) || (TIMER_EVENT_CYCLE_END != p_args->event)) { return; }

    BaseType_t woken    = pdFALSE;
    uint32_t   sec      = 0U;
    uint32_t   nsec     = 0U;
    bool       clock_ok = (err_successful == read_time_value(0U, &sec, &nsec));

    if (JOINT_TIMER_PACE == s_rt->timer_mode)
    {
        /* Aim the next one first (its delay is measured from the clock read above), then release the task. */
        joint_timer_arm_ns(clock_ok ? joint_pace_delay_ns(nsec) : JOINT_TAS_CYCLE_NS);
        s_rt->pace_fire_count++;
        (void) xSemaphoreGiveFromISR(s_rt->pace_sem, &woken);
    }
    else if (JOINT_TIMER_APPLY == s_rt->timer_mode)
    {
        if (s_rt->apply_pending)
        {
            joint_apply_fire(nsec, clock_ok);
        }
    }
    else
    {
        /* nothing armed */
    }

    portYIELD_FROM_ISR(woken);
}

static bool joint_timer_open(void)
{
    joint_rt_t * p_rt = joint_rt();

    if ((NULL == p_rt) || (NULL == p_rt->pace_sem)) { return false; }
    if (p_rt->timer_open)                           { return true; }

    p_rt->timer_cfg             = g_timer0_cfg;
    p_rt->timer_cfg.mode        = TIMER_MODE_ONE_SHOT;
    p_rt->timer_cfg.p_callback  = joint_timer_callback;

    if (FSP_SUCCESS != R_GPT_Open(&g_timer0_ctrl, &p_rt->timer_cfg))
    {
        return false;
    }

    timer_info_t info = {0};
    (void) R_GPT_InfoGet(&g_timer0_ctrl, &info);
    p_rt->timer_hz   = (0U != info.clock_frequency) ? info.clock_frequency : 300000000U;
    p_rt->timer_mode = JOINT_TIMER_IDLE;
    p_rt->timer_open = true;

    return true;
}

static void joint_timer_close(void)
{
    if ((NULL == s_rt) || (!s_rt->timer_open)) { return; }

    (void) R_GPT_Stop(&g_timer0_ctrl);
    (void) R_GPT_Close(&g_timer0_ctrl);
    s_rt->timer_mode    = JOINT_TIMER_IDLE;
    s_rt->apply_pending = false;
    s_rt->timer_open    = false;
}

static void joint_pace_start(void)
{
    uint32_t sec = 0U, nsec = 0U;

    (void) xSemaphoreTake(s_rt->pace_sem, 0U);
    s_rt->timer_mode = JOINT_TIMER_PACE;
    joint_timer_arm_ns((err_successful == read_time_value(0U, &sec, &nsec)) ? joint_pace_delay_ns(nsec)
                                                                              : JOINT_TAS_CYCLE_NS);
}

/* Controller: blocks until the paced instant of this cycle. Returns false when pacing is off or unavailable, in
 * which case the caller keeps its vTaskDelayUntil() cadence. */
static bool joint_pace_wait(TickType_t * p_last_wake)
{
    if (NULL == s_rt) { return false; }

    if ((!s_rt->pace_on) || (!s_rt->timer_open))
    {
        if (JOINT_TIMER_PACE == s_rt->timer_mode)
        {
            (void) R_GPT_Stop(&g_timer0_ctrl);
            s_rt->timer_mode = JOINT_TIMER_IDLE;
            *p_last_wake     = xTaskGetTickCount();
        }
        return false;
    }

    if (JOINT_TIMER_PACE != s_rt->timer_mode)
    {
        joint_pace_start();
    }

    if (pdTRUE != xSemaphoreTake(s_rt->pace_sem, pdMS_TO_TICKS(JOINT_PACE_TIMEOUT_MS)))
    {
        s_rt->pace_timeout_count++;
        joint_pace_start();         /* no gPTP clock yet, or the timer was lost: send anyway and aim again */
    }

    *p_last_wake = xTaskGetTickCount();
    return true;
}

static void joint_apply_now(const joint_command_t * p_cmd, uint8_t stream_id)
{
    if ((NULL != s_rt) && (NULL != s_rt->apply_cb))
    {
        s_rt->apply_cb(p_cmd, stream_id, s_rt->apply_ctx);
    }
}

/* Responder, task context, after the FEEDBACK of a command went out: remember it for the safe state, and hand
 * the command to the application at its apply instant. */
static void joint_rt_command_done(uint8_t queue_index, const joint_command_t * p_cmd)
{
    if (NULL == s_rt) { return; }

    s_rt->last_cmd[queue_index] = *p_cmd;

    uint8_t stream_id = JOINT_QUEUE_STREAM_ID(queue_index);

    if ((!s_rt->apply_on) || (!s_rt->timer_open) || (JOINT_CT_STREAM != stream_id) || (0U == p_cmd->apply_at_ns))
    {
        joint_apply_now(p_cmd, stream_id);
        return;
    }

    uint32_t now_sub = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
    uint32_t delay   = (uint32_t) (((uint64_t) p_cmd->apply_at_ns + JOINT_ONE_SECOND_NS - now_sub) % JOINT_ONE_SECOND_NS);

    taskENTER_CRITICAL();

    if (s_rt->apply_pending)
    {
        /* The previous instant has not come yet although a newer command is here: do not lose it. It is applied
         * now, i.e. EARLY (negative error), which breaks the common instant for that one command; counted apart
         * from the commands that really arrived late. */
        (void) R_GPT_Stop(&g_timer0_ctrl);
        s_rt->apply_early_count++;
        joint_apply_fire((uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS), true);
    }

    if (delay > JOINT_APPLY_MAX_FUTURE_NS)
    {
        /* Its instant has already passed (arrived too late, or the clocks disagree): apply now, and say so. */
        s_rt->apply_late_count++;
        s_rt->apply_cmd     = *p_cmd;
        s_rt->apply_stream  = stream_id;
        s_rt->apply_at_ns   = p_cmd->apply_at_ns;
        joint_apply_fire(now_sub, true);
    }
    else
    {
        s_rt->apply_cmd     = *p_cmd;
        s_rt->apply_stream  = stream_id;
        s_rt->apply_at_ns   = p_cmd->apply_at_ns;
        s_rt->apply_pending = true;
        s_rt->timer_mode    = JOINT_TIMER_APPLY;
        joint_timer_arm_ns((delay > JOINT_APPLY_ARM_COMP_NS) ? (delay - JOINT_APPLY_ARM_COMP_NS) : 1U);
    }

    taskEXIT_CRITICAL();
}

/* How long the responder may sleep: short while a channel is being watched, else the idle poll. */
static uint32_t joint_responder_wait_ms(void)
{
    if ((NULL != s_rt) && (0U != s_rt->safe_timeout_ms))
    {
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            if (0U != s_rt->last_cmd_tick[q]) { return 2U; }
        }
    }

    return JOINT_RESPONDER_POLL_MS;
}

/* Responder safe state, per channel: no valid COMMAND for safe_timeout_ms -> outputs off. */
static void joint_safe_state_check(void)
{
    if ((NULL == s_rt) || (0U == s_rt->safe_timeout_ms)) { return; }

    TickType_t now = xTaskGetTickCount();

    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        TickType_t last = s_rt->last_cmd_tick[q];

        if (0U == last) { continue; }                       /* this channel never carried a command */

        int32_t age = (int32_t) (now - last);               /* the RX task may have stored a tick after `now` */
        if (age < 0) { age = 0; }

        if (!s_rt->safe[q])
        {
            if ((uint32_t) age > s_rt->safe_timeout_ms)
            {
                joint_command_t safe_cmd = s_rt->last_cmd[q];
                uint8_t         stream   = JOINT_QUEUE_STREAM_ID(q);

                s_rt->safe[q] = true;
                s_rt->safe_entries[q]++;
                s_rt->safe_resume_base[q] = s_channel_responder_stats[q].cmd_received_count;

                safe_cmd.enable          = 0U;
                safe_cmd.target_velocity = 0.0F;
                safe_cmd.target_torque   = 0.0F;      /* the position is left where the last command put it */

                if (NULL != s_responder_callback)
                {
                    joint_feedback_t fb = {0};
                    s_responder_callback(&safe_cmd, &fb, stream, s_responder_callback_context);
                }
                joint_apply_now(&safe_cmd, stream);

                SEGGER_RTT_printf(0, "[joint] q%u SAFE: no valid command for %lu ms -> enable=0 velocity=0 torque=0 (entry %lu)\r\n",
                                  (unsigned) stream, (unsigned long) age, (unsigned long) s_rt->safe_entries[q]);
            }
        }
        else if ((uint32_t) age <= 2U)
        {
            if ((s_channel_responder_stats[q].cmd_received_count - s_rt->safe_resume_base[q]) >= JOINT_SAFE_RESUME_CMDS)
            {
                s_rt->safe[q]         = false;
                s_rt->fault_report[q] = JOINT_SAFE_FAULT_REPORT;
                SEGGER_RTT_printf(0, "[joint] q%u commands back, outputs released\r\n", (unsigned) JOINT_QUEUE_STREAM_ID(q));
            }
        }
        else
        {
            /* still silent */
        }
    }
}

static void joint_print_rt_summary(void)
{
    if (NULL == s_rt) { return; }

    if (0U != s_rt->safe_timeout_ms)
    {
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            if (0U == s_rt->last_cmd_tick[q]) { continue; }
            SEGGER_RTT_printf(0, "q=%u safe %s timeout=%lums entries=%lu\r\n", (unsigned) JOINT_QUEUE_STREAM_ID(q),
                              s_rt->safe[q] ? "SAFE" : "ok", (unsigned long) s_rt->safe_timeout_ms,
                              (unsigned long) s_rt->safe_entries[q]);
        }
    }

    if (0U != s_rt->apply_count)
    {
        SEGGER_RTT_printf(0, "apply %s n=%lu late=%lu early=%lu err min/max=%ld/%ldns\r\n", s_rt->apply_on ? "sync" : "off",
                          (unsigned long) s_rt->apply_count, (unsigned long) s_rt->apply_late_count,
                          (unsigned long) s_rt->apply_early_count,
                          (long) s_rt->apply_err_min_ns, (long) s_rt->apply_err_max_ns);
    }
}

/* Setting APP_FEATURE_JOINT_TAS_Q2_BUILD to 0 yields a clean Q0 baseline.
 * The IPV path goes through app_ether_tx() (app_ether.c), the same shared-RMAC
 * TX entry point lwIP uses, so Joint no longer has its own direct
 * R_RMAC_WriteWithIpv() call. The Q0 baseline still writes the ether_instance_t
 * directly -- app_ether_tx() has no plain (non-IPV) mode, and this is a debug
 * fallback, not a path worth adding one for; the Q3 stream did not get a
 * baseline branch of its own for the same reason.
 *
 * tx_class added 2026-09-27 for the Q3 stream -- every existing caller now
 * passes APP_ETHER_CLASS_JOINT explicitly instead of it being implicit here. */
static fsp_err_t joint_write(uint16_t port, void *p_frame, uint32_t frame_len, app_ether_class_t tx_class)
{
#if APP_FEATURE_JOINT_TAS_Q2_BUILD
    return app_ether_tx(port, p_frame, (uint16_t) frame_len, tx_class);
#else
    (void) tx_class;
    const ether_instance_t *p_ether = (0U == port) ? &g_ether0 : &g_ether1;
    return p_ether->p_api->write(p_ether->p_ctrl, p_frame, frame_len);
#endif
}

/* EtherType a frame goes out with. The cut-through stream is the unicast COMMAND/FEEDBACK of
 * JOINT_CT_STREAM (JOINT_ETHERTYPE_CT, the key of the MFWD rule on a bridge); everything else,
 * including ANNOUNCE/ASSIGN, keeps JOINT_ETHERTYPE. Independent of whether cut-through
 * is currently on: with it off the CPU relay forwards the same frames. */
/* Streams other than JOINT_CT_STREAM that are sent as cut-through too (bit n = Qn). DTCM, zero = none. */
static uint8_t s_ct_extra_streams BSP_PLACE_IN_SECTION(".stcm");

static bool joint_stream_is_ct(uint8_t stream_id)
{
    return (JOINT_CT_STREAM == stream_id) ||
           ((stream_id < 8U) && (0U != (s_ct_extra_streams & (1U << stream_id))));
}

static uint16_t joint_ethertype_for(const void *p_payload, const uint8_t *p_dest_mac)
{
    const joint_header_t *p_header = (const joint_header_t *) p_payload;
    bool                  broadcast = (0xFFU == p_dest_mac[0]) && (0xFFU == p_dest_mac[1]) &&
                                      (0xFFU == p_dest_mac[2]) && (0xFFU == p_dest_mac[3]) &&
                                      (0xFFU == p_dest_mac[4]) && (0xFFU == p_dest_mac[5]);

    if ((!broadcast) && joint_stream_is_ct(p_header->stream_id) &&
        ((JOINT_MSG_COMMAND == p_header->msg_type) || (JOINT_MSG_COMMAND_BATCH == p_header->msg_type) ||
         (JOINT_MSG_FEEDBACK == p_header->msg_type)))
    {
        return JOINT_ETHERTYPE_CT;
    }

    return JOINT_ETHERTYPE;
}

/* Build and send one Joint frame. joint_task is the only caller -- see the
 * thread-safety note in the file header. */
static bool joint_tx_ex(uint16_t port, const uint8_t *p_dest_mac, const void *p_payload, uint32_t payload_len,
                        app_ether_class_t tx_class, uint8_t *p_tx_buf, uint32_t max_payload)
{
    if ((port >= NUMBER_OF_ETHERNET_PORTS) || (payload_len > max_payload)) { return false; }

    /* tx_class is always APP_ETHER_CLASS_JOINT..APP_ETHER_CLASS_JOINT_Q7 here
     * (never LWIP) -- see app_ether.h's contiguous-range comment. Picks this
     * call's own row so a zerocopy send in flight on one queue is never
     * overwritten by another queue's send before the HW is done reading it
     * (ASSIGN/ANNOUNCE, which pass plain APP_ETHER_CLASS_JOINT, share Q2's row --
     * they are one-off/low-rate, not the back-to-back Q2-Q7 cyclic path). */

    uint32_t frame_len = JOINT_FRAME_HEADER_LEN + payload_len;
    joint_tune_init_once();
    if (frame_len < s_min_frame_len) { frame_len = s_min_frame_len; }

    uint16_t ethertype = joint_ethertype_for(p_payload, p_dest_mac);

    memcpy(&p_tx_buf[0], p_dest_mac, 6U);
    memcpy(&p_tx_buf[6], joint_mac_for_port(port), 6U);
#if APP_FEATURE_JOINT_HW_FORWARD_BUILD
    p_tx_buf[12] = (uint8_t) (JOINT_VLAN_TPID >> 8);
    p_tx_buf[13] = (uint8_t) (JOINT_VLAN_TPID & 0xFFU);
    p_tx_buf[14] = (uint8_t) (JOINT_VLAN_TCI >> 8);
    p_tx_buf[15] = (uint8_t) (JOINT_VLAN_TCI & 0xFFU);
    p_tx_buf[16] = (uint8_t) (ethertype >> 8);
    p_tx_buf[17] = (uint8_t) (ethertype & 0xFFU);
#else
    p_tx_buf[12] = (uint8_t) (ethertype >> 8);
    p_tx_buf[13] = (uint8_t) (ethertype & 0xFFU);
#endif
    memset(&p_tx_buf[JOINT_FRAME_HEADER_LEN], 0, frame_len - JOINT_FRAME_HEADER_LEN);
    memcpy(&p_tx_buf[JOINT_FRAME_HEADER_LEN], p_payload, payload_len);

    return (FSP_SUCCESS == joint_write(port, p_tx_buf, frame_len, tx_class));
}

static bool joint_tx(uint16_t port, const uint8_t *p_dest_mac, const void *p_payload, uint32_t payload_len,
                     app_ether_class_t tx_class)
{
    uint8_t *p_tx_buf = s_tx_frame_buf[(uint8_t) tx_class - (uint8_t) APP_ETHER_CLASS_JOINT];

    return joint_tx_ex(port, p_dest_mac, p_payload, payload_len, tx_class, p_tx_buf, JOINT_MAX_PAYLOAD);
}

static void joint_fill_header(joint_header_t *p_header, uint8_t msg_type, uint8_t joint_id, uint8_t stream_id)
{
    p_header->version   = JOINT_PROTOCOL_VERSION;
    p_header->msg_type  = msg_type;
    p_header->joint_id  = joint_id;
    p_header->stream_id = stream_id;
}

/* Kept for the four call sites that predate the Q3 stream -- every one of them
 * is JOINT_STREAM_Q2, so writing it out at each call site would say nothing a
 * reader does not already know from "this is the original Joint protocol". */
static void joint_fill_header_q2(joint_header_t *p_header, uint8_t msg_type, uint8_t joint_id)
{
    joint_fill_header(p_header, msg_type, joint_id, JOINT_STREAM_Q2);
}

/**********************************************************************************************************************
 * RX parsing
 *********************************************************************************************************************/

/* Joint frames carry a VLAN 100 C-tag only when the hardware-forwarding build
 * is on; gPTP stays untagged either way. A frame forwarded across a bridge
 * arrives untagged because the ESWM egress mode is NO_VLAN (see tas.c), so
 * both shapes have to be accepted. */
static bool joint_decode_frame(const uint8_t *p_frame,
                               uint16_t       frame_len,
                               uint16_t      *p_payload_offset)
{
    uint16_t ethertype;

    if ((NULL == p_frame) || (frame_len < JOINT_ETH_HEADER_LEN)) { return false; }

    ethertype = (uint16_t) (((uint16_t) p_frame[12] << 8) | p_frame[13]);

    if (JOINT_VLAN_TPID == ethertype)
    {
        if (frame_len < JOINT_VLAN_HEADER_LEN) { return false; }

        uint16_t tci = (uint16_t) (((uint16_t) p_frame[14] << 8) | p_frame[15]);
        if (JOINT_VLAN_ID != (tci & 0x0FFFU)) { return false; }

        ethertype         = (uint16_t) (((uint16_t) p_frame[16] << 8) | p_frame[17]);
        *p_payload_offset = JOINT_VLAN_HEADER_LEN;
    }
    else
    {
        *p_payload_offset = JOINT_ETH_HEADER_LEN;
    }

    return ((JOINT_ETHERTYPE == ethertype) || (JOINT_ETHERTYPE_CT == ethertype));
}

/**********************************************************************************************************************
 * Controller
 *********************************************************************************************************************/

static int16_t joint_slot_of_uid(const uint8_t *p_uid)
{
    for (uint8_t i = 0U; i < JOINT_FEATURE_MAX_JOINTS; i++)
    {
        if (s_joints[i].in_use && (0 == memcmp(s_joints[i].uid, p_uid, JOINT_UID_LEN)))
        {
            return (int16_t) i;
        }
    }

    return -1;
}

static int16_t joint_alloc_slot(void)
{
    for (uint8_t i = 0U; i < JOINT_FEATURE_MAX_JOINTS; i++)
    {
        if (!s_joints[i].in_use) { return (int16_t) i; }
    }

    return -1;
}

/* Called from the RX callback. Deduplicates by UID and refreshes the MAC/port
 * of an entry already queued, so a responder re-announcing while it waits
 * costs nothing. */
static void joint_queue_announce(const joint_identity_t *p_identity, const uint8_t *p_src_mac, uint16_t port)
{
    taskENTER_CRITICAL();

    for (uint8_t i = 0U; i < s_announce_count; i++)
    {
        if (0 == memcmp(s_announce_queue[i].uid, p_identity->uid, JOINT_UID_LEN))
        {
            memcpy(s_announce_queue[i].mac, p_src_mac, 6U);
            s_announce_queue[i].port      = port;
            s_announce_queue[i].node_kind = p_identity->node_kind;
            s_announce_queue[i].hops      = p_identity->hops;
            taskEXIT_CRITICAL();
            return;
        }
    }

    if (s_announce_count < JOINT_FEATURE_MAX_JOINTS)
    {
        joint_announce_rec_t * p_rec = &s_announce_queue[s_announce_count];
        memcpy(p_rec->uid, p_identity->uid, JOINT_UID_LEN);
        memcpy(p_rec->mac, p_src_mac, 6U);
        p_rec->port      = port;
        p_rec->node_kind = p_identity->node_kind;
        p_rec->hops      = p_identity->hops;
        s_announce_count++;
    }

    taskEXIT_CRITICAL();

    if (NULL != s_joint_task_handle)
    {
        xTaskNotifyGive(s_joint_task_handle);
    }
}

static void joint_send_assign(uint8_t slot)
{
    joint_identity_t assign = {0};

    joint_fill_header_q2(&assign.header, JOINT_MSG_ASSIGN, slot);
    memcpy(assign.uid, s_joints[slot].uid, JOINT_UID_LEN);
    joint_seal(&assign, offsetof(joint_identity_t, crc));

    (void) joint_tx(s_joints[slot].port, s_joints[slot].mac, &assign, sizeof(assign), APP_ETHER_CLASS_JOINT);
}

/* Drain the announce queue into slots. When the discovery window closes the
 * queue is sorted by distance from the controller (hops, then UID), so a rig
 * that boots together always gets the same slot numbers, nearest board first;
 * afterwards each late arrival just takes the next free slot. Runs on
 * joint_task -- it transmits. */
static void joint_process_announces(bool sort_first)
{
    /* 2026-09-29: static in DTCM, not on joint_task's stack -- it grows with JOINT_FEATURE_MAX_JOINTS
     * (18 bytes per slot). Only joint_task calls this function. */
    static joint_announce_rec_t local[JOINT_FEATURE_MAX_JOINTS] BSP_PLACE_IN_SECTION(".stcm");
    uint8_t              count;

    taskENTER_CRITICAL();
    count = s_announce_count;
    memcpy(local, s_announce_queue, sizeof(local[0]) * count);
    s_announce_count = 0U;
    taskEXIT_CRITICAL();

    if (0U == count) { return; }

    if (sort_first)
    {
        /* Insertion sort, nearest board first (j0 = next to the controller), UID breaks a tie -- N is
         * JOINT_FEATURE_MAX_JOINTS at most. */
        for (uint8_t i = 1U; i < count; i++)
        {
            joint_announce_rec_t key = local[i];
            int16_t              j   = (int16_t) i - 1;

            while ((j >= 0) && ((local[j].hops > key.hops) ||
                                ((local[j].hops == key.hops) && (memcmp(local[j].uid, key.uid, JOINT_UID_LEN) > 0))))
            {
                local[j + 1] = local[j];
                j--;
            }
            local[j + 1] = key;
        }
    }

    for (uint8_t i = 0U; i < count; i++)
    {
        int16_t slot   = joint_slot_of_uid(local[i].uid);
        bool    is_new = (slot < 0);

        if (slot < 0)
        {
            slot = joint_alloc_slot();
            if (slot < 0)
            {
                SEGGER_RTT_printf(0, "[joint] no free slot, rig exceeds %u joints\r\n",
                                  JOINT_FEATURE_MAX_JOINTS);
                return;
            }
            s_joints[slot].in_use = true;
            memcpy(s_joints[slot].uid, local[i].uid, JOINT_UID_LEN);
        }

        memcpy(s_joints[slot].mac, local[i].mac, 6U);
        s_joints[slot].port      = local[i].port;
        s_joints[slot].node_kind = local[i].node_kind;
        s_joints[slot].hops      = local[i].hops;
        s_joints[slot].assigned  = false;

        joint_send_assign((uint8_t) slot);

        /* Only on a genuinely new slot. A responder that is never commanded keeps
         * re-announcing for ever -- its command-timeout never resets -- and
         * re-printing the same assignment each time was the noisiest line on the
         * console. The ASSIGN above is still re-sent, which is the part that
         * matters; this is log only. */
        if (!is_new)
        {
            continue;
        }

        SEGGER_RTT_printf(0, "[joint] slot %u (hop %u) <- uid %02X%02X%02X%02X%02X%02X%02X%02X p%u %s\r\n",
                          (unsigned) slot, (unsigned) s_joints[slot].hops,
                          s_joints[slot].uid[0], s_joints[slot].uid[1], s_joints[slot].uid[2],
                          s_joints[slot].uid[3], s_joints[slot].uid[4], s_joints[slot].uid[5],
                          s_joints[slot].uid[6], s_joints[slot].uid[7],
                          (unsigned) s_joints[slot].port,
                          (JOINT_NODE_END == s_joints[slot].node_kind) ? "end" : "transit");
    }
}

/* Setpoint used when nobody has called joint_feature_submit_command() for a
 * channel+slot yet, so that "enable joint" alone produces a working, self-
 * explanatory traffic stream -- same as every other feature in this project,
 * which needs no second command to start doing something. A real "joint
 * send" overrides it permanently for that channel+slot. The ramp is slow and
 * bounded on purpose: it is a link test, not a motion profile.
 *
 * Takes cmd_sent_count directly rather than a channel pointer: it has no
 * other use for the channel, and staying decoupled from joint_channel_t's
 * shape keeps this callable for any of Q2-Q7 identically. */
static void joint_default_command(uint32_t cmd_sent_count, joint_command_t *p_command)
{
    uint32_t n = cmd_sent_count + 1U;

    memset(p_command, 0, sizeof(*p_command));
    p_command->cycle_id        = n;
    p_command->target_position = 0.01F * (float) (n % 100U);   /* 0.00 .. 0.99 */
    p_command->target_velocity = 0.5F;
    p_command->target_torque   = 0.1F;
    p_command->enable          = 1U;
    p_command->watchdog        = (uint8_t) (n & 0xFFU);
}

/**********************************************************************************************************************
 * Channels Q2-Q7 -- controller side
 *
 * Every function here takes queue_index (0 == Q2 .. JOINT_QUEUE_COUNT-1 ==
 * Q7) and a slot, and acts on s_channel[queue_index][slot] / that
 * channel-and-target pair alone. slot is never chosen in here --
 * joint_controller_cycle()'s per-slot loop passes whichever slot it is
 * currently commanding, so every channel reaches every slot the rig
 * actually uses.
 *********************************************************************************************************************/

/* A time in us for the controller screen, right aligned in 5 characters ("-" = no measurement yet). */
static void joint_fmt_us(char * p_out, size_t len, uint32_t value)
{
    if (0U == value) { (void) snprintf(p_out, len, "%5s", "-"); }
    else             { (void) snprintf(p_out, len, "%5lu", (unsigned long) value); }
}

/* One command frame for one channel, one discovered slot. */
static bool joint_channel_send_cmd(uint8_t queue_index, uint8_t slot)
{
    joint_state_t const *jt = &s_joints[slot];
    joint_channel_t      *ch = &s_channel[queue_index][slot];
    joint_command_t       payload;

    taskENTER_CRITICAL();
    if (ch->command_valid)
    {
        payload = ch->command;
    }
    else
    {
        joint_default_command(ch->stats.cmd_sent_count, &payload);
    }
    taskEXIT_CRITICAL();

    /* Header is owned here: a caller never computes it, and a held command
     * stays valid for retransmission every cycle. */
    joint_fill_header(&payload.header, JOINT_MSG_COMMAND, slot, JOINT_QUEUE_STREAM_ID(queue_index));

    /* WINDOW, not PIN. Being anywhere inside TAS_RT_WINDOW_* is the only
     * requirement for any of Q2-Q7 -- see the JOINT_TX_* block for the full
     * reasoning, including the measured feedback_miss_count that PIN
     * produced once more than one channel shared this window. Copying the
     * command out from under the critical section and the header are still
     * done BEFORE waiting; only tx_instant_ns and the CRC that covers it move
     * to right after, see below. */
    joint_tx_align(JOINT_TX_AIM_END_NS);

    /* modify 2026-09-27: tx_instant_ns and the seal that covers it moved to
     * here, after the align wait -- the wire-carried timestamp is supposed to
     * be the instant this frame reaches the hardware, and reading the clock
     * before waiting would have stamped the AIM point, not the send. Costs
     * one CRC16 pass (a few hundred nanoseconds) between align completing and
     * the actual descriptor write, negligible next to what PIN-vs-WINDOW was
     * about (milliseconds), so it does not reopen that question. */
    uint64_t enqueue_time_ns = joint_get_gptp_time_ns();
    payload.tx_instant_ns    = (uint32_t) (enqueue_time_ns % JOINT_ONE_SECOND_NS);

    /* One instant for the whole chain: the first TAS cycle boundary at least JOINT_APPLY_MIN_LEAD_NS from now.
     * Every send inside the RT window (400-850 us) therefore gets the start of the next cycle. */
    payload.apply_at_ns = 0U;
    if ((NULL != s_rt) && (slot < JOINT_FEATURE_MAX_JOINTS))
    {
        uint32_t phase = (uint32_t) (enqueue_time_ns % JOINT_TAS_CYCLE_NS);

        s_rt->tx_phase_n[slot]++;
        s_rt->tx_phase_sum_us[slot] += phase / 1000U;
        if (phase > s_rt->tx_phase_max_ns[slot]) { s_rt->tx_phase_max_ns[slot] = phase; }
        if ((phase + JOINT_APPLY_MIN_LEAD_NS) >= JOINT_TAS_CYCLE_NS) { s_rt->tx_phase_over[slot]++; }
    }
    if ((NULL != s_rt) && s_rt->apply_on)
    {
        uint64_t boundary = ((enqueue_time_ns + JOINT_APPLY_MIN_LEAD_NS) / JOINT_TAS_CYCLE_NS + 1ULL) * JOINT_TAS_CYCLE_NS;

        payload.apply_at_ns = (uint32_t) (boundary % JOINT_ONE_SECOND_NS);
        if (0U == payload.apply_at_ns) { payload.apply_at_ns = 1U; }
    }
    joint_seal(&payload, offsetof(joint_command_t, crc));

    /* Recorded BEFORE the frame goes out: the nearest board answers within ~70 us, and a reply that is handled before
     * these fields are stored is compared with the previous cycle's id and counted as a stale, i.e. lost, answer
     * although it arrived on time. */
    uint32_t prev_cycle_id = ch->last_cycle_id;
    uint64_t prev_enqueue  = ch->last_cmd_enqueue_ns;

    taskENTER_CRITICAL();
    ch->prev_enqueue_phase_ns       = ch->stats.last_enqueue_phase_ns;
    ch->last_cycle_id               = payload.cycle_id;
    ch->last_cmd_enqueue_ns         = enqueue_time_ns;
    ch->stats.last_enqueue_phase_ns = (uint32_t) (enqueue_time_ns % JOINT_TAS_CYCLE_NS);
    taskEXIT_CRITICAL();

    bool sent = joint_tx(jt->port, jt->mac, &payload, sizeof(payload), JOINT_QUEUE_CLASS(queue_index));

    if (!sent)
    {
        taskENTER_CRITICAL();
        ch->last_cycle_id       = prev_cycle_id;
        ch->last_cmd_enqueue_ns = prev_enqueue;
        taskEXIT_CRITICAL();

        return false;
    }

    return true;
}

/* ---- Batched COMMAND (JOINT_MSG_COMMAND_BATCH) ----------------------------------------------------------------------
 * One broadcast frame for every slot of one channel, instead of one unicast frame per slot. Measured: each frame costs
 * the controller about 60 us of TX work (R_RMAC_Write and the queue restart), so N joints push the last command of a
 * cycle N x 60 us late; one frame costs the same whatever N is. Responders take their own entry (see the
 * JOINT_MSG_COMMAND_BATCH case in joint_data_frame_handler()) and answer with the usual unicast FEEDBACK, so the
 * controller's feedback bookkeeping is unchanged.
 *
 * The frame is built in the rows of s_tx_frame_buf that belong to Q4..Q6 (three contiguous rows), so no new .bss is
 * added (this project is sensitive to the .bss layout). It is therefore only used while those channels are off.
 * More slots than fit, or slots on different ports, fall back to one frame per slot. */
#define JOINT_BATCH_ROWS      (3U)
#define JOINT_BATCH_FIRST_ROW (2U)      /* Q4 */
#define JOINT_BATCH_BUF_BYTES (JOINT_BATCH_ROWS * (JOINT_MAX_PAYLOAD + JOINT_VLAN_HEADER_LEN))
#define JOINT_BATCH_MAX       ((JOINT_BATCH_BUF_BYTES - JOINT_FRAME_HEADER_LEN - sizeof(joint_header_t)) / sizeof(joint_command_t))

static bool s_batch_off BSP_PLACE_IN_SECTION(".stcm");      /* zero at boot = batching on */

void joint_feature_set_batch(bool on) { s_batch_off = !on; }
bool joint_feature_get_batch(void)    { return !s_batch_off; }

static bool joint_batch_possible(uint8_t queue_index, const uint8_t * p_slots, uint8_t n)
{
    if (s_batch_off || (0U == n) || (n > JOINT_BATCH_MAX)) { return false; }
    for (uint8_t q = JOINT_BATCH_FIRST_ROW; q < (JOINT_BATCH_FIRST_ROW + JOINT_BATCH_ROWS); q++)
    {
        if (s_channel_enabled[q] || (q == queue_index)) { return false; }
    }
    for (uint8_t i = 1U; i < n; i++)
    {
        if (s_joints[p_slots[i]].port != s_joints[p_slots[0]].port) { return false; }
    }
    return true;
}

static bool joint_send_batch(uint8_t queue_index, const uint8_t * p_slots, uint8_t n)
{
    /* Static, in DTCM: only joint_task calls this, and the joint task stack is small. */
    static joint_command_t pl[JOINT_BATCH_MAX] BSP_PLACE_IN_SECTION(".stcm");
    static uint32_t        prev_cycle[JOINT_BATCH_MAX] BSP_PLACE_IN_SECTION(".stcm");
    static uint64_t        prev_enq[JOINT_BATCH_MAX] BSP_PLACE_IN_SECTION(".stcm");
    static uint8_t         pay[sizeof(joint_header_t) + (JOINT_BATCH_MAX * sizeof(joint_command_t))] BSP_PLACE_IN_SECTION(".stcm");

    for (uint8_t i = 0U; i < n; i++)
    {
        joint_channel_t * ch = &s_channel[queue_index][p_slots[i]];

        taskENTER_CRITICAL();
        if (ch->command_valid) { pl[i] = ch->command; }
        else                   { joint_default_command(ch->stats.cmd_sent_count, &pl[i]); }
        taskEXIT_CRITICAL();
        joint_fill_header(&pl[i].header, JOINT_MSG_COMMAND, p_slots[i], JOINT_QUEUE_STREAM_ID(queue_index));
    }

    joint_tx_align(JOINT_TX_AIM_END_NS);

    uint64_t enqueue_time_ns = joint_get_gptp_time_ns();
    uint32_t apply_at        = 0U;
    uint32_t phase           = (uint32_t) (enqueue_time_ns % JOINT_TAS_CYCLE_NS);

    if ((NULL != s_rt) && s_rt->apply_on)
    {
        uint64_t boundary = ((enqueue_time_ns + JOINT_APPLY_MIN_LEAD_NS) / JOINT_TAS_CYCLE_NS + 1ULL) * JOINT_TAS_CYCLE_NS;

        apply_at = (uint32_t) (boundary % JOINT_ONE_SECOND_NS);
        if (0U == apply_at) { apply_at = 1U; }
    }
    for (uint8_t i = 0U; i < n; i++)
    {
        uint8_t slot = p_slots[i];

        pl[i].tx_instant_ns = (uint32_t) (enqueue_time_ns % JOINT_ONE_SECOND_NS);
        pl[i].apply_at_ns   = apply_at;
        joint_seal(&pl[i], offsetof(joint_command_t, crc));
        if ((NULL != s_rt) && (slot < JOINT_FEATURE_MAX_JOINTS))
        {
            s_rt->tx_phase_n[slot]++;
            s_rt->tx_phase_sum_us[slot] += phase / 1000U;
            if (phase > s_rt->tx_phase_max_ns[slot]) { s_rt->tx_phase_max_ns[slot] = phase; }
            if ((phase + JOINT_APPLY_MIN_LEAD_NS) >= JOINT_TAS_CYCLE_NS) { s_rt->tx_phase_over[slot]++; }
        }
    }

    /* Recorded BEFORE the frame goes out, as in joint_channel_send_cmd(). */
    taskENTER_CRITICAL();
    for (uint8_t i = 0U; i < n; i++)
    {
        joint_channel_t * ch = &s_channel[queue_index][p_slots[i]];

        prev_cycle[i] = ch->last_cycle_id;
        prev_enq[i]   = ch->last_cmd_enqueue_ns;
        ch->prev_enqueue_phase_ns       = ch->stats.last_enqueue_phase_ns;
        ch->last_cycle_id               = pl[i].cycle_id;
        ch->last_cmd_enqueue_ns         = enqueue_time_ns;
        ch->stats.last_enqueue_phase_ns = phase;
    }
    taskEXIT_CRITICAL();

    joint_header_t hdr;

    joint_fill_header(&hdr, JOINT_MSG_COMMAND_BATCH, n, JOINT_QUEUE_STREAM_ID(queue_index));
    memcpy(pay, &hdr, sizeof(hdr));
    memcpy(&pay[sizeof(hdr)], pl, (size_t) n * sizeof(joint_command_t));

    uint8_t * p_buf = &s_tx_frame_buf[JOINT_BATCH_FIRST_ROW][0];
    /* Unicast to the far end board, not broadcast: a broadcast frame reached the first responder only ~190 times a
     * second (19% of the cycles), a unicast one is delivered like every other COMMAND, and every board on the way
     * still gets a copy to take its own entry from (the same path a COMMAND for a downstream joint takes). */
    const uint8_t * p_dest = s_joints[p_slots[0]].mac;

    for (uint8_t i = 0U; i < n; i++)
    {
        if (JOINT_NODE_END == s_joints[p_slots[i]].node_kind) { p_dest = s_joints[p_slots[i]].mac; }
    }

    bool      sent  = joint_tx_ex(s_joints[p_slots[0]].port, p_dest, pay,
                                  (uint32_t) (sizeof(hdr) + ((size_t) n * sizeof(joint_command_t))),
                                  JOINT_QUEUE_CLASS(queue_index), p_buf,
                                  JOINT_BATCH_BUF_BYTES - JOINT_FRAME_HEADER_LEN);

    if (!sent)
    {
        taskENTER_CRITICAL();
        for (uint8_t i = 0U; i < n; i++)
        {
            joint_channel_t * ch = &s_channel[queue_index][p_slots[i]];

            ch->last_cycle_id       = prev_cycle[i];
            ch->last_cmd_enqueue_ns = prev_enq[i];
        }
        taskEXIT_CRITICAL();
    }
    return sent;
}

/* Called once per controller cycle, per channel, per slot -- see
 * joint_controller_cycle()'s per-slot loop for where slot comes from. Tracks
 * the previous cycle's miss the same way for every channel: evaluated BEFORE
 * this cycle's command goes out, since a miss is safety-relevant. */
static void joint_channel_tick_pre(uint8_t queue_index, uint8_t slot)
{
    joint_channel_t *ch = &s_channel[queue_index][slot];

    /* The miss is NOT counted here any more. Whether the FEEDBACK of the previous COMMAND is "not there yet" because it
     * was late on the network or because the CPU has not handled it yet can only be told from its hardware arrival stamp,
     * which is known when the FEEDBACK is handled (joint_channel_handle_feedback()). Here it is booked; it is settled
     * there, or counted as lost one cycle later when nothing for it came. */
    taskENTER_CRITICAL();
    if (ch->pend)
    {
        ch->pend = false;
        ch->stats.feedback_miss_count++;        /* a whole cycle later and still nothing for it: lost */
    }
    if (ch->awaiting_feedback)
    {
        ch->pend     = true;
        ch->pend_cyc = ch->last_cycle_id;
    }
    taskEXIT_CRITICAL();
}

static void joint_channel_tick_post(uint8_t queue_index, uint8_t slot, bool sent)
{
    joint_channel_t *ch = &s_channel[queue_index][slot];

    if (sent)
    {
        ch->awaiting_feedback = true;
        ch->stats.cmd_sent_count++;
    }

    if ((NULL != s_rt) && (slot < JOINT_FEATURE_MAX_JOINTS) && (!s_rt->warm[queue_index][slot]))
    {
        uint32_t now = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ) | 1U;

        if (0U == s_rt->live_ms[queue_index][slot])
        {
            if (ch->stats.feedback_count > 0U) { s_rt->live_ms[queue_index][slot] = now; }
        }
        else if ((now - s_rt->live_ms[queue_index][slot]) >= JOINT_STATS_WARMUP_MS)
        {
            taskENTER_CRITICAL();
            s_rt->warm_base_sent[queue_index][slot] = ch->stats.cmd_sent_count;
            memset(&ch->stats, 0, sizeof(ch->stats));
            ch->ow_last_us = 0U;
            ch->ow_max_us  = 0U;
            ch->pend = false;   ch->n_late_cpu = 0U;   ch->n_late_net = 0U;
            ch->stats.cmd_sent_count = s_rt->warm_base_sent[queue_index][slot];     /* keeps driving the setpoint */
            ch->err_seen = 0U;
            ch->dbg_stale_early = 0U;
            ch->dbg_stale_late  = 0U;
            taskEXIT_CRITICAL();
            s_rt->warm[queue_index][slot] = true;
        }
    }
}

static void joint_channel_tick(uint8_t queue_index, uint8_t slot)
{
    joint_channel_tick_pre(queue_index, slot);
    joint_channel_tick_post(queue_index, slot, joint_channel_send_cmd(queue_index, slot));
}

/* Controller side of the RX callback.
 *
 * rx_synced_ns is the frame's HARDWARE reception instant, sub-second nanoseconds
 * on the synchronized gPTP timer, handed down by app_ether.c (see
 * app_ether_frame_handler_t). It replaces the joint_get_gptp_time_ns() call that
 * used to sit here, and that is the whole point: a clock read inside this
 * function timestamps the moment the RX TASK WAS SCHEDULED, so every sample
 * carried the scheduling delay of whatever the pump had already dispatched ahead
 * of this frame. Against a latency measured in microseconds that term dominated,
 * and it was indistinguishable from real transport delay.
 *
 * The comparison is sound because both ends are on the SAME clock:
 * joint_channel_send_cmd() reads read_time_value(0), which is the synchronized
 * clock (timer 1), and that is the domain app_ether.c converts the RMAC's
 * timer-0 stamp into. Nothing here compares a local instant with a remote
 * one -- both come from this board, so this number is valid whether or not
 * the peer is synchronized.
 *
 * Only the sub-second part is available, so the subtraction is modulo 1e9. Every
 * interval measured here is microseconds; anything that overflowed a second would
 * be a lost command, which the stale/miss counters already report.
 *
 * An untimed frame (rx_synced_ns == 0) contributes NO latency sample rather than a
 * fabricated one. It is not silently lost: app_ether.c counts untimed frames per
 * class and per port, and "slot" prints them.
 *
 * slot comes from the frame itself (header.joint_id), not from queue_index --
 * a channel can be in flight to more than one slot, so cycle_id alone is not
 * enough to find the right s_channel entry the way it would be with a single
 * fixed target. */
static void joint_channel_handle_feedback(uint8_t queue_index, const joint_feedback_t *p_feedback,
                                          const uint8_t *p_src_mac, uint32_t rx_synced_ns)
{
    uint8_t slot = p_feedback->header.joint_id;

    if (slot >= JOINT_FEATURE_MAX_JOINTS) { return; }
    if (!s_joints[slot].in_use)           { return; }

    /* The slot number alone is not proof of identity -- check it came from the
     * board that owns the slot. */
    if (0 != memcmp(p_src_mac, s_joints[slot].mac, 6U)) { return; }

    joint_channel_t *ch = &s_channel[queue_index][slot];

    if (!joint_crc_valid(p_feedback, offsetof(joint_feedback_t, crc)))
    {
        ch->stats.feedback_crc_error_count++;
        return;
    }
    if (p_feedback->cycle_id != ch->last_cycle_id)
    {
        /* Which side held it: compare the hardware arrival stamp with the instant the NEWEST command was queued. Arrived
         * before it = the FEEDBACK was in time on the network, the CPU handled it late. */
        bool older   = (0 >= (int32_t) (p_feedback->cycle_id - ch->last_cycle_id));
        bool cpu     = false;
        bool pending = false;

        if (older && (0U != rx_synced_ns) && (0U != ch->last_cmd_enqueue_ns))
        {
            uint32_t new_sub = (uint32_t) (ch->last_cmd_enqueue_ns % JOINT_ONE_SECOND_NS);
            uint32_t before  = (new_sub >= rx_synced_ns) ? (new_sub - rx_synced_ns)
                                                         : (uint32_t) (JOINT_ONE_SECOND_NS - rx_synced_ns + new_sub);

            cpu = (before < (JOINT_ONE_SECOND_NS / 2U));
        }
        taskENTER_CRITICAL();
        if (older && ch->pend && (p_feedback->cycle_id == ch->pend_cyc))
        {
            ch->pend = false;
            pending  = true;
        }
        taskEXIT_CRITICAL();

        if (pending && cpu)
        {
            ch->n_late_cpu++;                       /* reached the hardware in time: not lost, not an error */
        }
        else
        {
            ch->stats.feedback_stale_count++;
            if (pending)
            {
                ch->stats.feedback_miss_count++;    /* really after the next COMMAND: the miss booked at the cycle start */
                ch->n_late_net++;
            }
        }
        /* cycle_id grows by one per command: NEWER than the recorded one = the reply to a frame already on the wire, OLDER = a reply that really came late. */
        if (0 < (int32_t) (p_feedback->cycle_id - ch->last_cycle_id)) { ch->dbg_stale_early++; } else { ch->dbg_stale_late++; }
        /* Not while the statistics are still settling after a start or a new election (the same period that "frames lost"
         * and "errors" ignore, see joint_channel_tick_post()): a late reply then is part of the start, not a fault. */
        if ((0 >= (int32_t) (p_feedback->cycle_id - ch->last_cycle_id)) &&
            ((0U != JOINT_LATE_LOG_IN_SETTLING) || (NULL == s_rt) || s_rt->warm[queue_index][slot]))
        {
            joint_late_rec_t * r = &s_late_log[s_late_log_n % JOINT_LATE_LOG_N];
            uint32_t now_ph = (uint32_t) ((joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS) % JOINT_TAS_CYCLE_NS) / 1000U;

            r->tick_ms          = (uint32_t) xTaskGetTickCount();
            r->rx_ph_us         = (uint16_t) ((rx_synced_ns % JOINT_TAS_CYCLE_NS) / 1000U);
            r->sent_ph_us       = (uint16_t) (ch->stats.last_enqueue_phase_ns / 1000U);
            r->prev_sent_ph_us  = (uint16_t) (ch->prev_enqueue_phase_ns / 1000U);
            r->handled_ph_us    = (uint16_t) now_ph;
            r->entry_ph_us      = s_ctl_entry_ph_us;
            r->prev_entry_ph_us = s_ctl_prev_entry_ph_us;
            r->prev_exit_ph_us  = s_ctl_prev_exit_ph_us;
            r->slot             = slot;
            r->cycles_late      = (uint8_t) (ch->last_cycle_id - p_feedback->cycle_id);
            r->cpu              = (pending && cpu) ? 1U : 0U;
            s_late_log_n++;
        }
#if JOINT_MISS_DEBUG
        {
            /* cycle_id grows by one per command. NEWER than last_cycle_id means the reply to a command
             * that joint_channel_send_cmd() had already put on the wire but not yet recorded (it stores
             * last_cycle_id AFTER joint_tx()); OLDER means the reply really arrived late. */
            bool     early    = (0 < (int32_t) (p_feedback->cycle_id - ch->last_cycle_id));
            uint32_t sent_sub = (uint32_t) (ch->last_cmd_enqueue_ns % JOINT_ONE_SECOND_NS);
            uint32_t since_ns = (rx_synced_ns >= sent_sub) ? (rx_synced_ns - sent_sub)
                                                           : (uint32_t) (JOINT_ONE_SECOND_NS - sent_sub + rx_synced_ns);
            uint32_t now_sub  = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
            uint32_t age_ns   = (now_sub >= rx_synced_ns) ? (now_sub - rx_synced_ns)
                                                          : (uint32_t) (JOINT_ONE_SECOND_NS - rx_synced_ns + now_sub);
            uint32_t n;

            n = ch->dbg_stale_early + ch->dbg_stale_late;
            if ((n <= 40U) || (0U == (n % 10U)))
            {
                /* age = how long ago the HARDWARE stamped this frame when the handler finally saw it.
                 * ~0   : the frame truly arrived late (network / sender).
                 * ~90+ ms: the frame arrived on time and sat unread in the RX path (software). */
                SEGGER_RTT_printf(0, "[miss-dbg] q%u j%u STALE %s fb_cyc=%lu last_cyc=%lu rx_ph=%luus since_last_send=%luus age=%luus (early=%lu late=%lu)\r\n",
                                  (unsigned) JOINT_QUEUE_STREAM_ID(queue_index), (unsigned) slot,
                                  early ? "EARLY" : "LATE ", (unsigned long) p_feedback->cycle_id,
                                  (unsigned long) ch->last_cycle_id, (unsigned long) ((rx_synced_ns % JOINT_TAS_CYCLE_NS) / 1000U),
                                  (unsigned long) (since_ns / 1000U), (unsigned long) (age_ns / 1000U),
                                  (unsigned long) ch->dbg_stale_early, (unsigned long) ch->dbg_stale_late);
            }
        }
#endif
        return;
    }

    taskENTER_CRITICAL();
    if (ch->pend && (ch->pend_cyc == p_feedback->cycle_id))
    {
        /* Booked at the cycle start, answered before this cycle's COMMAND was recorded. By its hardware stamp: before the
         * controller task started this cycle = CPU-late, otherwise a real late arrival. */
        ch->pend = false;
        if ((0U != rx_synced_ns) && ((rx_synced_ns % JOINT_TAS_CYCLE_NS) < ((uint32_t) s_ctl_entry_ph_us * 1000U)))
        {
            ch->n_late_cpu++;
        }
        else
        {
            ch->stats.feedback_miss_count++;
            ch->n_late_net++;
        }
    }
    ch->feedback       = *p_feedback;
    ch->feedback_valid = true;
    if (p_feedback->one_way_us < 0xFFFEU)
    {
        ch->ow_last_us = (0U != p_feedback->one_way_us) ? p_feedback->one_way_us : 1U;
        if (ch->ow_last_us > ch->ow_max_us) { ch->ow_max_us = ch->ow_last_us; }
    }
    ch->rx_seq         = ++s_rx_seq;    /* arrival order, see s_rx_seq's declaration */
    s_joints[slot].assigned = true;     /* it answered on its slot -- ASSIGN took, on any channel */
    if ((0U != ch->last_cmd_enqueue_ns) && (0U != rx_synced_ns))
    {
        /* Modulo 1e9: rx_synced_ns is sub-second, the enqueue instant is not, so
         * reduce both and let the unsigned wrap carry a second boundary. */
        uint32_t tx_sub_ns  = (uint32_t) (ch->last_cmd_enqueue_ns % JOINT_ONE_SECOND_NS);
        uint32_t elapsed_ns = (rx_synced_ns >= tx_sub_ns)
                            ? (rx_synced_ns - tx_sub_ns)
                            : (uint32_t) (JOINT_ONE_SECOND_NS - tx_sub_ns + rx_synced_ns);
        uint32_t latency_us = elapsed_ns / 1000U;

        ch->rx_phase_ns = rx_synced_ns % JOINT_TAS_CYCLE_NS;
        ch->rx_abs_ns   = rx_synced_ns;

        ch->stats.last_cmd_to_feedback_latency_us = latency_us;
        if ((0U == ch->stats.feedback_count) || (latency_us < ch->stats.min_cmd_to_feedback_latency_us))
        {
            ch->stats.min_cmd_to_feedback_latency_us = latency_us;
        }
        if (latency_us > ch->stats.max_cmd_to_feedback_latency_us)
        {
            ch->stats.max_cmd_to_feedback_latency_us = latency_us;
        }
        if (latency_us > JOINT_RT_DEADLINE_US)
        {
            ch->stats.feedback_deadline_miss_count++;
        }
    }
    ch->stats.feedback_count++;
    taskEXIT_CRITICAL();

    ch->awaiting_feedback = false;
}

/* Where one phase falls relative to the TAS window this feature transmits into.
 * Taken from tas.h, so the verdict and the gate schedule cannot drift apart.
 *
 * With phase-aligned transmit on, a COMMAND must read TX_OK. Anything else on the
 * transmit instant means the alignment is off or gave up, and the interval beside
 * it then contains a gate wait: EARLY, the gate has not opened yet and the frame
 * waits for the edge; LATE, the gate has shut and it waits for the next cycle. */
static const char * joint_window_verdict(uint32_t phase_ns)
{
    if (phase_ns < TAS_RT_WINDOW_START_NS) { return "EARLY"; }
    if (phase_ns < TAS_RT_WINDOW_END_NS)   { return "TX_OK"; }

    return "LATE";
}

/* modify 2026-09-27: one loop over all six channels, Q2 included -- no
 * channel is special-cased over another (see the file header). Boxed like
 * every other periodic status block (LOG_BANNER/LOG_BANNER_END, log_format.h);
 * the banner is its OWN SEGGER_RTT_printf() call, never fused onto a data
 * line, since the format buffer is a fixed 64 bytes and LOG_BANNER's ~46
 * literal characters plus one of these lines' own ~55+ would overflow it
 * silently. Every line below keeps that rule -- one call each.
 *
 * Only the END node's lines print, not every discovered slot's: a transit
 * node forwards every RT frame that passes through it whether or not the
 * controller ever addresses it directly, so its own miss/dt numbers say
 * nothing this feature's window claim needs, and printing one block per
 * discovered node meant this section's length scaled with chain length --
 * the "log nhieu lam" (log gets huge) complaint once a rig grows past a
 * couple of boards. Counting and slot bookkeeping are unchanged for every
 * slot; only the print is restricted. */
static void joint_print_controller_stats(void)
{
    bool any = false;

    SEGGER_RTT_printf(0, LOG_BANNER "[joint] RT frames\r\n");

    for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
    {
        if (!s_joints[j].in_use)                    { continue; }

        /* Only the END node's timing lines print (see above), but an error on ANY slot is reported: a
         * transit board that misses its 1 ms deadline must not stay silent because it is not the last one. */
        bool is_end = (JOINT_NODE_END == s_joints[j].node_kind);
        if (is_end) { any = true; }

        /* One block per node: every channel's lines for slot j print
         * together, in queue order, instead of Q2's nodes and Q3-Q7's
         * grouped as separate sections. */
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            joint_channel_t *ch = &s_channel[q][j];
            joint_stats_t    st;

            taskENTER_CRITICAL();
            st = ch->stats;
            taskEXIT_CRITICAL();

            /* Four things and nothing else: when the command was handed to the
             * hardware, when the feedback physically arrived, the interval between
             * them, and whether the transmit instant falls in the TAS window this
             * feature transmits into.
             *
             * Both instants are phases within one TAS cycle, on the synchronized
             * clock the gate list runs on, so they can be read straight against
             * the schedule. tx comes from joint_channel_send_cmd(), rx is the
             * RMAC's hardware timestamp.
             *
             * The window verdict is on the TRANSMIT instant only. It is the one
             * this board controls and the one the gate acts on, so TX_OK there is
             * the claim being made: this board handed the frame over inside its
             * slot.
             *
             * There is deliberately no verdict on the receive instant. Nothing
             * gates reception, so where an arrival falls in the cycle is a
             * property of the PEER's schedule, not of anything here -- judging it
             * against this board's window would be reading someone else's
             * transmit decision through a local label. The peer's own [joint]
             * line on the bridge or the slave says what that board did, measured
             * where it happened. The arrival time is still printed, because it is
             * what the interval is measured to.
             *
             * The transmit verdict is three-way, not in/out, because "before the
             * window" and "after the window" have opposite meanings:
             *
             *   EARLY  phase < window start -- the gate has not opened; the frame
             *          waits for the edge. With alignment on this should not
             *          happen.
             *   TX_OK  inside the window -- the gate is open. This is the
             *          expected one.
             *   LATE   past the window -- the gate has shut, so the frame waits
             *          for the next cycle. A full millisecond of latency starts
             *          here.
             *
             * The frame counters are not on the line. They are only appended when
             * one of them has actually moved since the last print, so a healthy
             * run stays quiet and a sick one still says so -- silence here means
             * miss, crc and stale are all unchanged, not that nobody looked. */
            uint32_t tx_phase = st.last_enqueue_phase_ns;
            uint32_t rx_phase = ch->rx_phase_ns;
            uint32_t err_now  = st.feedback_miss_count + st.feedback_crc_error_count +
                                st.feedback_stale_count + st.feedback_deadline_miss_count;

            /* No feedback yet means there is no rx instant and no interval, so
             * there is nothing to print rather than a line of zeroes. A channel
             * that never answers is not hidden by this: its miss count climbs,
             * which the block below reports. */
            if (is_end && (0U != st.feedback_count))
            {
                SEGGER_RTT_printf(0, "q=%u j%u tx=%lu.%03luus  rx=%lu.%03luus  dt=%luus  %s\r\n",
                                  (unsigned) JOINT_QUEUE_STREAM_ID(q), j,
                                  (unsigned long) (tx_phase / 1000U), (unsigned long) (tx_phase % 1000U),
                                  (unsigned long) (rx_phase / 1000U), (unsigned long) (rx_phase % 1000U),
                                  (unsigned long) st.last_cmd_to_feedback_latency_us,
                                  joint_window_verdict(tx_phase));

                /* The 1 ms contract, separate call (the RTT format buffer is small): worst round trip seen
                 * since "enable joint" and how many transactions went over JOINT_RT_DEADLINE_US. */
                SEGGER_RTT_printf(0, "q=%u j%u dt min/max=%lu/%luus  late(>%uus)=%lu  fb=%lu\r\n",
                                  (unsigned) JOINT_QUEUE_STREAM_ID(q), j,
                                  (unsigned long) st.min_cmd_to_feedback_latency_us,
                                  (unsigned long) st.max_cmd_to_feedback_latency_us,
                                  (unsigned) JOINT_RT_DEADLINE_US,
                                  (unsigned long) st.feedback_deadline_miss_count,
                                  (unsigned long) st.feedback_count);

                /* seq/rxabs (arrival order and unmodded RX instant, for verifying
                 * frame preemption) moved to their own boxed block, see
                 * joint_print_frame_preemption() below -- this block is organized
                 * by queue, that one by arrival rank, and printing both sort
                 * orders on this same line was redundant with it. */
            }

            if (err_now != ch->err_seen)
            {
                ch->err_seen = err_now;
                SEGGER_RTT_printf(0, "q=%u j%u !! miss=%lu crc=%lu stale=%lu late=%lu (tx=%lu fb=%lu)\r\n",
                                  (unsigned) JOINT_QUEUE_STREAM_ID(q), j,
                                  (unsigned long) st.feedback_miss_count,
                                  (unsigned long) st.feedback_crc_error_count,
                                  (unsigned long) st.feedback_stale_count,
                                  (unsigned long) st.feedback_deadline_miss_count,
                                  (unsigned long) st.cmd_sent_count,
                                  (unsigned long) st.feedback_count);
            }
        }
    }

    if (!any)
    {
        SEGGER_RTT_printf(0, "controller: no end node discovered yet\r\n");
    }

    if (NULL != s_rt)
    {
        SEGGER_RTT_printf(0, "pace %s (GPT0 -> %lu us into the cycle) fires=%lu timeouts=%lu  apply %s\r\n",
                          (s_rt->pace_on && s_rt->timer_open) ? "on" : "off",
                          (unsigned long) (JOINT_PACE_PHASE_NS / 1000U),
                          (unsigned long) s_rt->pace_fire_count, (unsigned long) s_rt->pace_timeout_count,
                          s_rt->apply_on ? "on" : "off");
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/* modify 2026-09-27: ranks Q2-Q7's last FEEDBACK per slot by ARRIVAL order (rx_seq), not queue
 * index or send order -- joint_print_controller_stats() above is organized by queue, so a
 * frame-preemption effect (a higher-priority queue's frame overtaking a lower one still on the
 * wire) would be buried in six lines sorted the wrong way to see it. Own boxed block: fusing this
 * into the RT-frames block would print the same six numbers twice under two different sort
 * orders on one line, which reads as noise, not signal.
 *
 * rxabs, not rx (the TAS-cycle phase already on the RT-frames line): two frames several TAS
 * cycles apart can share a phase, so phase alone cannot rank them -- see rx_abs_ns's
 * declaration. seq already gives the rank directly; rxabs is printed alongside it so the GAP
 * between ranks is readable in real microseconds too, not just their order. */
typedef struct
{
    uint8_t  q;
    uint32_t seq;
    uint32_t abs_ns;
} joint_fp_entry_t;

static void joint_print_frame_preemption(void)
{
    bool any = false;

    SEGGER_RTT_printf(0, LOG_BANNER "[joint] Frame preemption\r\n");

    for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
    {
        joint_fp_entry_t entries[JOINT_QUEUE_COUNT];
        uint8_t          count = 0U;

        if (!s_joints[j].in_use)                    { continue; }
        if (JOINT_NODE_END != s_joints[j].node_kind) { continue; }

        taskENTER_CRITICAL();
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            joint_channel_t *ch = &s_channel[q][j];

            if (0U == ch->rx_seq) { continue; }    /* never answered yet -- nothing to rank */

            entries[count].q      = q;
            entries[count].seq    = ch->rx_seq;
            entries[count].abs_ns = ch->rx_abs_ns;
            count++;
        }
        taskEXIT_CRITICAL();

        if (0U == count) { continue; }
        any = true;

        /* Insertion sort by seq ascending -- N is JOINT_QUEUE_COUNT (6) at most, so rank [1] is
         * whichever channel's last feedback arrived earliest. */
        for (uint8_t i = 1U; i < count; i++)
        {
            joint_fp_entry_t key = entries[i];
            int16_t          k   = (int16_t) i - 1;

            while ((k >= 0) && (entries[k].seq > key.seq))
            {
                entries[k + 1] = entries[k];
                k--;
            }
            entries[k + 1] = key;
        }

        for (uint8_t rank = 0U; rank < count; rank++)
        {
            /* Rank leads the line instead of "[joint]" -- this block's own banner
             * already says what it is, so repeating that tag six times added
             * nothing; the arrival order is the one thing worth seeing first
             * when scanning down the block. */
            SEGGER_RTT_printf(0, "[%u] q=%u j%u rxabs=%lu.%03luus\r\n",
                              (unsigned) (rank + 1U),
                              (unsigned) JOINT_QUEUE_STREAM_ID(entries[rank].q), j,
                              (unsigned long) (entries[rank].abs_ns / 1000U),
                              (unsigned long) (entries[rank].abs_ns % 1000U));
        }
    }

    if (!any)
    {
        SEGGER_RTT_printf(0, "no end node answered yet\r\n");
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/**********************************************************************************************************************
 * Responder
 *********************************************************************************************************************/

static void joint_handle_assign(const joint_identity_t *p_assign)
{
    if (0 != memcmp(p_assign->uid, s_own_uid, JOINT_UID_LEN)) { return; }  /* someone else's slot */
    if (!joint_crc_valid(p_assign, offsetof(joint_identity_t, crc)))
    {
        s_responder_stats.crc_error_count++;
        return;
    }

    s_own_id = p_assign->header.joint_id;
    s_responder_stats.assign_count++;
}

/* Responder side of every channel Q2-Q7: parks an incoming COMMAND in
 * s_channel_mailbox[queue_index]/pending[queue_index] for joint_responder_cycle()
 * to pick up. Same slot-ownership and unicast checks regardless of which
 * channel it arrived on -- discovery names a slot once, every channel's
 * traffic for that slot is checked against it identically. Caller (the RX
 * dispatch in joint_data_frame_handler()) has already turned header.stream_id
 * into queue_index.
 *
 * rx_synced_ns (2026-09-27): this frame's hardware RX instant, same
 * synchronized-clock domain and same app_ether.c conversion as the FEEDBACK
 * arm already uses -- see joint_channel_handle_feedback(). Paired with the
 * command's own tx_instant_ns (joint_protocol.h), this computes GM-send to
 * here-receive directly, no round trip needed, which is the number
 * joint_print_responder_stats() now shows instead of this board's own
 * FEEDBACK transmit phase. */
static void joint_channel_queue_command(uint8_t queue_index, const joint_command_t *p_command,
                                        const uint8_t *p_dest_mac, const uint8_t *p_src_mac, uint16_t port,
                                        uint32_t rx_synced_ns)
{
    if (p_command->header.joint_id != s_own_id) { return; }     /* not our slot */

    /* Unicast only: a bridge sees the downstream joint's traffic too. */
    if (0 != memcmp(p_dest_mac, joint_mac_for_port(port), 6U)) { return; }

    if (!joint_crc_valid(p_command, offsetof(joint_command_t, crc)))
    {
        s_channel_responder_stats[queue_index].crc_error_count++;
        return;
    }

#if JOINT_MISS_DEBUG
    {
        /* A COMMAND the controller sent but this board never saw shows up as a hole in cycle_id. If the
         * controller counts a miss and no hole is printed here, the loss was on the FEEDBACK way back. */
        static uint32_t s_dbg_last_cyc[JOINT_QUEUE_COUNT];
        static uint32_t s_dbg_gaps[JOINT_QUEUE_COUNT];
        uint32_t        last = s_dbg_last_cyc[queue_index];

        if ((0U != last) && (p_command->cycle_id != (last + 1U)))
        {
            s_dbg_gaps[queue_index]++;
            SEGGER_RTT_printf(0, "[cmd-gap] q%u expected cyc=%lu got %lu (missing %ld) rx_ph=%luus gaps=%lu\r\n",
                              (unsigned) JOINT_QUEUE_STREAM_ID(queue_index), (unsigned long) (last + 1U),
                              (unsigned long) p_command->cycle_id, (long) (int32_t) (p_command->cycle_id - last - 1U),
                              (unsigned long) ((rx_synced_ns % JOINT_TAS_CYCLE_NS) / 1000U),
                              (unsigned long) s_dbg_gaps[queue_index]);
        }
        s_dbg_last_cyc[queue_index] = p_command->cycle_id;
    }
#endif

    if (NULL != s_rt)
    {
        if (s_rt->cmd_gap_valid[queue_index])
        {
            int32_t d = (int32_t) (p_command->cycle_id - s_rt->cmd_gap_last[queue_index]);

            if ((d > 1) && (d < 100000))            /* a restarted controller counts from 0 again: not a gap */
            {
                s_rt->cmd_gap[queue_index] += (uint32_t) (d - 1);
            }
        }
        s_rt->cmd_gap_last[queue_index]  = p_command->cycle_id;
        s_rt->cmd_gap_valid[queue_index] = true;
    }

    taskENTER_CRITICAL();
    s_channel_mailbox[queue_index].command = *p_command;
    memcpy(s_channel_mailbox[queue_index].controller_mac, p_src_mac, 6U);
    s_channel_mailbox[queue_index].port = port;
    s_channel_mailbox[queue_index].rx_synced_ns = rx_synced_ns;
    s_channel_pending[queue_index]      = true;
    taskEXIT_CRITICAL();

    s_channel_responder_stats[queue_index].cmd_received_count++;

    if (NULL != s_rt)
    {
        TickType_t tick = xTaskGetTickCount();

        s_rt->last_cmd_tick[queue_index] = (0U != tick) ? tick : 1U;
    }

    /* An untimed frame (rx_synced_ns == 0) or a peer still on
     * JOINT_PROTOCOL_VERSION 3 (tx_instant_ns == 0, field did not exist)
     * contributes no latency sample rather than a fabricated one -- same
     * convention joint_channel_handle_feedback() uses. Modulo 1e9: both
     * instants are sub-second by construction, same wraparound-safe
     * subtraction as that function too. */
    if ((0U != rx_synced_ns) && (0U != p_command->tx_instant_ns))
    {
        uint32_t elapsed_ns = (rx_synced_ns >= p_command->tx_instant_ns)
                            ? (rx_synced_ns - p_command->tx_instant_ns)
                            : (uint32_t) (JOINT_ONE_SECOND_NS - p_command->tx_instant_ns + rx_synced_ns);

        s_channel_responder_stats[queue_index].last_gm_rx_latency_us = elapsed_ns / 1000U;

        if ((NULL != s_rt) && (elapsed_ns < JOINT_ONE_SECOND_NS / 10U))     /* a wrapped or unsynchronised stamp is not a latency */
        {
            if ((elapsed_ns / 1000U) < s_rt->rx_lat_min_us) { s_rt->rx_lat_min_us = elapsed_ns / 1000U; }
            if ((elapsed_ns / 1000U) > s_rt->rx_lat_max_us) { s_rt->rx_lat_max_us = elapsed_ns / 1000U; }
        }
    }

    if (NULL != s_joint_task_handle)
    {
        xTaskNotifyGive(s_joint_task_handle);
    }
}

static void joint_send_announce(void)
{
    joint_identity_t announce = {0};

    joint_fill_header_q2(&announce.header, JOINT_MSG_ANNOUNCE, s_own_id);
    memcpy(announce.uid, s_own_uid, JOINT_UID_LEN);
    announce.node_kind = joint_node_kind_from_bmca();
    announce.hops      = (uint8_t) ((g_master_selection[0].master_steps_removed > 255U) ? 255U : g_master_selection[0].master_steps_removed);
    joint_seal(&announce, offsetof(joint_identity_t, crc));

    /* The controller may be on either side, so announce on every port BMCA
     * has in service. Discovery is the only broadcast this protocol sends. */
    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        if (!joint_port_active(port)) { continue; }
        if (joint_tx(port, s_broadcast_mac, &announce, sizeof(announce), APP_ETHER_CLASS_JOINT))
        {
            s_responder_stats.announce_sent_count++;
        }
    }
}

/* Responder side of every channel Q2-Q7: builds and sends one FEEDBACK for
 * whatever COMMAND joint_responder_cycle() just pulled off
 * s_channel_mailbox[queue_index]. One registered s_responder_callback covers
 * every channel -- stream_id (JOINT_QUEUE_STREAM_ID(queue_index)) is how it
 * tells them apart; see joint_protocol.h's joint_responder_callback_t. If no
 * callback is installed, actual_* already echo target_* (set below, before
 * the callback check), so the channel still answers usefully with no motor
 * app attached. */
static void joint_channel_send_feedback(uint8_t queue_index, const joint_command_mailbox_t *p_mailbox)
{
    joint_command_t const *p_cmd = &p_mailbox->command;
    joint_feedback_t       fb    = {0};
    uint8_t                stream_id = JOINT_QUEUE_STREAM_ID(queue_index);
    joint_command_t        safe_cmd;
    bool                   in_safe = (NULL != s_rt) && s_rt->safe[queue_index];

    if (in_safe)
    {
        /* Commands are back but the safe state is not released yet: the application still sees outputs off. */
        safe_cmd                 = *p_cmd;
        safe_cmd.enable          = 0U;
        safe_cmd.target_velocity = 0.0F;
        safe_cmd.target_torque   = 0.0F;
        p_cmd                    = &safe_cmd;
    }
#if JOINT_MISS_DEBUG
    uint32_t               dbg_start_sub_ns = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
#endif

    fb.cycle_id        = p_cmd->cycle_id;
    fb.actual_position = p_cmd->target_position;
    fb.actual_velocity = p_cmd->target_velocity;
    fb.actual_torque   = p_cmd->target_torque;
    fb.status          = JOINT_STATUS_COMMAND_VALID | JOINT_STATUS_WATCHDOG_OK;
    if (0U != p_cmd->enable) { fb.status |= JOINT_STATUS_ENABLED; }

    if (NULL != s_responder_callback)
    {
        s_responder_callback(p_cmd, &fb, stream_id, s_responder_callback_context);
        fb.cycle_id = p_cmd->cycle_id;  /* callback may not alter transaction identity */
    }

    if ((NULL != s_rt) && (in_safe || (s_rt->fault_report[queue_index] > 0U)))
    {
        /* The controller learns that this board stopped on its own: the flag stays on for a while after release. */
        fb.status    |= JOINT_STATUS_FAULT;
        fb.fault_code = JOINT_FAULT_COMMAND_LOST;
        if (!in_safe) { s_rt->fault_report[queue_index]--; }
    }

    fb.one_way_us = 0xFFFFU;
    if ((0U != p_mailbox->rx_synced_ns) && (0U != p_cmd->tx_instant_ns))
    {
        uint32_t rx_ns = p_mailbox->rx_synced_ns;
        uint32_t tx_ns = p_cmd->tx_instant_ns;
        uint32_t ow_ns = (rx_ns >= tx_ns) ? (rx_ns - tx_ns) : (uint32_t) (JOINT_ONE_SECOND_NS - tx_ns + rx_ns);
        uint32_t ow_us = ow_ns / 1000U;

        fb.one_way_us = (ow_us < 0xFFFEU) ? (uint16_t) ow_us : 0xFFFEU;
    }

    joint_fill_header(&fb.header, JOINT_MSG_FEEDBACK, s_own_id, stream_id);
    joint_seal(&fb, offsetof(joint_feedback_t, crc));

    /* Aligned too, as of 2026-09-25. The earlier assumption -- that a reply is
     * produced while the window is still open, so it needs no alignment -- was
     * measured false: the slave reported fbtx at 959 us, past the closing edge, so
     * every feedback was held to the next cycle. WINDOW rather than PIN policy: a
     * reply that can go now should go now, not wait for the next opening edge.
     *
     * Safe to spin here. This runs on the Joint task from joint_responder_cycle(),
     * priority 6, below app_ether's RX task. */
    joint_tx_align(JOINT_TX_AIM_END_NS);

    {
        uint32_t rx_ns = p_mailbox->rx_synced_ns;

        if (0U != rx_ns)
        {
            uint32_t tx_sub = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
            uint32_t hold   = (tx_sub >= rx_ns) ? (tx_sub - rx_ns) : (uint32_t) (JOINT_ONE_SECOND_NS - rx_ns + tx_sub);

            if (hold > (JOINT_SLOW_HOLD_US * 1000U))
            {
                joint_slow_rec_t * r = &s_slow_log[s_slow_log_n % JOINT_SLOW_LOG_N];

                r->tick_ms       = (uint32_t) xTaskGetTickCount();
                r->cmd_rx_ph_us  = (uint16_t) ((rx_ns % JOINT_TAS_CYCLE_NS) / 1000U);
                r->start_ph_us   = 0U;
                r->tx_ph_us      = (uint16_t) ((tx_sub % JOINT_TAS_CYCLE_NS) / 1000U);
                r->hold_us       = (uint16_t) ((hold / 1000U) > 65535U ? 65535U : (hold / 1000U));
                r->q             = stream_id;
                s_slow_log_n++;
            }
        }
    }

#if JOINT_MISS_DEBUG
    {
        /* wake = command HW-RX -> this task started building the reply (scheduling latency);
         * hold = command HW-RX -> reply handed to the TX path (wake + callback + tx align spin). */
        static uint32_t s_dbg_over;
        uint32_t        tx_sub_ns = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
        uint32_t        rx_ns     = p_mailbox->rx_synced_ns;
        uint32_t        wake_ns   = (dbg_start_sub_ns >= rx_ns) ? (dbg_start_sub_ns - rx_ns)
                                                                : (uint32_t) (JOINT_ONE_SECOND_NS - rx_ns + dbg_start_sub_ns);
        uint32_t        hold_ns   = (tx_sub_ns >= rx_ns) ? (tx_sub_ns - rx_ns)
                                                         : (uint32_t) (JOINT_ONE_SECOND_NS - rx_ns + tx_sub_ns);

        if ((0U != rx_ns) && (hold_ns > 3000000U))
        {
            s_dbg_over++;
            if ((s_dbg_over <= 40U) || (0U == (s_dbg_over % 10U)))
            {
                SEGGER_RTT_printf(0, "[fb-dbg] q%u cyc=%lu cmd_rx_ph=%luus start_ph=%luus tx_ph=%luus wake=%luus hold=%luus (n=%lu)\r\n",
                                  (unsigned) stream_id, (unsigned long) p_cmd->cycle_id,
                                  (unsigned long) ((rx_ns % JOINT_TAS_CYCLE_NS) / 1000U),
                                  (unsigned long) ((dbg_start_sub_ns % JOINT_TAS_CYCLE_NS) / 1000U),
                                  (unsigned long) ((tx_sub_ns % JOINT_TAS_CYCLE_NS) / 1000U),
                                  (unsigned long) (wake_ns / 1000U), (unsigned long) (hold_ns / 1000U),
                                  (unsigned long) s_dbg_over);
            }
        }
    }
#endif

    if (joint_tx(p_mailbox->port, p_mailbox->controller_mac, &fb, sizeof(fb), JOINT_QUEUE_CLASS(queue_index)))
    {
        s_channel_responder_stats[queue_index].feedback_sent_count++;
    }
#if JOINT_MISS_DEBUG
    else
    {
        SEGGER_RTT_printf(0, "[fb-dbg] q%u cyc=%lu joint_tx() FAILED -- feedback not sent\r\n",
                          (unsigned) stream_id, (unsigned long) p_cmd->cycle_id);
    }
#endif
}

static void joint_print_ct_summary(void);
static void joint_dash_ct(void);

/* modify 2026-09-27: one loop over all six channels, Q2 included -- same
 * line shape for every one of them, no channel privileged over another (see
 * the file header). assign/announce are printed once, above the per-channel
 * loop, not on a channel line: discovery is not per-channel (one slot table
 * shared by all six, see s_channel's block comment), so attaching assign= to
 * one channel's line and not the others would misstate what it counts.
 *
 * Boxed and stream-marked, same rules as joint_print_controller_stats() --
 * see that function's header comment for why the banner is always its own
 * call. */
static void joint_print_responder_stats(void)
{
    SEGGER_RTT_printf(0, LOG_BANNER "[joint] RT frames\r\n");

    if (JOINT_ID_UNASSIGNED == s_own_id)
    {
        SEGGER_RTT_printf(0, "responder: waiting for a slot (announce=%lu)\r\n",
                          (unsigned long) s_responder_stats.announce_sent_count);
        SEGGER_RTT_printf(0, LOG_BANNER_END);
        return;
    }

    SEGGER_RTT_printf(0, "responder j%u assigned (announce=%lu assign=%lu)\r\n",
                      s_own_id,
                      (unsigned long) s_responder_stats.announce_sent_count,
                      (unsigned long) s_responder_stats.assign_count);

    /* modify 2026-09-27: gm_latency replaces fbtx -- a DURATION (how long the
     * last COMMAND took to get here, GM tx_instant_ns to this board's own RX
     * timestamp), not an instant. fbtx was a TAS-cycle phase, easy to misread
     * as another instant next to tx=/rx= elsewhere in this file; "dt" alone
     * was tried first and still read as ambiguous -- gm_latency names both
     * that it is a duration AND what it is measured against. Computed directly from
     * the wire-carried timestamp in joint_channel_queue_command(), no round
     * trip needed; see joint_protocol.h's tx_instant_ns and
     * s_channel_responder_stats's last_gm_rx_latency_us.
     *
     * Guard is cmd_received_count now, not feedback_sent_count: this line is
     * about reception, so a channel that has received but not yet answered
     * still belongs on it. */
    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        if (0U == s_channel_responder_stats[q].cmd_received_count) { continue; }

        SEGGER_RTT_printf(0,
                          "q=%u responder j%u gm_latency=%luus  cmd=%lu fb=%lu crc=%lu\r\n",
                          (unsigned) JOINT_QUEUE_STREAM_ID(q), s_own_id,
                          (unsigned long) s_channel_responder_stats[q].last_gm_rx_latency_us,
                          (unsigned long) s_channel_responder_stats[q].cmd_received_count,
                          (unsigned long) s_channel_responder_stats[q].feedback_sent_count,
                          (unsigned long) s_channel_responder_stats[q].crc_error_count);

        /* 2026-09-28 diagnostic -- see s_relay_stats. These are the COMMANDs that reach this board's CPU
         * without being for it: on a bridge the copy of the commands for the next board, and, since the
         * cut-through rule is a wildcard per ingress port (it cannot tell the destination), on the board
         * behind it the commands for the bridge as well. The CPU drops them (nothing to forward), so the
         * numbers are the cost of the copy, not the latency of the frame, which the hardware already sent. */
        if (0U != s_relay_stats[q].relay_count)
        {
            SEGGER_RTT_printf(0,
                              "q=%u cpu-copy gm->here=%luus  here->done=%luus  (n=%lu)\r\n",
                              (unsigned) JOINT_QUEUE_STREAM_ID(q),
                              (unsigned long) s_relay_stats[q].gm_to_here_us,
                              (unsigned long) s_relay_stats[q].relay_submit_us,
                              (unsigned long) s_relay_stats[q].relay_count);
        }
    }

    joint_print_rt_summary();
    joint_print_ct_summary();

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/**********************************************************************************************************************
 * RX callback (app_ether)
 *********************************************************************************************************************/

#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD

/* MFWD cut-through rule programming, ported from 29_09's joint_feature.c. Scope, deliberately
 * narrow (see the s_ct_rule_index block comment above for why the rule is keyed on the EtherType):
 * the match is EtherType JOINT_ETHERTYPE_CT and the actual physical ingress port (a rule only matches
 * frames from its CTSPN, UM 30.5.2.1.1), with the destination MAC compare (CTMDE) off. Failure mode if
 * a field below is wrong: cut-through-stream frames get mis-routed -- CPU relay for every other
 * stream, and gPTP, is untouched.
 *
 * CTIPU/CTIPV only fill the IPV of the forwarding descriptor (UM 30.5.2.1.3). The frame does not
 * leave through Q2: it takes ETHA's cut-through queue (see the s_ct_rule_index block comment), so
 * these fields are kept equal to the class the CPU relay would use, not to select an egress queue.
 *
 * CTMT (max PHY time for the frame, including preamble/FCS/IFG) is set generously -- large enough
 * to cover both 10 and 100Mbps operation without depending on negotiated link speed, and at the
 * JOINT_MIN_FRAME_LEN=1500B test size still short of the RT gate's open duration.
 *
 * Setting order follows the RA8T2 UM Figure 30.5 (Cut-through rule i setting flow): target/priority
 * registers first, filter (match) registers next, FWCTTCi0.CTDV -- which arms the rule, "a
 * cut-through rule is only valid when CTDV != 0" -- written last. CTSPN is set from the RX
 * callback's rx_port and CTDFM=0 (RA8T2 UM 30.3.1.2.3 Note 1: at least one selected target needs
 * CTDFM=0). Port numbering in CTDV is destination_ports = (1UL << egress_port). */
/* modify 2026-10-12: 100000 -> 20000. CTMT is the time the ETHA RESERVES per cut-through frame for its TAS
 * calculation, whatever the real frame length (UM 30.3.1.2.2). At 100 us a bridge held any frame reaching it
 * within ~150 us of the 850 us gate close until the gate reopened (measured: Q7 held, Q3-Q7 at 400 us), so
 * the last Joint channels arrived a cycle late. 20 us covers a 60-64 B frame at 100 Mbps (6.7 us) with margin.
 * It does NOT cover 10 Mbps (~67 us for 64 B) or 1000-1500 B frames (82-122 us at 100 Mbps): raise it
 * ("joint ct mt N") for those. */
/* modify 2026-10-25: CTMT follows the real frame length instead of a fixed 20 us. The manual (UM 30.3.1.2.2)
 * says a frame shorter than CTMT is still booked at CTMT in the TAS calculation, and the gate must stay open
 * longer than CTMT. Every cut-through frame of a bridge shares one gate window (RT window, 450 us), so a
 * fixed 20 us books at most ~22 frames per cycle per egress port, while a 60 B frame is only 6.7 us on the
 * wire and the bridge nearest the controller carries 6N frames per cycle for N boards behind it.
 *
 * Auto value = wire time at 100 Mbps of the longest frame of the cut-through stream (COMMAND or FEEDBACK,
 * padded to s_min_frame_len) + 4 B FCS + 8 B preamble/SFD + 12 B IFG, plus 12.5 % margin. s_ct_mt_ns == 0
 * means auto ("joint ct mt 0"); any other value is a manual override in ns. Not valid for 10 Mbps links:
 * use "joint ct mt N" there. */
static uint32_t joint_ct_mt_ns(void)
{
    if (0U != s_ct_mt_ns) { return s_ct_mt_ns; }

    uint32_t payload = (sizeof(joint_command_t) > sizeof(joint_feedback_t)) ? (uint32_t) sizeof(joint_command_t)
                                                                            : (uint32_t) sizeof(joint_feedback_t);
    uint32_t frame   = JOINT_FRAME_HEADER_LEN + payload;
    if (frame < s_min_frame_len) { frame = s_min_frame_len; }

    uint32_t wire_ns = (frame + 4U + 8U + 12U) * 80UL;     /* 80 ns per byte at 100 Mbps */
    return wire_ns + (wire_ns / 8U);
}

/* Programs one MFWD cut-through rule register set (rule_index 0..7). Field-by-field rationale
 * above. The per-rule-index register names (FWCTGC0<N>, FWCTGC1<N>, FWCTTC0<N>, FWCTTC1<N>,
 * FWCTSC0<N>, FWCTSC1<N>, FWCTSC4<N>) are FSP-generated flat scalars, not an array, so this macro
 * expands one case per index via token-pasting instead of 8 hand-copies of the same lines. */
/* Class the CPU relay would use for the cut-through stream; it only fills the descriptor IPV, see above. */
#define JOINT_CT_CLASS ((app_ether_class_t) (APP_ETHER_CLASS_JOINT + (JOINT_CT_STREAM - JOINT_STREAM_Q2)))

#define JOINT_CT_ARM_RULE_CASE(N)                                      \
    case N##U:                                                        \
        R_MFWD->FWCTTC0##N = 0U;                                      \
        R_MFWD->FWCTTC1##N##_b.CTIPU = 1U;                             \
        R_MFWD->FWCTTC1##N##_b.CTIPV = JOINT_CT_CLASS;                 \
        R_MFWD->FWCTTC1##N##_b.CTCME = ((s_ct_opt & 1U) ? 1U : 0U);   \
        R_MFWD->FWCTTC1##N##_b.CTEME = ((s_ct_opt & 2U) ? 1U : 0U);   \
        R_MFWD->FWCTGC0##N##_b.CTMDE = (wild ? 0U : 1U);               \
        R_MFWD->FWCTGC0##N##_b.CTMSE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTCVE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTCPE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTCDE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTSVE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTSPE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTSDE = 0U;                             \
        R_MFWD->FWCTGC0##N##_b.CTETE = 1U;                             \
        R_MFWD->FWCTGC1##N##_b.CTMT  = joint_ct_mt_ns();               \
        R_MFWD->FWCTSC0##N##_b.CTDMAU = dmau;                          \
        R_MFWD->FWCTSC1##N##_b.CTSMAU = 0U;                            \
        R_MFWD->FWCTSC1##N##_b.CTDMAL = dmal;                          \
        R_MFWD->FWCTSC4##N##_b.CTET   = JOINT_ETHERTYPE_CT;            \
        R_MFWD->FWCTSC4##N##_b.CTSPN  = rx_port;                       \
        R_MFWD->FWCTTC0##N##_b.CTDFM = (s_ct_sf ? (ctdv & 3U) : 0U);   \
        R_MFWD->FWCTTC0##N##_b.CTDV  = (ctdv | ((s_ct_opt & 4U) ? 4U : 0U)); \
        break;

static void joint_ct_arm_rule(uint8_t rule_index, uint32_t dmau, uint32_t dmal, uint32_t ctdv, uint16_t rx_port,
                              bool wild)
{
    switch (rule_index)
    {
        JOINT_CT_ARM_RULE_CASE(0)
        JOINT_CT_ARM_RULE_CASE(1)
        JOINT_CT_ARM_RULE_CASE(2)
        JOINT_CT_ARM_RULE_CASE(3)
        JOINT_CT_ARM_RULE_CASE(4)
        JOINT_CT_ARM_RULE_CASE(5)
        JOINT_CT_ARM_RULE_CASE(6)
        JOINT_CT_ARM_RULE_CASE(7)
        default: break;
    }

    /* A CPU copy (CTDV bit 2) goes to the RX queue named by the rule's own CTCSD, which has to be the queue
     * the r_rmac driver is running for this ingress port -- the one FWPBFCSDC holds. The driver rotates its RX
     * queues and discards frames of any queue but the running one, so a stale CTCSD loses the CPU copies
     * (about half of them with two queues). r_layer3_switch.c moves CTCSD of the armed rules together with
     * FWPBFCSDC; this sets the starting value and re-checks in case the driver rotated in between. */
    volatile uint32_t * p_pbcsd = (volatile uint32_t *) ((uintptr_t) &(R_MFWD->FWPBFCSDC00) + (0x10U * rx_port));
    volatile uint32_t * p_ctcsd = (volatile uint32_t *) ((uintptr_t) &(R_MFWD->FWCTTC200) + (0x40U * rule_index));
    uint32_t            queue;
    do
    {
        queue    = *p_pbcsd & R_MFWD_FWPBFCSDC00_PBCSD_Msk;
        *p_ctcsd = queue & R_MFWD_FWCTTC200_CTCSD_Msk;
    } while (queue != (*p_pbcsd & R_MFWD_FWPBFCSDC00_PBCSD_Msk));
}
#undef JOINT_CT_ARM_RULE_CASE

#define JOINT_CT_DISARM_RULE_CASE(N) case N##U: R_MFWD->FWCTTC0##N = 0U; break;

/* CTDV=0 makes a rule inert regardless of its other fields -- disarming is always just this one
 * write per rule, unlike arming which needs the full field set above. */
static void joint_ct_disarm_rule(uint8_t rule_index)
{
    switch (rule_index)
    {
        JOINT_CT_DISARM_RULE_CASE(0)
        JOINT_CT_DISARM_RULE_CASE(1)
        JOINT_CT_DISARM_RULE_CASE(2)
        JOINT_CT_DISARM_RULE_CASE(3)
        JOINT_CT_DISARM_RULE_CASE(4)
        JOINT_CT_DISARM_RULE_CASE(5)
        JOINT_CT_DISARM_RULE_CASE(6)
        JOINT_CT_DISARM_RULE_CASE(7)
        default: break;
    }
}
#undef JOINT_CT_DISARM_RULE_CASE

/* Disarms every cut-through rule this feature could ever have armed and clears all learned-flow
 * state, both directions. Used wherever the service must guarantee no MFWD rule is left live:
 * joint_feature_stop() and joint_feature_set_cutthrough(). */
static void joint_ct_disarm_all(void)
{
    for (uint16_t p = 0U; p < NUMBER_OF_ETHERNET_PORTS; p++)
    {
        for (uint32_t slot = 0U; slot < JOINT_CT_SLOTS_PER_DIR; slot++)
        {
            joint_ct_disarm_rule(s_ct_rule_index[p][slot]);
            s_ct_rule_active[p][slot] = false;
        }
    }
    memset(s_ct_learned_mac, 0, sizeof(s_ct_learned_mac));
}

/* A rule outlives the topology it was learned in: MFWD keeps forwarding into an egress port after its
 * link went away, and a frame that cannot leave there is what the UM (29.4.2) warns can exhaust the buffer
 * pool (CAEIS0.BPOPS) and hang the switch. A BMCA change is just as bad -- the port facing downstream
 * decides which rule is the wildcard one. So the rules are tied to what they were learned under:
 *   - joint_ct_ports_ready(): both ports have link and are AS-capable, i.e. gPTP's own neighbour
 *     detection (pdelay) succeeded. Rules are only armed while this holds.
 *   - joint_ct_topology_poll(): remembers the link / AS-capable / port-state of both ports and clears
 *     every rule as soon as any of them changes. Frames then take the CPU relay path until the rules are
 *     learned again, which happens by itself on the next cut-through-stream frame once the ports are ready.
 * gPTP keeps link_state_check[] current from its own task every tick (asTask()) and from the link callback;
 * as_capable and selected_state[] are its pdelay / BMCA results. */
extern uint8_t link_state_check[NUMBER_OF_ETHERNET_PORTS];

static bool joint_ct_port_ready(uint16_t port)
{
    return (0U != link_state_check[port]) &&
           (IS_AS_CAPABLE == g_domains[0].per_port[port].as_capable);
}

static bool joint_ct_ports_ready(void)
{
    return joint_ct_port_ready(0U) && joint_ct_port_ready(1U);
}

/* 6 bits per port: link, AS-capable, selected_state (3..9). Bit 15 marks "a signature has been taken", so
 * the whole thing is one 16-bit variable (this project is sensitive to the size of .bss). */
#define JOINT_CT_TOPO_VALID (0x8000U)

static uint16_t joint_ct_topology_signature(void)
{
    uint32_t sig = 0U;
    for (uint16_t p = 0U; p < NUMBER_OF_ETHERNET_PORTS; p++)
    {
        uint32_t v = (uint32_t) ((0U != link_state_check[p]) ? 1U : 0U) |
                     (uint32_t) ((IS_AS_CAPABLE == g_domains[0].per_port[p].as_capable) ? 2U : 0U) |
                     (((uint32_t) g_domains[0].selected_state[p] & 0xFU) << 2);
        sig |= v << (6U * p);
    }
    return (uint16_t) (sig | JOINT_CT_TOPO_VALID);
}

/* Not called from an interrupt; the responder task calls it every 10 ms (joint_responder_cycle()). */
static uint16_t s_ct_topo_sig BSP_PLACE_IN_SECTION(".stcm");     /* 0 = none taken yet; DTCM like the rest of this service's state */
static void joint_ct_topology_poll(void)
{
    uint16_t sig = joint_ct_topology_signature();
    if (sig == s_ct_topo_sig) { return; }

    bool had_rules = false;
    taskENTER_CRITICAL();
    for (uint8_t k = 0U; k < (JOINT_CT_SLOTS_PER_DIR * NUMBER_OF_ETHERNET_PORTS); k++)
    {
        if (s_ct_rule_active[k / JOINT_CT_SLOTS_PER_DIR][k % JOINT_CT_SLOTS_PER_DIR]) { had_rules = true; }
    }
    if (had_rules) { joint_ct_disarm_all(); }
    taskEXIT_CRITICAL();

    if (had_rules)
    {
        SEGGER_RTT_printf(0, "[joint-ct] topology changed (p0=0x%02x p1=0x%02x) -> rules cleared, relearn on next frame\r\n",
                          (unsigned) (sig & 0x3FU), (unsigned) ((sig >> 6) & 0x3FU));
    }
    s_ct_topo_sig = sig;
}

/* MFWD cut-through rules: at most one per ingress port, both wildcard (the learned-MAC table holds all zero
 * for an active rule). The tables s_ct_rule_active / s_ct_learned_mac are used flat: rule k lives at
 * [k / 4][k % 4]; a rule's ingress port is whatever its CTSPN says, so nothing else is stored per rule.
 *
 * A wildcard rule matches every frame of JOINT_ETHERTYPE_CT from its ingress port with no MAC compare
 * (UM 30.5.2.1.1: with the MAC compare off a rule is selected by EtherType and ingress port only), so the
 * number of rules does not depend on the number of boards in the chain:
 *   - from downstream (this board is the gPTP master on that port): everything is FEEDBACK for the
 *     controller -> forward to the other port;
 *   - from upstream: some frames are for this board, the rest for boards behind it, and a rule cannot say
 *     "everything except my MAC" -> forward to the other port AND copy to the CPU (CTDV bit 2). The board a
 *     frame is addressed to reads it from the CPU copy, the boards behind get it from the forward, and a
 *     copy that is not for this board is dropped by the destination check in joint_data_frame_handler().
 *     Cost: a frame also travels on links behind its destination (the last board drops it), which only adds
 *     wire time inside the cut-through gate window.
 *
 * The CPU copy needs CTCSD (FWCTTCi20) to name the RX queue the r_rmac driver is running; see
 * joint_ct_arm_rule() and r_layer3_switch.c. History: an earlier try (2026-10-25: wildcard forward rule plus
 * a higher-numbered rule for this board's own MAC, sending to the CPU) lost about 55 % of the CPU copies
 * because CTCSD stayed on the first RX queue while the driver rotates between two and discards the rest. */
#define JOINT_CT_POOL_SIZE (JOINT_CT_SLOTS_PER_DIR * NUMBER_OF_ETHERNET_PORTS)
#define JOINT_CT_ACT(k)    (s_ct_rule_active[(k) / JOINT_CT_SLOTS_PER_DIR][(k) % JOINT_CT_SLOTS_PER_DIR])
#define JOINT_CT_MAC(k)    (s_ct_learned_mac[(k) / JOINT_CT_SLOTS_PER_DIR][(k) % JOINT_CT_SLOTS_PER_DIR])

#define JOINT_CT_SPN_CASE(N) case N##U: return (uint16_t) R_MFWD->FWCTSC4##N##_b.CTSPN;
static uint16_t joint_ct_rule_rx(uint8_t rule_index)
{
    switch (rule_index)
    {
        JOINT_CT_SPN_CASE(0)
        JOINT_CT_SPN_CASE(1)
        JOINT_CT_SPN_CASE(2)
        JOINT_CT_SPN_CASE(3)
        JOINT_CT_SPN_CASE(4)
        JOINT_CT_SPN_CASE(5)
        JOINT_CT_SPN_CASE(6)
        JOINT_CT_SPN_CASE(7)
        default: return 0xFFFFU;
    }
}
#undef JOINT_CT_SPN_CASE

static bool joint_ct_mac_is_zero(const uint8_t *p_mac)
{
    static const uint8_t zero[6] = { 0U, 0U, 0U, 0U, 0U, 0U };
    return (0 == memcmp(p_mac, zero, 6U));
}

/* Rule already covering frames from rx_port. Returns JOINT_CT_POOL_SIZE if none. */
static uint8_t joint_ct_find_rule(const uint8_t *p_dest_mac, uint16_t rx_port)
{
    for (uint8_t k = 0U; k < JOINT_CT_POOL_SIZE; k++)
    {
        if (JOINT_CT_ACT(k) && (rx_port == joint_ct_rule_rx(k)) &&
            (joint_ct_mac_is_zero(JOINT_CT_MAC(k)) || (0 == memcmp(p_dest_mac, JOINT_CT_MAC(k), 6U))))
        {
            return k;
        }
    }
    return JOINT_CT_POOL_SIZE;
}

/* Arms the rule that will forward frames like this one in hardware from now on, if there is room. A
 * destination that finds no free rule (or hits the test limit) keeps using the CPU relay path in
 * joint_relay_transit(). Caller (joint_relay_transit) only invokes this for JOINT_ETHERTYPE_CT frames and
 * only when the egress port has a neighbour -- see the s_ct_rule_index block comment for why. */
static void joint_cutthrough_learn(const uint8_t *p_dest_mac, uint16_t egress_port, uint16_t rx_port)
{
    if ((!s_ct_enabled) || (rx_port >= NUMBER_OF_ETHERNET_PORTS) || (egress_port >= NUMBER_OF_ETHERNET_PORTS))
    {
        return;
    }

    if (JOINT_CT_POOL_SIZE != joint_ct_find_rule(p_dest_mac, rx_port)) { return; }     /* already covered */

    /* Frames from the port this board is gPTP master on come from downstream: all FEEDBACK for the
     * controller, nothing for this board. Frames from the other port come from upstream: some are for this
     * board, the rest for boards behind it. */
    bool     from_downstream = (master_port == g_domains[0].selected_state[rx_port]);
    uint8_t  free_rule       = JOINT_CT_POOL_SIZE;
    for (uint8_t k = 0U; k < JOINT_CT_POOL_SIZE; k++)
    {
        if (!JOINT_CT_ACT(k)) { free_rule = k; break; }
    }
    if (JOINT_CT_POOL_SIZE == free_rule) { return; }

    /* One wildcard rule per ingress port, whatever the number of boards. From upstream it forwards to the
     * other port AND copies to the CPU (CTDV bit 2): the board it is addressed to reads its own frame from
     * that copy, and the boards behind it get theirs from the forward; a copy that is not for this board is
     * dropped by the destination check in joint_data_frame_handler(). */
    uint32_t dmau = 0U;
    uint32_t dmal = 0U;
    bool     wild = true;
    uint32_t ctdv = (uint32_t) (1U << egress_port) | (from_downstream ? 0U : 4U);

    /* The ports-ready test and the arming are one critical section: joint_ct_topology_poll() clears the
     * rules from another task, and a rule armed just after it looked would survive the change it was
     * meant to catch. */
    taskENTER_CRITICAL();
    if (!joint_ct_ports_ready())
    {
        taskEXIT_CRITICAL();
        return;     /* link or pdelay not settled on both ports: stay on the CPU relay */
    }

    joint_ct_arm_rule(free_rule, dmau, dmal, ctdv, rx_port, wild);

    memset(JOINT_CT_MAC(free_rule), 0, 6U);     /* wildcard */
    JOINT_CT_ACT(free_rule) = true;
    taskEXIT_CRITICAL();

    SEGGER_RTT_printf(0, "cut-through armed: port%u -> port%u%s (%s)\r\n",
                      (unsigned) rx_port, (unsigned) egress_port,
                      from_downstream ? "" : " + copy to CPU", from_downstream ? "downstream" : "upstream");
}

static bool joint_cutthrough_owns(const uint8_t *p_dest_mac, uint16_t egress_port, uint16_t rx_port)
{
    if ((rx_port >= NUMBER_OF_ETHERNET_PORTS) || (egress_port >= NUMBER_OF_ETHERNET_PORTS))
    {
        return false;
    }
    return (JOINT_CT_POOL_SIZE != joint_ct_find_rule(p_dest_mac, rx_port));
}

/* Pass a Joint frame that is not addressed to this board out of the other
 * port, so a chain longer than one hop works even though the ESWM is not
 * allowed to forward between physical ports (see the note on
 * APP_FEATURE_JOINT_HW_FORWARD_BUILD).
 *
 * This is a stopgap, in the same spirit as lwip_bridge_relay.c: an application
 * has no business relaying frames out of the gPTP RX task. It differs from
 * that one in not going through send_frame(), which would drive the gPTP
 * TX-timestamp state machine (s_new_timestamp[]) on the way past -- it goes out
 * through app_ether_tx() instead. It also copies nothing: the frame is
 * handed straight to the driver, because parking a raw RX buffer for a task to
 * pick up later is the pattern that used to disturb synchronization, and the
 * static buffer it would need costs BSS this project has proven sensitive to.
 *
 * Relaying only frames addressed elsewhere keeps this board's own traffic from
 * being duplicated, and skipping frames this board sent prevents a loop.
 *
 * payload_offset (2026-09-27, for the Q3 stream): the caller has already run
 * joint_decode_frame() to get here, so it is handed down rather than redone.
 * Used only to peek stream_id and pick the matching egress class -- relaying a
 * Q3 frame out on Q2 (or vice versa) would have it cross this hop on the wrong
 * queue and corrupt exactly the contention measurement Q3 exists for. The frame
 * bytes themselves are not touched, so a relayed frame still carries its
 * original header unchanged; only which hardware queue carries it changes. */
static void joint_relay_transit(uint8_t *p_frame, uint16_t frame_len, uint16_t rx_port, uint16_t payload_offset,
                                uint32_t rx_synced_ns)
{
    const uint8_t *p_dest_mac = &p_frame[0];
    const uint8_t *p_src_mac  = &p_frame[6];
    bool           broadcast  = (0xFFU == p_dest_mac[0]) && (0xFFU == p_dest_mac[1]) &&
                                (0xFFU == p_dest_mac[2]) && (0xFFU == p_dest_mac[3]) &&
                                (0xFFU == p_dest_mac[4]) && (0xFFU == p_dest_mac[5]);

    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        /* Our own transmission coming back, or a frame meant for us: neither
         * is something to pass on. */
        if (0 == memcmp(p_src_mac, joint_mac_for_port(port), 6U)) { return; }
        if ((!broadcast) && (0 == memcmp(p_dest_mac, joint_mac_for_port(port), 6U))) { return; }
    }

    /* Default Q2: too short to carry a header (should not happen, the frame
     * already passed JOINT_MIN_FRAME_LEN on the wire) or an unrecognised
     * stream_id both fall back to Q2 rather than silently dropping the relay. */
    app_ether_class_t tx_class    = APP_ETHER_CLASS_JOINT;
    uint8_t           queue_index = 0U;
    bool              is_command  = false;
    if (frame_len >= (payload_offset + sizeof(joint_header_t)))
    {
        uint8_t stream_id = p_frame[payload_offset + offsetof(joint_header_t, stream_id)];
        if ((stream_id >= JOINT_STREAM_Q2) && (stream_id < (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT)))
        {
            queue_index = (uint8_t) (stream_id - JOINT_STREAM_Q2);
            tx_class    = (app_ether_class_t) (APP_ETHER_CLASS_JOINT + queue_index);
        }

        is_command = (JOINT_MSG_COMMAND == p_frame[payload_offset + offsetof(joint_header_t, msg_type)]);
    }

    /* 2026-09-28 diagnostic (see s_relay_stats): GM -> here, COMMAND frames
     * only, same wraparound-safe subtraction joint_channel_queue_command()
     * uses for the same tx_instant_ns field. */
    if (is_command && (0U != rx_synced_ns) &&
        (frame_len >= (payload_offset + offsetof(joint_command_t, tx_instant_ns) + sizeof(uint32_t))))
    {
        uint32_t tx_instant_ns;
        memcpy(&tx_instant_ns, &p_frame[payload_offset + offsetof(joint_command_t, tx_instant_ns)],
               sizeof(tx_instant_ns));

        if (0U != tx_instant_ns)
        {
            uint32_t gm_to_here_ns = (rx_synced_ns >= tx_instant_ns)
                                    ? (rx_synced_ns - tx_instant_ns)
                                    : (uint32_t) (JOINT_ONE_SECOND_NS - tx_instant_ns + rx_synced_ns);

            s_relay_stats[queue_index].gm_to_here_us = gm_to_here_ns / 1000U;
        }
    }

    /* Cut-through is scoped to the JOINT_ETHERTYPE_CT stream (COMMAND/FEEDBACK of JOINT_CT_STREAM) -- see the
     * s_ct_rule_index block comment. The EtherType, not queue_index, is what the hardware rule keys
     * on, so it is also what decides here whether a rule may be learned for this frame. In both
     * frame layouts it sits right before the payload. */
    uint16_t frame_ethertype = (uint16_t) (((uint16_t) p_frame[payload_offset - 2U] << 8) |
                                           p_frame[payload_offset - 1U]);
    bool     ct_eligible     = (JOINT_ETHERTYPE_CT == frame_ethertype) && (!broadcast);

    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        if (port == rx_port)          { continue; }
        if (!joint_port_active(port)) { continue; }

        /* First eligible frame remains on the established CPU relay path; it teaches the exact
         * hardware rule. Later matching frames on this (dest, direction) are already delivered by
         * MFWD straight to the physical egress port, so never submit a duplicate CPU copy. */
        if (ct_eligible && joint_cutthrough_owns(p_dest_mac, port, rx_port)) { continue; }

        (void) joint_write(port, p_frame, frame_len, tx_class);

        if (ct_eligible) { joint_cutthrough_learn(p_dest_mac, port, rx_port); }
    }

    /* Submission instant, not a TX-complete instant -- this only shows the
     * software-side hand-off delay (RX to joint_write()), not whatever the TAS
     * gate does with the descriptor afterwards. Recorded after the send loop
     * above so it reflects the WORST of the (normally one) ports written. */
    if (is_command && (0U != rx_synced_ns))
    {
        uint32_t submit_ns   = (uint32_t) (joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS);
        uint32_t relay_ns    = (submit_ns >= rx_synced_ns)
                              ? (submit_ns - rx_synced_ns)
                              : (uint32_t) (JOINT_ONE_SECOND_NS - rx_synced_ns + submit_ns);

        s_relay_stats[queue_index].relay_submit_us = relay_ns / 1000U;
        s_relay_stats[queue_index].relay_count++;
    }
}

#endif /* !APP_FEATURE_JOINT_HW_FORWARD_BUILD */

/* rx_synced_ns: hardware reception instant from app_ether.c, see
 * app_ether_frame_handler_t. Only the FEEDBACK arm uses it today -- that is the
 * one message whose arrival time is a measurement rather than an event. */
static void joint_data_frame_handler(uint8_t *p_frame, uint16_t frame_len, uint16_t port_number,
                                     uint32_t rx_synced_ns)
{
    uint16_t payload_offset;

    if (!joint_decode_frame(p_frame, frame_len, &payload_offset)) { return; }

#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    /* A controller sits at the head of the chain, so only a responder can have
     * anything downstream to pass frames to. */
    if (JOINT_ROLE_RESPONDER == s_active_role)
    {
        joint_relay_transit(p_frame, frame_len, port_number, payload_offset, rx_synced_ns);
    }
#endif
    if (frame_len < (payload_offset + sizeof(joint_header_t)))    { return; }

    joint_header_t header;
    memcpy(&header, &p_frame[payload_offset], sizeof(header));
    if (JOINT_PROTOCOL_VERSION != header.version) { return; }

    const uint8_t *p_dest_mac = &p_frame[0];
    const uint8_t *p_src_mac  = &p_frame[6];

    switch (header.msg_type)
    {
        case JOINT_MSG_ANNOUNCE:
        {
            joint_identity_t announce;
            if (JOINT_ROLE_CONTROLLER != s_active_role)                      { return; }
            if (frame_len < (payload_offset + sizeof(announce)))             { return; }
            memcpy(&announce, &p_frame[payload_offset], sizeof(announce));
            if (!joint_crc_valid(&announce, offsetof(joint_identity_t, crc))) { return; }
            joint_queue_announce(&announce, p_src_mac, port_number);
            break;
        }

        case JOINT_MSG_ASSIGN:
        {
            joint_identity_t assign;
            if (JOINT_ROLE_RESPONDER != s_active_role)           { return; }
            if (frame_len < (payload_offset + sizeof(assign)))   { return; }
            memcpy(&assign, &p_frame[payload_offset], sizeof(assign));
            joint_handle_assign(&assign);
            break;
        }

        case JOINT_MSG_COMMAND:
        {
            joint_command_t command;
            if (JOINT_ROLE_RESPONDER != s_active_role)           { return; }
            if (frame_len < (payload_offset + sizeof(command)))  { return; }
            memcpy(&command, &p_frame[payload_offset], sizeof(command));
            /* stream_id routes to a completely separate mailbox per channel --
             * see the s_channel block above s_joints[]. A stream_id outside
             * JOINT_STREAM_Q2..Q7 (a half-updated peer, a corrupt frame that
             * still happened to pass CRC) is dropped rather than guessed at. */
            if ((command.header.stream_id >= JOINT_STREAM_Q2) &&
                (command.header.stream_id < (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT)))
            {
                joint_channel_queue_command((uint8_t) (command.header.stream_id - JOINT_STREAM_Q2),
                                            &command, p_dest_mac, p_src_mac, port_number, rx_synced_ns);
            }
            break;
        }

        case JOINT_MSG_COMMAND_BATCH:
        {
            if (JOINT_ROLE_RESPONDER != s_active_role) { return; }

            uint8_t count = header.joint_id;        /* number of entries */
            uint16_t off  = (uint16_t) (payload_offset + sizeof(joint_header_t));

            for (uint8_t i = 0U; i < count; i++, off = (uint16_t) (off + sizeof(joint_command_t)))
            {
                joint_command_t command;

                if (frame_len < (off + sizeof(command))) { return; }
                memcpy(&command, &p_frame[off], sizeof(command));
                if (command.header.joint_id != s_own_id) { continue; }
                if ((command.header.stream_id >= JOINT_STREAM_Q2) &&
                    (command.header.stream_id < (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT)))
                {
                    /* Broadcast on the wire; for the entry's own checks it is addressed to this port's MAC. */
                    joint_channel_queue_command((uint8_t) (command.header.stream_id - JOINT_STREAM_Q2), &command,
                                                joint_mac_for_port(port_number), p_src_mac, port_number, rx_synced_ns);
                }
                break;
            }
            break;
        }

        case JOINT_MSG_FEEDBACK:
        {
            joint_feedback_t feedback;
            if (JOINT_ROLE_CONTROLLER != s_active_role)          { return; }
            if (frame_len < (payload_offset + sizeof(feedback))) { return; }
            memcpy(&feedback, &p_frame[payload_offset], sizeof(feedback));
            if ((feedback.header.stream_id >= JOINT_STREAM_Q2) &&
                (feedback.header.stream_id < (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT)))
            {
                joint_channel_handle_feedback((uint8_t) (feedback.header.stream_id - JOINT_STREAM_Q2),
                                              &feedback, p_src_mac, rx_synced_ns);
            }
            break;
        }

        default:
            break;
    }
}

/**********************************************************************************************************************
 * Task
 *********************************************************************************************************************/

/* Latch the role once, at startup: an override from the console wins,
 * otherwise wait for BMCA to settle rather than guessing. */
static void joint_latch_role(void)
{
    if (JOINT_ROLE_AUTO != s_requested_role)
    {
        s_active_role = s_requested_role;
        SEGGER_RTT_printf(0, "[joint] role=%s (console override)\r\n",
                          (JOINT_ROLE_CONTROLLER == s_active_role) ? "controller" : "responder");
        return;
    }

    joint_role_t role = JOINT_ROLE_AUTO;
    while (JOINT_ROLE_AUTO == role)
    {
        if (gptp_is_ready())
        {
            role = joint_role_from_bmca();
        }
        if (JOINT_ROLE_AUTO == role)
        {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    s_active_role = role;
    SEGGER_RTT_printf(0, "[joint] role=%s (from gPTP BMCA)\r\n",
                      (JOINT_ROLE_CONTROLLER == s_active_role) ? "controller" : "responder");
}

/* Send gate. While a gPTP election is going on -- or has just finished -- the other boards are still restarting their
 * Joint (about 3 s, see AUTO_ROLE_FOLLOW_MS in app_feature_registry.c) and the clocks are re-converging, so commands
 * sent then get no feedback or a late one. The controller therefore stops sending the moment the election result
 * changes (port states or grandmaster identity) and starts again only after the result has stayed the same for
 * JOINT_SEND_STABLE_MS. Responders see 5 ms of silence and go to their safe state, which is the intended behaviour.
 * A console role override ("joint role ...") bypasses the gate. DTCM, not .bss: see the s_channel block comment. */
#define JOINT_SEND_STABLE_MS   (10000U)

static uint32_t s_gate_sig BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_gate_since_ms BSP_PLACE_IN_SECTION(".stcm");
static bool     s_gate_init BSP_PLACE_IN_SECTION(".stcm");
static bool     s_send_paused BSP_PLACE_IN_SECTION(".stcm");
static bool     s_gate_opened_now BSP_PLACE_IN_SECTION(".stcm");    /* set on the closed -> open edge, consumed by the cycle */

/* Start-up probes. After the gate opens, the first JOINT_WARMUP_PROBES batch frames go out JOINT_WARMUP_SPACING_CYCLES
 * apart instead of every cycle. The first frame of each direction through a bridge is relayed by its CPU (it teaches the
 * cut-through rule), which takes a few hundred us; with a command every millisecond that frame, and the FEEDBACKs of the
 * boards behind it, arrive a whole cycle late. Spaced out, the probes teach every bridge both rules while no other
 * command is in flight, so the real 1 kHz traffic only meets rules that are already armed. The spacing stays under
 * JOINT_SAFE_TIMEOUT_DEFAULT_MS so the responders do not enter their safe state between two probes. */
#define JOINT_WARMUP_PROBES          (12U)
#define JOINT_WARMUP_SPACING_CYCLES  (4U)
#define JOINT_WARMUP_ASSIGN_CYCLES   (3U)       /* quiet cycles after the ASSIGN frames, so every board has its slot */
static uint8_t  s_warmup_probes BSP_PLACE_IN_SECTION(".stcm");
static uint8_t  s_warmup_wait BSP_PLACE_IN_SECTION(".stcm");

static uint32_t joint_election_signature(void)
{
    uint32_t sig = ((uint32_t) g_domains[0].selected_state[0] << 8) | (uint32_t) g_domains[0].selected_state[1];

    for (uint8_t i = 0U; i < 8U; i++)
    {
        sig = (sig * 31U) + g_master_selection[0].gm_priority.system_identity.clock_identity.element[i];
    }
    return sig;
}

static bool joint_send_gate_open(void)
{
    if (JOINT_ROLE_AUTO != s_requested_role)
    {
        s_send_paused = false;
        return true;
    }

    uint32_t now = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ) | 1U;
    uint32_t sig = gptp_is_ready() ? joint_election_signature() : 0U;
    bool     open;

    if ((!s_gate_init) || (sig != s_gate_sig))
    {
        s_gate_init     = true;
        s_gate_sig      = sig;
        s_gate_since_ms = now;
    }

    open = (0U != sig) && ((now - s_gate_since_ms) >= JOINT_SEND_STABLE_MS) &&
           (JOINT_ROLE_CONTROLLER == joint_role_from_bmca());

    if ((!open) && (!s_send_paused))
    {
        s_send_paused = true;
        SEGGER_RTT_printf(0, "[joint] gPTP election not stable -- commands paused\r\n");
    }
    else if (open && s_send_paused)
    {
        s_send_paused     = false;
        s_gate_opened_now = true;
        joint_feature_stats_rewarm();
        SEGGER_RTT_printf(0, "[joint] gPTP election stable for %u ms -- commands resumed\r\n", JOINT_SEND_STABLE_MS);
    }
    return open;
}

/* Forget every slot and start the table again from the ANNOUNCEs collected while the gate was closed. The slots, ports,
 * hop counts and node kinds were learned in an earlier election: after a new one the boards may sit on other ports and
 * at other distances, and a stale table sends commands to the wrong port or one by one instead of in a batch. */
static void joint_slots_reset(void)
{
    taskENTER_CRITICAL();
    memset(s_joints, 0, sizeof(s_joints));
    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
        {
            joint_channel_t * ch = &s_channel[q][j];

            memset(&ch->stats, 0, sizeof(ch->stats));
            ch->command_valid     = false;
            ch->feedback_valid    = false;
            ch->awaiting_feedback = false;
            ch->ow_last_us        = 0U;
            ch->ow_max_us         = 0U;
            ch->pend = false;   ch->n_late_cpu = 0U;   ch->n_late_net = 0U;
            ch->err_seen          = 0U;
            ch->dbg_stale_early   = 0U;
            ch->dbg_stale_late    = 0U;
        }
    }
    if (NULL != s_rt)
    {
        memset(s_rt->warm_base_sent, 0, sizeof(s_rt->warm_base_sent));
        memset(s_rt->tx_phase_max_ns, 0, sizeof(s_rt->tx_phase_max_ns));
        memset(s_rt->tx_phase_sum_us, 0, sizeof(s_rt->tx_phase_sum_us));
        memset(s_rt->tx_phase_n, 0, sizeof(s_rt->tx_phase_n));
        memset(s_rt->tx_phase_over, 0, sizeof(s_rt->tx_phase_over));
    }
    taskEXIT_CRITICAL();
}

static void joint_controller_cycle(uint32_t cycle_count)
{
    /* Hand out slots. With the role from gPTP (the normal case) nothing is assigned while the send gate is closed: the
     * ANNOUNCEs of the boards, with the hop count they have after the election, wait in the queue (deduplicated by
     * UID). The cycle the gate opens, the table is rebuilt from them, nearest board first, so j0 is next to the
     * controller and the last slot is the far end, whatever the table held before the last election. A board that
     * appears later takes the next free slot. A console role override has no gate: it keeps the fixed discovery
     * window. */
    bool auto_gate = (JOINT_ROLE_AUTO == s_requested_role);

    if (!auto_gate)
    {
        if (cycle_count < JOINT_DISCOVERY_CYCLES) { return; }

        joint_process_announces(cycle_count == JOINT_DISCOVERY_CYCLES);
    }

    if (!joint_send_gate_open()) { return; }

    if (auto_gate)
    {
        if (s_gate_opened_now)
        {
            s_gate_opened_now = false;
            joint_slots_reset();
            joint_process_announces(true);
            s_warmup_probes = JOINT_WARMUP_PROBES;
            s_warmup_wait   = JOINT_WARMUP_ASSIGN_CYCLES;
        }
        else
        {
            joint_process_announces(false);
        }
    }

    /* Start-up probes, see JOINT_WARMUP_PROBES. */
    if (s_warmup_wait > 0U)
    {
        s_warmup_wait--;
        return;
    }
    if (s_warmup_probes > 0U)
    {
        s_warmup_probes--;
        s_warmup_wait = JOINT_WARMUP_SPACING_CYCLES - 1U;
    }

    /* JOINT_TARGET_END (the default) sends the built-in setpoint to the far
     * end of the chain, so the demo exercises every hop rather than stopping
     * at the first bridge; with no end node discovered (e.g. a two-board rig,
     * or a chain whose far end is not reachable yet) it falls back to
     * commanding everything, so the feature is never silent. "joint target"
     * overrides this. A slot with an explicitly submitted command is always
     * sent regardless. */
    bool have_end_node = false;
    for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
    {
        if (s_joints[j].in_use && (JOINT_NODE_END == s_joints[j].node_kind))
        {
            have_end_node = true;
            break;
        }
    }

    /* Farthest board first. The commands of one cycle go out one after another (about 62 us apart), and a board's
     * FEEDBACK has to be back at the controller before the RT window closes (TAS_RT_WINDOW_END_NS). The slot sent
     * last has the least time, so it must be the one with the shortest round trip. Slot numbers say nothing about
     * distance (they follow the order the boards announced themselves), so the order comes from the best round
     * trip each slot has measured: longest first. Slots not measured yet (0) come last, in slot order. Measured on
     * 5 boards: the last slot (sent at 680 us, up to 749) lost 0.15 % of its transactions; the same slot sent alone,
     * at 418 us, lost none in 110 000. */
    uint8_t order[JOINT_FEATURE_MAX_JOINTS];
    uint8_t order_n = 0U;

    for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
    {
        if (!s_joints[j].in_use) { continue; }

        uint32_t key = s_channel[JOINT_CT_STREAM - JOINT_STREAM_Q2][j].stats.min_cmd_to_feedback_latency_us;
        uint8_t  pos = order_n++;

        while ((pos > 0U) &&
               (s_channel[JOINT_CT_STREAM - JOINT_STREAM_Q2][order[pos - 1U]].stats.min_cmd_to_feedback_latency_us < key))
        {
            order[pos] = order[pos - 1U];
            pos--;
        }
        order[pos] = j;
    }

    uint8_t batch_slots[JOINT_BATCH_MAX + 1U];
    uint8_t batch_n = 0U;
    uint8_t batch_q = (uint8_t) (JOINT_CT_STREAM - JOINT_STREAM_Q2);
    bool    batch_collect = (!s_batch_off) && s_channel_enabled[batch_q];

    for (uint8_t n = 0U; n < order_n; n++)
    {
        uint8_t               j  = order[n];
        joint_state_t const *jt = &s_joints[j];
        bool                  default_wants_it;
        bool                  any_channel_has_command = false;

        if (JOINT_TARGET_ALL == s_default_target)
        {
            default_wants_it = true;
        }
        else if (JOINT_TARGET_END == s_default_target)
        {
            default_wants_it = (!have_end_node) || (JOINT_NODE_END == jt->node_kind);
        }
        else
        {
            default_wants_it = (j == s_default_target);
        }

        /* An explicit joint_feature_submit_command() on ANY of the six
         * channels for this slot keeps it visited every cycle, the same way
         * a single channel's command_valid used to -- not just the default
         * target's channel. */
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            if (s_channel[q][j].command_valid) { any_channel_has_command = true; break; }
        }

        if (!(any_channel_has_command || default_wants_it)) { continue; }

        /* modify 2026-09-27: every ENABLED channel ticked here, uniformly --
         * Q2 is queue_index 0, not a separate call ahead of a Q3-Q7 loop. Each
         * channel targets the SAME slot j this iteration is on, so all
         * enabled channels contend at every node the rig actually uses, every
         * cycle (the reason this loop exists in the first place, see the
         * file header and s_channel's block comment). s_channel_enabled[]
         * defaults all-true (joint_feature_start()); a disabled channel is
         * skipped entirely -- no command sent, no miss/stats movement, as if
         * that channel did not exist for this cycle. */
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            if (!s_channel_enabled[q]) { continue; }

            if (batch_collect && (q == batch_q) && (batch_n <= JOINT_BATCH_MAX))
            {
                batch_slots[batch_n++] = j;     /* sent together below */
                continue;
            }
            joint_channel_tick(q, j);
        }
    }

    if (batch_n > 0U)
    {
        if (joint_batch_possible(batch_q, batch_slots, batch_n))
        {
            for (uint8_t i = 0U; i < batch_n; i++) { joint_channel_tick_pre(batch_q, batch_slots[i]); }
            bool sent = joint_send_batch(batch_q, batch_slots, batch_n);
            for (uint8_t i = 0U; i < batch_n; i++) { joint_channel_tick_post(batch_q, batch_slots[i], sent); }
        }
        else
        {
            for (uint8_t i = 0U; i < batch_n; i++) { joint_channel_tick(batch_q, batch_slots[i]); }
        }
    }
}

static void joint_responder_cycle(void)
{
    static TickType_t s_last_announce_tick;
    static TickType_t s_last_command_tick;

    joint_command_mailbox_t mailbox[JOINT_QUEUE_COUNT]      = {0};
    bool                    have_command[JOINT_QUEUE_COUNT] = {false};

    /* A notification keeps feedback latency short; the timeout keeps the
     * announce/stats cadence running when there is no traffic. The wait is cut into 10 ms slices so the
     * cut-through rules are dropped within 10 ms of a link or BMCA change, however quiet the traffic. */
    joint_ct_topology_poll();
    (void) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(joint_responder_wait_ms()));

    taskENTER_CRITICAL();
    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        if (s_channel_pending[q])
        {
            mailbox[q]           = s_channel_mailbox[q];
            s_channel_pending[q] = false;
            have_command[q]      = true;
        }
    }
    taskEXIT_CRITICAL();

    /* Announce-timeout tracking follows any channel's traffic, not just
     * Q2's -- a controller that only ever talks to this board on, say, Q5
     * should keep this board from re-announcing as if the controller had
     * gone quiet. */
    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        if (have_command[q])
        {
            s_last_command_tick = xTaskGetTickCount();
            joint_channel_send_feedback(q, &mailbox[q]);
            joint_rt_command_done(q, &mailbox[q].command);
        }
    }

    joint_safe_state_check();

    /* Announce while unassigned, and again if the controller has gone quiet
     * (it may have rebooted and lost its slot table). Discovery itself stays
     * outside the per-channel loop above -- one slot table shared by all six
     * channels, not one ANNOUNCE/ASSIGN cycle per channel. */
    TickType_t now_tick      = xTaskGetTickCount();
    bool       need_announce = (JOINT_ID_UNASSIGNED == s_own_id) ||
                               ((now_tick - s_last_command_tick) > pdMS_TO_TICKS(JOINT_COMMAND_TIMEOUT_MS));

    if (need_announce && ((now_tick - s_last_announce_tick) >= pdMS_TO_TICKS(JOINT_ANNOUNCE_PERIOD_MS)))
    {
        s_last_announce_tick = now_tick;
        joint_send_announce();
    }
}

static void joint_task_entry(void *pvParameters)
{
    (void) pvParameters;

    joint_load_own_uid();
    joint_latch_role();
    (void) joint_timer_open();        /* GPT0; without it the cadence and the apply instant fall back to the tick */

    /* Stats start fresh on every enable; discovered slots and submitted
     * commands deliberately survive, so "joint send" before "enable joint"
     * still does what it looks like it does -- for every channel now, not
     * just Q2, hence the field-by-field reset below rather than a blanket
     * memset(&s_channel, 0, ...): that would also wipe command/command_valid/
     * feedback/feedback_valid, breaking the guarantee for all six instead of
     * upholding it. */
    if (JOINT_ROLE_CONTROLLER == s_active_role)
    {
        s_rx_seq = 0U;

        /* Fresh "enable joint"/"enable all" -- default to the cut-through stream only.
         * "enable joint qN ..." (joint_feature_set_active_queues(), terminal_thread_entry.c)
         * narrows/widens this at runtime; this default is just the boot-time starting
         * point. Not per-slot: the mask is per-channel only. */
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            s_channel_enabled[q] = ((JOINT_CT_STREAM - JOINT_STREAM_Q2) == q);
        }

        for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
        {
            for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
            {
                joint_channel_t *ch = &s_channel[q][j];

                memset(&ch->stats, 0, sizeof(ch->stats));
                ch->dbg_stale_early   = 0U;
                ch->dbg_stale_late    = 0U;
                ch->awaiting_feedback = false;
                ch->ow_last_us        = 0U;
                ch->ow_max_us         = 0U;
                ch->pend = false;   ch->n_late_cpu = 0U;   ch->n_late_net = 0U;
                ch->rx_phase_ns       = 0U;
                ch->err_seen          = 0U;   /* else the first print reports errors that are gone */
                ch->rx_seq            = 0U;
                ch->rx_abs_ns         = 0U;
            }
        }

        if (NULL != s_rt)
        {
            memset(s_rt->tx_phase_max_ns, 0, sizeof(s_rt->tx_phase_max_ns));
            memset(s_rt->tx_phase_sum_us, 0, sizeof(s_rt->tx_phase_sum_us));
            memset(s_rt->tx_phase_n, 0, sizeof(s_rt->tx_phase_n));
            memset(s_rt->tx_phase_over, 0, sizeof(s_rt->tx_phase_over));
            memset(s_rt->live_ms, 0, sizeof(s_rt->live_ms));
            memset(s_rt->warm_base_sent, 0, sizeof(s_rt->warm_base_sent));
            memset(s_rt->warm, 0, sizeof(s_rt->warm));
        }
    }
    else
    {
        memset(&s_responder_stats, 0, sizeof(s_responder_stats));
        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            memset(&s_channel_responder_stats[q], 0, sizeof(s_channel_responder_stats[q]));
            s_channel_pending[q] = false;

            if (NULL != s_rt)
            {
                /* A fresh enable is not a command loss: forget what the previous run saw. */
                s_rt->last_cmd_tick[q] = 0U;
                s_rt->cmd_gap[q]       = 0U;
                s_rt->cmd_gap_valid[q] = false;
                s_rt->safe[q]          = false;
                s_rt->fault_report[q]  = 0U;
                s_rt->apply_count      = 0U;
                s_rt->apply_late_count = 0U;
                s_rt->apply_early_count = 0U;
                memset(s_rt->apply_hist, 0, sizeof(s_rt->apply_hist));
                memset(s_rt->apply_tail_ms, 0, sizeof(s_rt->apply_tail_ms));
                s_rt->apply_tail_total = 0U;
                s_rt->apply_err_min_ns = INT32_MAX;
                s_rt->apply_err_max_ns = INT32_MIN;
                s_rt->rx_lat_min_us    = UINT32_MAX;
                s_rt->rx_lat_max_us    = 0U;
            }
        }
    }

    uint32_t   cycle_count = 0U;
    TickType_t last_wake   = xTaskGetTickCount();     /* controller period base */
    TickType_t last_stats  = last_wake;               /* responder print base (its cycles are not a time base) */

    while (1)
    {
        cycle_count++;

        if (JOINT_ROLE_CONTROLLER == s_active_role)
        {
            /* Released by the GPT0 timer at a fixed phase of the TAS cycle (joint_pace_wait()), or, with pacing
             * off or the timer unavailable, by the tick below. */
            bool paced = joint_pace_wait(&last_wake);

            s_ctl_prev_entry_ph_us = s_ctl_entry_ph_us;
            s_ctl_entry_ph_us      = (uint16_t) (((joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS) % JOINT_TAS_CYCLE_NS) / 1000U);
            joint_controller_cycle(cycle_count);
            s_ctl_prev_exit_ph_us  = (uint16_t) (((joint_get_gptp_time_ns() % JOINT_ONE_SECOND_NS) % JOINT_TAS_CYCLE_NS) / 1000U);

            if ((0U == (cycle_count % JOINT_STATS_PERIOD_CYCLES)) && !dash_is_screen())
            {
                joint_print_controller_stats();
                joint_print_frame_preemption();
            }

            /* Fixed period from the previous wake-up, not from now: the time a cycle takes (alignment spin,
             * TX of every slot) must not stretch the 1 ms. */
            if (!paced)
            {
                vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(JOINT_CYCLE_PERIOD_MS));
            }
        }
        else
        {
            joint_responder_cycle();

            if ((xTaskGetTickCount() - last_stats) >= pdMS_TO_TICKS(JOINT_STATS_PERIOD_MS))
            {
                last_stats = xTaskGetTickCount();
                if (!dash_is_screen()) { joint_print_responder_stats(); }
            }
        }
    }
}

/**********************************************************************************************************************
 * Status screen (dashboard.h)
 *********************************************************************************************************************/

/* Apply error above this is shown as CHECK (yellow). A display guide, not a specification. */
#define JOINT_DASH_APPLY_OK_NS    (5000)

static void joint_dash_controller(void)
{
    bool          any_end = false;
    bool          head    = false;
    uint32_t      late_cpu = 0U;
    uint32_t      late_net = 0U;
    joint_stats_t end_st  = { 0 };
    uint8_t       end_j   = 0U;
    uint8_t       end_q   = 0U;

    /* One row per board, in slot order: the delay from the moment the controller queued the command to the moment its
     * feedback was received (same clock, 1 us steps). The far end board is marked and also gives the totals below. */
    for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
    {
        if (!s_joints[j].in_use) { continue; }

        bool is_end = (JOINT_NODE_END == s_joints[j].node_kind);

        for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
        {
            joint_stats_t st;
            uint32_t      ow_last;
            uint32_t      ow_max;

            taskENTER_CRITICAL();
            st      = s_channel[q][j].stats;
            ow_last = s_channel[q][j].ow_last_us;
            ow_max  = s_channel[q][j].ow_max_us;
            taskEXIT_CRITICAL();

            if (0U == st.cmd_sent_count) { continue; }

            late_cpu += s_channel[q][j].n_late_cpu;
            late_net += s_channel[q][j].n_late_net;

            uint32_t errors  = st.feedback_crc_error_count + st.feedback_stale_count + st.feedback_deadline_miss_count;
            bool     warm    = (NULL == s_rt) || s_rt->warm[q][j];
            bool     rt_good = (0U != st.feedback_count) && (0U == errors) && (0U == st.feedback_miss_count) &&
                               (st.max_cmd_to_feedback_latency_us < JOINT_RT_DEADLINE_US);

            if (!head)
            {
                dash_line(DASH_HEAD "JOINT" DASH_OFF "   CONTROLLER -> every board, stream Q%u      bridges forward by: %s      times in us",
                          (unsigned) JOINT_QUEUE_STREAM_ID(q),
                          joint_feature_get_cutthrough_enabled() ? "hardware cut-through" : "CPU relay (cut-through off)");
                dash_line("        one-way    = COMMAND leaves the GM -> COMMAND reaches that board");
                dash_line("        round trip = COMMAND leaves the GM -> that board's FEEDBACK is back at the GM");
                dash_line("        lost = no FEEDBACK reached the GM before the next COMMAND (hardware time stamp)     errors = bad CRC, FEEDBACK after the next COMMAND, round trip over the limit");
                dash_line("        board                one-way           round trip");
                dash_line("        (hops from GM)         now  worst        now   best  worst   lost  errors");
                head = true;
            }

            char ow_now_txt[8];
            char ow_max_txt[8];

            joint_fmt_us(ow_now_txt, sizeof(ow_now_txt), ow_last);
            joint_fmt_us(ow_max_txt, sizeof(ow_max_txt), ow_max);
            dash_line("        j%u  hop %-2u %-8s  %s  %s      %5lu  %5lu  %5lu  %5lu  %6lu %s", j, (unsigned) s_joints[j].hops,
                      is_end ? "far end" : "", ow_now_txt, ow_max_txt,
                      (unsigned long) st.last_cmd_to_feedback_latency_us,
                      (unsigned long) st.min_cmd_to_feedback_latency_us,
                      (unsigned long) st.max_cmd_to_feedback_latency_us,
                      (unsigned long) st.feedback_miss_count, (unsigned long) errors,
                      warm ? (rt_good ? DASH_S_OK : DASH_S_BAD) : (DASH_WARN "settling" DASH_OFF));

            if (is_end)
            {
                any_end = true;
                end_st  = st;
                end_j   = j;
                end_q   = q;
            }
        }
    }

    if (any_end)
    {
        bool in_win = (0 == strcmp(joint_window_verdict(end_st.last_enqueue_phase_ns), "TX_OK"));

        dash_line("        COMMANDs sent %lu   FEEDBACKs received %lu   (round trip limit %u us)",
                  (unsigned long) (end_st.cmd_sent_count - ((NULL != s_rt) ? s_rt->warm_base_sent[end_q][end_j] : 0U)),
                  (unsigned long) end_st.feedback_count,
                  (unsigned) JOINT_RT_DEADLINE_US);
        dash_line("        CPU-late %lu (FEEDBACK reached the GM in time, its CPU handled it after the next COMMAND; not counted in lost / errors)   network-late %lu (counted)",
                  (unsigned long) late_cpu, (unsigned long) late_net);
        if (dash_detail() || !in_win)
        {
            dash_line("        COMMAND sent %lu.%01lu us into the 1000 us cycle  (Joint window %lu-%lu us)   %s",
                      (unsigned long) (end_st.last_enqueue_phase_ns / 1000U),
                      (unsigned long) ((end_st.last_enqueue_phase_ns % 1000U) / 100U),
                      (unsigned long) (TAS_RT_WINDOW_START_NS / 1000U), (unsigned long) (TAS_RT_WINDOW_END_NS / 1000U),
                      in_win ? DASH_S_OK : DASH_S_BAD);
        }
    }

    if (s_send_paused)
    {
        dash_line("        send         " DASH_WARN "PAUSED" DASH_OFF " -- gPTP election not stable, resumes after %u ms without change",
                  JOINT_SEND_STABLE_MS);
    }

    if (!any_end)
    {
        dash_line(DASH_HEAD "JOINT" DASH_OFF "   CONTROLLER   waiting for an end board to answer");
    }

    if ((NULL != s_rt) && dash_detail())
    {
        for (uint8_t j = 0U; j < JOINT_FEATURE_MAX_JOINTS; j++)
        {
            if ((!s_joints[j].in_use) || (0U == s_rt->tx_phase_n[j])) { continue; }
            dash_line("        send phase j%u  avg %lu  max %lu us into the cycle   later apply boundary: %lu of %lu",
                      j, (unsigned long) (s_rt->tx_phase_sum_us[j] / s_rt->tx_phase_n[j]),
                      (unsigned long) (s_rt->tx_phase_max_ns[j] / 1000U),
                      (unsigned long) s_rt->tx_phase_over[j], (unsigned long) s_rt->tx_phase_n[j]);
        }
    }

    if (0U != s_late_log_n)
    {
        uint32_t total = s_late_log_n;
        uint32_t show  = dash_detail() ? JOINT_LATE_LOG_N : 6U;
        uint32_t avail = (total < JOINT_LATE_LOG_N) ? total : JOINT_LATE_LOG_N;

        if (show > avail) { show = avail; }
        dash_line("        late replies %lu so far (handled after the next COMMAND was already sent), the last %lu (time since boot; us = position in the 1000 us cycle):",
                  (unsigned long) total, (unsigned long) show);
        for (uint32_t i = total - show; i < total; i++)
        {
            const joint_late_rec_t * r = &s_late_log[i % JOINT_LATE_LOG_N];
            uint32_t sec = r->tick_ms / 1000U;

            dash_line("          %02lu:%02lu:%02lu.%03lu  j%u  %s  answers a COMMAND %u cycle(s) old  | arrived at %u us, handled at %u us  | COMMANDs sent at %u us (newest), %u us (previous)  | controller task: started %u us, previous cycle %u-%u us",
                      (unsigned long) (sec / 3600U), (unsigned long) ((sec / 60U) % 60U), (unsigned long) (sec % 60U),
                      (unsigned long) (r->tick_ms % 1000U), (unsigned) r->slot, r->cpu ? "CPU-late" : "network-late", (unsigned) r->cycles_late,
                      (unsigned) r->rx_ph_us, (unsigned) r->handled_ph_us, (unsigned) r->sent_ph_us, (unsigned) r->prev_sent_ph_us,
                      (unsigned) r->entry_ph_us, (unsigned) r->prev_entry_ph_us, (unsigned) r->prev_exit_ph_us);
        }
    }

    if ((NULL != s_rt) && (dash_detail() || (0U != s_rt->pace_timeout_count) || (!s_rt->pace_on)))
    {
        dash_line("        timer        %s, fired %lu, missed %lu",
                  (s_rt->pace_on && s_rt->timer_open) ? "on" : "off",
                  (unsigned long) s_rt->pace_fire_count, (unsigned long) s_rt->pace_timeout_count);
    }
}

static void joint_dash_responder(void)
{
    if (JOINT_ID_UNASSIGNED == s_own_id)
    {
        dash_line(DASH_HEAD "JOINT" DASH_OFF "   RESPONDER   waiting for the controller to give this board a slot");
        return;
    }

    bool shown = false;

    if (dash_detail()) { dash_line(DASH_HEAD "JOINT" DASH_OFF "   RESPONDER j%u", s_own_id); }

    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        if (0U == s_channel_responder_stats[q].cmd_received_count) { continue; }

        uint32_t gaps   = (NULL != s_rt) ? s_rt->cmd_gap[q] : 0U;
        bool     crc_ok = (0U == s_channel_responder_stats[q].crc_error_count) && (0U == gaps);

        if (dash_detail())
        {
            dash_line("        frames       received %lu   replied %lu   never arrived %lu   CRC errors %lu   %s",
                      (unsigned long) s_channel_responder_stats[q].cmd_received_count,
                      (unsigned long) s_channel_responder_stats[q].feedback_sent_count,
                      (unsigned long) gaps,
                      (unsigned long) s_channel_responder_stats[q].crc_error_count,
                      crc_ok ? DASH_S_OK : DASH_S_BAD);
        }
        else
        {
            dash_line(DASH_HEAD "JOINT" DASH_OFF "   RESPONDER j%u   received %lu   replied %lu   never arrived %lu   CRC errors %lu   %s",
                      s_own_id,
                      (unsigned long) s_channel_responder_stats[q].cmd_received_count,
                      (unsigned long) s_channel_responder_stats[q].feedback_sent_count,
                      (unsigned long) gaps,
                      (unsigned long) s_channel_responder_stats[q].crc_error_count,
                      crc_ok ? DASH_S_OK : DASH_S_BAD);
        }
        shown = true;
        if ((NULL != s_rt) && (UINT32_MAX != s_rt->rx_lat_min_us))
        {
            dash_line("        one-way      GM sent the COMMAND -> it reached this board: %lu us   (best %lu, worst %lu)",
                      (unsigned long) s_channel_responder_stats[q].last_gm_rx_latency_us,
                      (unsigned long) s_rt->rx_lat_min_us, (unsigned long) s_rt->rx_lat_max_us);
        }
        if (!dash_detail()) { continue; }

        /* Only where it means something: a bridge forwarding in hardware (armed) or relaying through its CPU
         * (cut-through off). On an end board, or while cut-through is waiting for its first frame, it is noise. */
        if ((0U != s_relay_stats[q].relay_count) &&
            (joint_feature_get_cutthrough_active() || !joint_feature_get_cutthrough_enabled()))
        {
            dash_line("        %-12s COMMAND arrived %lu us after the GM sent it; this CPU then needed %lu us to pass it on",
                      joint_feature_get_cutthrough_active() ? "cpu copy" : "cpu relay",
                      (unsigned long) s_relay_stats[q].gm_to_here_us, (unsigned long) s_relay_stats[q].relay_submit_us);
        }
    }

    if (!shown && !dash_detail())
    {
        dash_line(DASH_HEAD "JOINT" DASH_OFF "   RESPONDER j%u   waiting for commands", s_own_id);
    }

    if (0U != s_slow_log_n)
    {
        uint32_t total = s_slow_log_n;
        uint32_t avail = (total < JOINT_SLOW_LOG_N) ? total : JOINT_SLOW_LOG_N;
        uint32_t show  = dash_detail() ? avail : ((avail < 4U) ? avail : 4U);

        dash_line("        slow replies %lu so far (this board's reply left more than %u us after the COMMAND arrived), the last %lu (us = position in the 1000 us cycle):",
                  (unsigned long) total, (unsigned) JOINT_SLOW_HOLD_US, (unsigned long) show);
        for (uint32_t i = total - show; i < total; i++)
        {
            const joint_slow_rec_t * r = &s_slow_log[i % JOINT_SLOW_LOG_N];
            uint32_t sec = r->tick_ms / 1000U;

            dash_line("          %02lu:%02lu:%02lu.%03lu  Q%u  COMMAND arrived at %u us, reply left at %u us, held %u us",
                      (unsigned long) (sec / 3600U), (unsigned long) ((sec / 60U) % 60U), (unsigned long) (sec % 60U),
                      (unsigned long) (r->tick_ms % 1000U), (unsigned) r->q, (unsigned) r->cmd_rx_ph_us,
                      (unsigned) r->tx_ph_us, (unsigned) r->hold_us);
        }
    }

    if (NULL != s_rt)
    {
        if (0U != s_rt->safe_timeout_ms)
        {
            bool     safe_now = false;
            uint32_t entries  = 0U;

            for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
            {
                if (s_rt->safe[q]) { safe_now = true; }
                entries += s_rt->safe_entries[q];
            }
            if (dash_detail())
            {
                dash_line("        safe state   %s   (entered %lu; off after %lu ms silence)",
                          safe_now ? (DASH_BAD "SAFE: outputs are off" DASH_OFF) : (DASH_OK "normal" DASH_OFF),
                          (unsigned long) entries, (unsigned long) s_rt->safe_timeout_ms);
            }
            else
            {
                dash_line("        safe state   %s   (entered %lu)",
                          safe_now ? (DASH_BAD "SAFE: outputs are off" DASH_OFF) : (DASH_OK "normal" DASH_OFF),
                          (unsigned long) entries);
            }
        }

#if JOINT_APPLY_ENABLED
        if (0U != s_rt->apply_count)
        {
            char    lo[12];
            char    hi[12];
            int32_t worst = (s_rt->apply_err_max_ns > -s_rt->apply_err_min_ns) ? s_rt->apply_err_max_ns :
                                                                                 -s_rt->apply_err_min_ns;
            bool    good  = (0U == s_rt->apply_late_count) && (0U == s_rt->apply_early_count) &&
                            (worst <= JOINT_DASH_APPLY_OK_NS);

            if (!dash_detail())
            {
                dash_line("        apply sync   error %s to %s us   early %lu   late %lu   %s",
                          dash_us(lo, sizeof(lo), s_rt->apply_err_min_ns), dash_us(hi, sizeof(hi), s_rt->apply_err_max_ns),
                          (unsigned long) s_rt->apply_early_count, (unsigned long) s_rt->apply_late_count,
                          good ? DASH_S_OK : DASH_S_CHECK);
                joint_dash_ct();
                return;
            }
            dash_line("        apply sync   error %s to %s us   of %lu commands",
                      dash_us(lo, sizeof(lo), s_rt->apply_err_min_ns), dash_us(hi, sizeof(hi), s_rt->apply_err_max_ns),
                      (unsigned long) s_rt->apply_count);
            dash_line("                     early %lu   late %lu   %s%s",
                      (unsigned long) s_rt->apply_early_count, (unsigned long) s_rt->apply_late_count,
                      good ? DASH_S_OK : DASH_S_CHECK,
                      ((0U != s_rt->apply_early_count) || (0U != s_rt->apply_late_count)) ?
                      "  (early: overtaken by a newer command; late: came after its instant)" : "");
            dash_line("        spread (us)  <1:%lu  1-2:%lu  2-5:%lu  5-10:%lu  10-20:%lu  >20:%lu",
                      (unsigned long) s_rt->apply_hist[0], (unsigned long) s_rt->apply_hist[1],
                      (unsigned long) s_rt->apply_hist[2], (unsigned long) s_rt->apply_hist[3],
                      (unsigned long) s_rt->apply_hist[4], (unsigned long) s_rt->apply_hist[5]);

            if (0U != s_rt->apply_tail_total)
            {
                /* The three busiest milliseconds of the second among the errors >= 5 us: the same millisecond
                 * over and over means a job that runs once a second; several ms 125 apart, gPTP Sync, and so on. */
                uint16_t top_ms[3]  = {0U, 0U, 0U};
                uint16_t top_cnt[3] = {0U, 0U, 0U};

                for (uint16_t ms = 0U; ms < 1000U; ms++)
                {
                    uint16_t c = s_rt->apply_tail_ms[ms];

                    if (0U == c) { continue; }
                    for (uint8_t k = 0U; k < 3U; k++)
                    {
                        if (c > top_cnt[k])
                        {
                            for (uint8_t m = 2U; m > k; m--) { top_cnt[m] = top_cnt[m - 1U]; top_ms[m] = top_ms[m - 1U]; }
                            top_cnt[k] = c;
                            top_ms[k]  = ms;
                            break;
                        }
                    }
                }
                dash_line("        errors >=5us %lu, most at ms-of-second: %u (x%u)  %u (x%u)  %u (x%u)",
                          (unsigned long) s_rt->apply_tail_total, (unsigned) top_ms[0], (unsigned) top_cnt[0],
                          (unsigned) top_ms[1], (unsigned) top_cnt[1], (unsigned) top_ms[2], (unsigned) top_cnt[2]);
            }
        }
#endif /* JOINT_APPLY_ENABLED */
    }

    joint_dash_ct();
}

void joint_dash(void)
{
    if (JOINT_ROLE_CONTROLLER == s_active_role)
    {
        joint_dash_controller();
    }
    else
    {
        joint_dash_responder();
    }
}

/**********************************************************************************************************************
 * Public API
 *********************************************************************************************************************/

void joint_feature_start(void)
{
    if (NULL != s_joint_task_handle) { return; }        /* already running */

    joint_tune_init_once();
    (void) joint_rt();

#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    /* DTCM is deliberately used for this service's state. Set the build default at runtime once,
     * rather than depending on a .dtcm initializer. A console 'joint ct on/off' issued before
     * start takes precedence. */
    if (!s_ct_policy_initialized)
    {
        s_ct_enabled            = (0U != APP_FEATURE_JOINT_CUTTHROUGH_DEFAULT_ON);
        /* True cut-through (CTDFM=0) by default. It forwarded nothing until the ETHA cut-through
         * descriptor queue was given a depth (EACTDQDC reset value 0 = queue always "full", UM 32.5.1.4)
         * -- see joint_feature_ct_queue_cfg() -- and, with TAS on, the cut-through gate was opened
         * (tas.c). Measured 2026-10-07, BR5 -> BR6 -> BR7, 1000 B frames: gm_latency 72 us cut vs
         * 149 us store-and-forward vs ~900 us CPU relay. "joint ct sf" falls back to CTDFM=1. */
        s_ct_sf                 = false;
        s_ct_policy_initialized = true;
    }
    if (!s_ct_queue_ready)
    {
        joint_feature_ct_queue_cfg(0U, 8U);
    }
#endif

    if (pdPASS != xTaskCreate(joint_task_entry,
                              "joint task",
                              JOINT_TASK_STACK_WORDS,
                              NULL,
                              JOINT_TASK_PRIORITY,
                              &s_joint_task_handle))
    {
        SEGGER_RTT_printf(0, "[joint] task create failed\r\n");
        return;
    }

    /* Register only after task creation: the callback may notify it. */
    app_ether_set_joint_handler(joint_data_frame_handler);
}

void joint_feature_stop(void)
{
    if (NULL == s_joint_task_handle) { return; }        /* already stopped */

#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    /* A stopped service must never leave an MFWD cut-through rule armed -- disarm every rule this
     * feature could have armed (see joint_cutthrough_learn()). */
    joint_ct_disarm_all();      /* the cut-through policy (s_ct_enabled) is kept, so a restart arms again */
#endif

    app_ether_set_joint_handler(NULL);

    joint_timer_close();

    vTaskDelete(s_joint_task_handle);
    s_joint_task_handle = NULL;
}

bool joint_feature_get_stats(uint8_t joint_id, uint8_t stream_id, joint_stats_t *p_stats)
{
    if ((joint_id >= JOINT_FEATURE_MAX_JOINTS) || (NULL == p_stats))       { return false; }
    if ((stream_id < JOINT_STREAM_Q2) || (stream_id >= (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT))) { return false; }

    taskENTER_CRITICAL();
    *p_stats = s_channel[stream_id - JOINT_STREAM_Q2][joint_id].stats;
    taskEXIT_CRITICAL();

    return true;
}

bool joint_feature_get_peer(uint8_t joint_id, joint_peer_info_t *p_peer)
{
    if ((joint_id >= JOINT_FEATURE_MAX_JOINTS) || (NULL == p_peer)) { return false; }

    taskENTER_CRITICAL();
    p_peer->in_use    = s_joints[joint_id].in_use;
    p_peer->assigned  = s_joints[joint_id].assigned;
    p_peer->port      = s_joints[joint_id].port;
    p_peer->node_kind = s_joints[joint_id].node_kind;
    memcpy(p_peer->uid, s_joints[joint_id].uid, JOINT_UID_LEN);
    memcpy(p_peer->mac, s_joints[joint_id].mac, 6U);
    taskEXIT_CRITICAL();

    return p_peer->in_use;
}

uint8_t joint_feature_get_own_id(void)
{
    return s_own_id;
}

void joint_feature_get_own_uid(uint8_t p_uid[JOINT_UID_LEN])
{
    if (NULL == p_uid) { return; }

    /* Callable before the task has run, e.g. straight from the console. */
    if (0 == (s_own_uid[0] | s_own_uid[1] | s_own_uid[2] | s_own_uid[3] |
              s_own_uid[4] | s_own_uid[5] | s_own_uid[6] | s_own_uid[7]))
    {
        joint_load_own_uid();
    }

    memcpy(p_uid, s_own_uid, JOINT_UID_LEN);
}

bool joint_feature_submit_command(uint8_t joint_id, uint8_t stream_id, const joint_command_t *p_command)
{
    if ((joint_id >= JOINT_FEATURE_MAX_JOINTS) || (NULL == p_command))     { return false; }
    if ((stream_id < JOINT_STREAM_Q2) || (stream_id >= (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT))) { return false; }

    joint_channel_t *ch = &s_channel[stream_id - JOINT_STREAM_Q2][joint_id];

    taskENTER_CRITICAL();
    ch->command       = *p_command;
    ch->command_valid = true;
    taskEXIT_CRITICAL();

    return true;
}

bool joint_feature_get_feedback(uint8_t joint_id, uint8_t stream_id, joint_feedback_t *p_feedback)
{
    bool valid;

    if ((joint_id >= JOINT_FEATURE_MAX_JOINTS) || (NULL == p_feedback))    { return false; }
    if ((stream_id < JOINT_STREAM_Q2) || (stream_id >= (JOINT_STREAM_Q2 + JOINT_QUEUE_COUNT))) { return false; }

    joint_channel_t *ch = &s_channel[stream_id - JOINT_STREAM_Q2][joint_id];

    taskENTER_CRITICAL();
    valid = ch->feedback_valid;
    if (valid)
    {
        *p_feedback = ch->feedback;
    }
    taskEXIT_CRITICAL();

    return valid;
}

void joint_feature_set_responder_callback(joint_responder_callback_t p_callback, void *p_context)
{
    taskENTER_CRITICAL();
    s_responder_callback         = p_callback;
    s_responder_callback_context = p_context;
    taskEXIT_CRITICAL();
}

void joint_feature_set_pace(bool enable)
{
    joint_rt_t * p_rt = joint_rt();

    if (NULL != p_rt) { p_rt->pace_on = enable; }
}

bool joint_feature_get_pace(void)
{
    return (NULL != s_rt) && s_rt->pace_on && s_rt->timer_open;
}

void joint_feature_set_apply(bool enable)
{
    joint_rt_t * p_rt = joint_rt();

    if (NULL != p_rt) { p_rt->apply_on = enable; }
}

bool joint_feature_get_apply(void)
{
    return (NULL == s_rt) || s_rt->apply_on;
}

void joint_feature_set_safe_timeout_ms(uint32_t ms)
{
    joint_rt_t * p_rt = joint_rt();

    if (NULL != p_rt) { p_rt->safe_timeout_ms = ms; }
}

uint32_t joint_feature_get_safe_timeout_ms(void)
{
    return (NULL != s_rt) ? s_rt->safe_timeout_ms : JOINT_SAFE_TIMEOUT_DEFAULT_MS;
}

void joint_feature_set_apply_callback(joint_apply_callback_t p_callback, void *p_context)
{
    joint_rt_t * p_rt = joint_rt();

    if (NULL != p_rt)
    {
        taskENTER_CRITICAL();
        p_rt->apply_cb  = p_callback;
        p_rt->apply_ctx = p_context;
        taskEXIT_CRITICAL();
    }
}

void joint_feature_set_ct_streams(uint8_t extra_mask)
{
    s_ct_extra_streams = (uint8_t) (extra_mask & 0x7CU);     /* Q2..Q6 */
}

uint8_t joint_feature_get_ct_streams(void)
{
    return s_ct_extra_streams;
}

void joint_feature_set_tx_align(bool enable)
{
    s_tx_align_off = !enable;
}

bool joint_feature_get_tx_align(void)
{
    return !s_tx_align_off;
}

void joint_feature_set_pace_phase_us(uint32_t us)
{
    s_pace_phase_ns = (us < (JOINT_TAS_CYCLE_NS / 1000U)) ? (us * 1000U) : 0U;
}

uint32_t joint_feature_get_pace_phase_us(void)
{
    return (0U != s_pace_phase_ns) ? (s_pace_phase_ns / 1000U) : (JOINT_PACE_PHASE_NS / 1000U);
}

/* stream_mask bit i (0..JOINT_QUEUE_COUNT-1) is JOINT_STREAM_Q2+i, i.e. bit 0
 * = Q2 .. bit 5 = Q7 -- caller (terminal_thread_entry.c's "enable joint
 * q2 q3 ...") builds it from the same JOINT_QUEUE_STREAM_ID()/queue_index
 * mapping this file already uses everywhere else. Only gates
 * joint_controller_cycle()'s per-channel send loop -- a responder still
 * answers any channel it receives on regardless of this mask, there being
 * nothing to gate on that side (see s_channel_enabled's declaration). */
void joint_feature_set_active_queues(uint8_t stream_mask)
{
    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        s_channel_enabled[q] = (0U != (stream_mask & (1U << q)));
    }
}

uint8_t joint_feature_get_active_queues(void)
{
    uint8_t mask = 0U;

    for (uint8_t q = 0U; q < JOINT_QUEUE_COUNT; q++)
    {
        if (s_channel_enabled[q]) { mask |= (uint8_t) (1U << q); }
    }

    return mask;
}

void joint_feature_set_cutthrough(bool enable)
{
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    taskENTER_CRITICAL();
    joint_ct_disarm_all();  /* CTDV=0 on every rule: immediately inert before state changes. */
    s_ct_enabled            = enable;
    s_ct_policy_initialized = true;
    taskEXIT_CRITICAL();
#else
    (void) enable;
#endif
}

void joint_feature_set_ct_store_and_forward(bool store_and_forward)
{
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    taskENTER_CRITICAL();
    joint_ct_disarm_all();      /* rules re-learn with the new CTDFM on the next cut-through-stream relay frame */
    s_ct_sf = store_and_forward;
    taskEXIT_CRITICAL();
#else
    (void) store_and_forward;
#endif
}

/* name: "mt" (CTMT), "opt" (bitmask above) or "len" (padded frame length). Setting mt/opt disarms every rule
 * so the next learned flow re-arms with the new value. */
bool joint_feature_ct_tune(const char * p_name, uint32_t value)
{
    joint_tune_init_once();

    if (0 == strcmp(p_name, "len"))
    {
        if ((value < 60U) || (value > JOINT_MAX_PAYLOAD)) { return false; }
        s_min_frame_len = value;
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
        taskENTER_CRITICAL();
        joint_ct_disarm_all();      /* CTMT follows the frame length, so re-learn */
        taskEXIT_CRITICAL();
#endif
        return true;
    }
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    if (0 == strcmp(p_name, "mt"))
    {
        taskENTER_CRITICAL();
        joint_ct_disarm_all();
        s_ct_mt_ns = value;
        taskEXIT_CRITICAL();
        return true;
    }
    if (0 == strcmp(p_name, "opt"))
    {
        taskENTER_CRITICAL();
        joint_ct_disarm_all();
        s_ct_opt = value;
        taskEXIT_CRITICAL();
        return true;
    }
#endif
    return false;
}

#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
#define JOINT_CT_DUMP_CASE(N)                                                                        \
    SEGGER_RTT_printf(0, "[ct-regs] r%u CTDV=0x%02x CTDFM=0x%x CTMT=%lu CTIPU=%u CTIPV=%u CME=%u EME=%u SPN=%u ET=0x%04x DMA=%04x%08x\r\n", \
                      (unsigned) N, (unsigned) R_MFWD->FWCTTC0##N##_b.CTDV, (unsigned) R_MFWD->FWCTTC0##N##_b.CTDFM, \
                      (unsigned long) R_MFWD->FWCTGC1##N##_b.CTMT, (unsigned) R_MFWD->FWCTTC1##N##_b.CTIPU, \
                      (unsigned) R_MFWD->FWCTTC1##N##_b.CTIPV, (unsigned) R_MFWD->FWCTTC1##N##_b.CTCME, \
                      (unsigned) R_MFWD->FWCTTC1##N##_b.CTEME, (unsigned) R_MFWD->FWCTSC4##N##_b.CTSPN, \
                      (unsigned) R_MFWD->FWCTSC4##N##_b.CTET, (unsigned) R_MFWD->FWCTSC1##N##_b.CTDMAL, \
                      (unsigned) R_MFWD->FWCTSC0##N##_b.CTDMAU);

/* Negotiated line speed per port, as the PHY reports it: 0 none, 1/2 10 H/F, 3/4 100 H/F, 5/6 1000 H/F.
 * Cut-through needs the two ports of a hop to run at the same speed (a slower egress cannot be fed from a
 * faster ingress without buffering the frame, i.e. store-and-forward) -- so this is the first thing to
 * check when a CTDFM=0 rule forwards nothing. Same call r_rmac.c's link handler makes. */
static void joint_print_link_speeds(void)
{
    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        const ether_instance_t       * p_ether = (0U == port) ? &g_ether0 : &g_ether1;
        rmac_extended_cfg_t          * p_rmac  = (rmac_extended_cfg_t *) p_ether->p_cfg->p_extend;
        layer3_switch_extended_cfg_t * p_sw    = (layer3_switch_extended_cfg_t *) p_rmac->p_ether_switch->p_cfg->p_extend;
        ether_phy_instance_t         * p_phy   = (ether_phy_instance_t *) p_sw->p_ether_phy_instances[port];
        uint32_t                       speed   = 0U;
        uint32_t                       lpause  = 0U;
        uint32_t                       ppause  = 0U;

        (void) R_RMAC_PHY_ChipSelect(p_phy->p_ctrl, (uint8_t) port);
        fsp_err_t err = p_phy->p_api->linkPartnerAbilityGet(p_phy->p_ctrl, &speed, &lpause, &ppause);
        SEGGER_RTT_printf(0, "[ct-regs] port%u link speed code=%lu (err=%d)\r\n", (unsigned) port,
                          (unsigned long) speed, (int) err);
    }
}

/* Cut-through descriptor queue (EACTQC/EACTDQDC) is never programmed by the FSP driver and reads 0, so a
 * CTDFM=0 rule has no buffer to cut through. These registers are only writable in ETHA CONFIG mode, so bounce
 * each ETHA port DISABLE -> CONFIG -> write -> DISABLE -> OPERATION (same steps as the driver's open path).
 * Experiment only: the port stops forwarding for a few microseconds while it is out of OPERATION. */
void joint_feature_ct_queue_cfg(uint32_t ctqd, uint32_t ctdqd)
{
    /* UM 32.3.2.10/11: EACTQC must stay 0 on this product (the register only keeps 10 bits anyway), and
     * EACTDQDC.CTDQD is 1..8 deep. */
    s_ct_queue_ready = true;
    for (uint8_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        R_ETHA0_Type * p_etha = (R_ETHA0_Type *) (R_ETHA0_BASE + (0x2000UL * port));

        p_etha->EAMC_b.OPC = 1U;
        while (1U != p_etha->EAMS_b.OPS) { }
        p_etha->EAMC_b.OPC = 2U;
        while (2U != p_etha->EAMS_b.OPS) { }

        p_etha->EACTDQDC = ctdqd & R_ETHA0_EACTDQDC_CTDQD_Msk;
        p_etha->EACTQC   = ctqd & R_ETHA0_EACTQC_CTQD_Msk;

        p_etha->EAMC_b.OPC = 1U;
        while (1U != p_etha->EAMS_b.OPS) { }
        p_etha->EAMC_b.OPC = 3U;
        while (3U != p_etha->EAMS_b.OPS) { }
    }
}

static void joint_print_ct_queue_regs(void)
{
    for (uint8_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        R_ETHA0_Type * p_etha = (R_ETHA0_Type *) (R_ETHA0_BASE + (0x2000UL * port));
        SEGGER_RTT_printf(0, "[ct-regs] etha%u EAMS=%lu EACTQC=%lu EACTDQDC=%lu EACTDQM=%lu EACTDQMLM=%lu\r\n",
                          (unsigned) port, (unsigned long) p_etha->EAMS_b.OPS, (unsigned long) p_etha->EACTQC,
                          (unsigned long) p_etha->EACTDQDC, (unsigned long) p_etha->EACTDQM,
                          (unsigned long) p_etha->EACTDQMLM);
    }
}

/* Error and counter state that tells whether cut-through is dropping frames. Counters are read-and-clear and
 * the status bits are write-1-to-clear, so each "joint ct regs" shows what happened since the previous one.
 *   CTDQOES  ETHA cut-through descriptor queue overflowed (EACTDQDC too small, or the egress is stalled)
 *   TASCTGES the cut-through TAS gate had no time to fetch its next entry
 *   BPOPS    the shared buffer pool ran out of pointers; UM 29.4.2/31: the port may hang and need an
 *            emergency reset, which is why a stalled cut-through egress is dangerous
 *   CTRDN    frames forwarded by TRUE cut-through (CTDFM=0), per ingress port. The manual (UM 30.3.2.8)
 *            calls it "rejected descriptors": it counts the store-and-forward descriptor of a frame that
 *            already left by cut-through, which MFWD then rejects. Wraps at 16 bits.
 *   CTFDN    frames cut-through-rule forwarded in STORE-AND-FORWARD mode only (UM 30.3.2.1): stays 0 in
 *            true cut-through ("joint ct sf" is what raises it) */
/* FWCTRDCNn is read-and-clear and only 16 bits wide, and it is read by two printers (the periodic block and
 * "joint ct regs"), so each read is added to a running total here. Called at least every 5 s, far inside the
 * 65 s the counter takes to wrap at 1 kHz. In DTCM so the .bss layout does not move. */
static uint32_t s_ct_rd_total[2] BSP_PLACE_IN_SECTION(".stcm");

static uint32_t joint_ct_frames_accumulate(uint8_t port)
{
    uint32_t ctrdn = (0U == port) ? R_MFWD->FWCTRDCN0 : R_MFWD->FWCTRDCN1;

    s_ct_rd_total[port] += ctrdn;
    return s_ct_rd_total[port];
}

static void joint_print_ct_errors(void)
{
    for (uint8_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        R_ETHA0_Type * p_etha = (R_ETHA0_Type *) (R_ETHA0_BASE + (0x2000UL * port));
        uint32_t       is1    = p_etha->EAEIS1;
        uint32_t       is2    = p_etha->EAEIS2;
        uint32_t       ctrdn  = joint_ct_frames_accumulate(port);
        uint32_t       ctfdn  = (0U == port) ? R_MFWD->FWCTFDCN0 : R_MFWD->FWCTFDCN1;

        p_etha->EAEIS1 = R_ETHA0_EAEIS1_TASCTGES_Msk;
        p_etha->EAEIS2 = R_ETHA0_EAEIS2_CTDQOES_Msk;
        SEGGER_RTT_printf(0, "[ct-regs] port%u CTDQOES=%u TASCTGES=%u ct_frames(rx)=%lu sf_frames(rx)=%lu\r\n",
                          (unsigned) port, (unsigned) ((is2 & R_ETHA0_EAEIS2_CTDQOES_Msk) ? 1U : 0U),
                          (unsigned) ((is1 & R_ETHA0_EAEIS1_TASCTGES_Msk) ? 1U : 0U),
                          (unsigned long) ctrdn, (unsigned long) ctfdn);
    }

    uint32_t coma_is0 = R_COMA->CAEIS0;
    R_COMA->CAEIS0 = R_COMA_CAEIS0_BPOPS_Msk;
    SEGGER_RTT_printf(0, "[ct-regs] BPOPS=%u\r\n", (unsigned) ((coma_is0 & R_COMA_CAEIS0_BPOPS_Msk) ? 1U : 0U));
}

/* State of the hardware cut-through path, printed with the periodic "[joint] RT frames" block. The "q=7" lines
 * of that block are the CPU's view of stream Q7 (this board's own slot, and the copy of the frames it forwards);
 * the frames that cross this board by cut-through never reach the CPU, so they only show up here: the ETHA
 * cut-through descriptor queue (not an ESWM queue) and the MFWD counter of frames forwarded by true cut-through.
 * Nothing is cleared here (the error bits are sticky until "joint ct regs"). Silent while no rule is armed. */
static void joint_print_ct_summary(void)
{
    uint32_t rules = 0U;

    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        for (uint32_t slot = 0U; slot < JOINT_CT_SLOTS_PER_DIR; slot++)
        {
            if (s_ct_rule_active[port][slot]) { rules++; }
        }
    }

    if (0U == rules) { return; }

    R_ETHA0_Type * p_etha0 = (R_ETHA0_Type *) R_ETHA0_BASE;
    R_ETHA0_Type * p_etha1 = (R_ETHA0_Type *) (R_ETHA0_BASE + 0x2000UL);

    SEGGER_RTT_printf(0, "ct-queue (ETHA) depth=%lu  p0 used/max=%lu/%lu ovf=%u  p1 used/max=%lu/%lu ovf=%u\r\n",
                      (unsigned long) p_etha0->EACTDQDC,
                      (unsigned long) p_etha0->EACTDQM, (unsigned long) p_etha0->EACTDQMLM,
                      (unsigned) ((p_etha0->EAEIS2 & R_ETHA0_EAEIS2_CTDQOES_Msk) ? 1U : 0U),
                      (unsigned long) p_etha1->EACTDQM, (unsigned long) p_etha1->EACTDQMLM,
                      (unsigned) ((p_etha1->EAEIS2 & R_ETHA0_EAEIS2_CTDQOES_Msk) ? 1U : 0U));
    /* CTRDN is per ingress port. On the bridge it is 0 on p0 (the upstream rule, which also copies to the CPU) and
     * counts the FEEDBACKs on p1: the manual's "rejected descriptors" are only the frames that have no CPU copy.
     * So p0 = 0 is not a sign that the COMMANDs go through the CPU: they reach the next board about 5 us after
     * this one (gm_latency), far less than the CPU relay needs (cpu-copy here->done). */
    SEGGER_RTT_printf(0, "ct-queue CTRDN rx p0/p1=%lu/%lu  gate_err=%u/%u  bpops=%u  rules=%lu\r\n",
                      (unsigned long) joint_ct_frames_accumulate(0U), (unsigned long) joint_ct_frames_accumulate(1U),
                      (unsigned) ((p_etha0->EAEIS1 & R_ETHA0_EAEIS1_TASCTGES_Msk) ? 1U : 0U),
                      (unsigned) ((p_etha1->EAEIS1 & R_ETHA0_EAEIS1_TASCTGES_Msk) ? 1U : 0U),
                      (unsigned) ((R_COMA->CAEIS0 & R_COMA_CAEIS0_BPOPS_Msk) ? 1U : 0U),
                      (unsigned long) rules);
}

/* Status screen line for the hardware cut-through path (dashboard.h). */
static void joint_dash_ct(void)
{
    uint32_t rules = 0U;

    for (uint16_t port = 0U; port < NUMBER_OF_ETHERNET_PORTS; port++)
    {
        for (uint32_t slot = 0U; slot < JOINT_CT_SLOTS_PER_DIR; slot++)
        {
            if (s_ct_rule_active[port][slot]) { rules++; }
        }
    }

    if (0U == rules)
    {
        if (dash_detail() || !joint_feature_get_cutthrough_enabled())
        {
            dash_line("        cut-through  %s", joint_feature_get_cutthrough_enabled() ?
                      "not used on this board (nothing downstream to forward to)" : "off (the CPU relays the frames)");
        }
        return;
    }

    R_ETHA0_Type * p_etha0 = (R_ETHA0_Type *) R_ETHA0_BASE;
    R_ETHA0_Type * p_etha1 = (R_ETHA0_Type *) (R_ETHA0_BASE + 0x2000UL);
    bool           ovf     = (0U != (p_etha0->EAEIS2 & R_ETHA0_EAEIS2_CTDQOES_Msk)) ||
                             (0U != (p_etha1->EAEIS2 & R_ETHA0_EAEIS2_CTDQOES_Msk));
    bool           gate    = (0U != (p_etha0->EAEIS1 & R_ETHA0_EAEIS1_TASCTGES_Msk)) ||
                             (0U != (p_etha1->EAEIS1 & R_ETHA0_EAEIS1_TASCTGES_Msk));

    if (!dash_detail())
    {
        dash_line("        cut-through  %lu frames forwarded in hardware   %s",
                  (unsigned long) (joint_ct_frames_accumulate(0U) + joint_ct_frames_accumulate(1U)),
                  (ovf || gate) ? DASH_S_BAD : DASH_S_OK);
        return;
    }
    dash_line("        cut-through  forwarded in hardware %lu   overflow %s   gate error %s   %s",
              (unsigned long) (joint_ct_frames_accumulate(0U) + joint_ct_frames_accumulate(1U)),
              ovf ? "YES" : "none", gate ? "YES" : "none", (ovf || gate) ? DASH_S_BAD : DASH_S_OK);
}

void joint_feature_ct_dump_regs(void)
{
    joint_print_link_speeds();
    joint_print_ct_queue_regs();
    joint_print_ct_errors();
    SEGGER_RTT_printf(0, "[ct-regs] mt=%lu%s opt=%lu len=%lu sf=%u\r\n", (unsigned long) joint_ct_mt_ns(),
                      (0U == s_ct_mt_ns) ? "(auto)" : "", (unsigned long) s_ct_opt,
                      (unsigned long) s_min_frame_len, (unsigned) s_ct_sf);
    JOINT_CT_DUMP_CASE(0) JOINT_CT_DUMP_CASE(1) JOINT_CT_DUMP_CASE(2) JOINT_CT_DUMP_CASE(3)
    JOINT_CT_DUMP_CASE(4) JOINT_CT_DUMP_CASE(5) JOINT_CT_DUMP_CASE(6) JOINT_CT_DUMP_CASE(7)
}
#undef JOINT_CT_DUMP_CASE
#else
void joint_feature_ct_dump_regs(void) {}
static void joint_print_ct_summary(void) {}
static void joint_dash_ct(void) {}
#endif

bool joint_feature_get_ct_store_and_forward(void)
{
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    return s_ct_sf;
#else
    return false;
#endif
}

#if APP_FEATURE_FP_BUILD
/* FP test stimulus (fp_feature.c): pads every Joint frame to a full-size 1500 B (true) so Q2-Q7 frames overlap on the
 * wire, or back to the normal 60 B (false). Same knob as "joint ct len N", so the cut-through CTMT follows it. */
void joint_feature_set_fp_stimulus(bool full_size)
{
    (void) joint_feature_ct_tune("len", full_size ? JOINT_MIN_FRAME_LEN_FP : JOINT_MIN_FRAME_LEN);
}
#endif

void joint_feature_stats_rewarm(void)
{
    /* A new gPTP election (the "gptp prio" command) makes the other boards restart their Joint a few seconds later; the
     * commands that go unanswered meanwhile are not a fault. Start the settling period again for every slot. */
    if (NULL != s_rt)
    {
        memset(s_rt->live_ms, 0, sizeof(s_rt->live_ms));
        memset(s_rt->warm, 0, sizeof(s_rt->warm));
    }
}

bool joint_feature_get_cutthrough_enabled(void)
{
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    return s_ct_enabled;
#else
    return false;
#endif
}

bool joint_feature_get_cutthrough_active(void)
{
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
    for (uint16_t p = 0U; p < NUMBER_OF_ETHERNET_PORTS; p++)
    {
        for (uint32_t slot = 0U; slot < JOINT_CT_SLOTS_PER_DIR; slot++)
        {
            if (s_ct_rule_active[p][slot]) { return true; }
        }
    }
    return false;
#else
    return false;
#endif
}

void joint_feature_set_default_target(uint8_t target)
{
    s_default_target = target;
}

uint8_t joint_feature_get_default_target(void)
{
    return s_default_target;
}

void joint_feature_set_role(joint_role_t role)
{
    s_requested_role = role;
}

joint_role_t joint_feature_get_role(void)
{
    return (NULL != s_joint_task_handle) ? s_active_role : s_requested_role;
}

joint_role_t joint_feature_get_bmca_role(void)
{
    if (JOINT_ROLE_AUTO != s_requested_role) { return JOINT_ROLE_AUTO; }   /* console override: nothing to follow */

    return joint_role_from_bmca();
}

#endif /* APP_FEATURE_JOINT_BUILD */
