/*
 * tas.h — TAS public types and API.
 * Fixed 8-queue gate schedule lives in tas.c (see tas_configure_port).
 */

#ifndef TAS_H_
#define TAS_H_

#include <stdbool.h>
#include "hal_data.h"
#include "data_sets.h"
#include "sync_8021_as.h"
#include "hw_adapt.h"
#include "gptp_thread.h"

/* ---- TAS cycle timing ----------------------------------------------------- */
#define TAS_GPTP_TIMER              (SYNCRHONIZED_CLOCK_TIMER)
#define TAS_CYCLE_TIME_NS           (1000000UL)     /* 1 ms cycle               */

/* Gate windows inside one cycle. g_q1_entries in tas.c is built from TAS_LWIP_WINDOW_*, and the slot
 * measurement in app_ether.c checks arrivals against the same two constants, so the schedule and the thing
 * that claims to prove the schedule cannot drift apart.
 *
 * TAS_GPTP_WINDOW_* does NOT gate anything. g_q0_entries holds Q0 open for the whole cycle and must keep
 * doing so -- gating gPTP was tried on 2026-09-25 with exactly this 0-200 us window and cost asCapable after
 * running a while, which is the same failure the user had seen on an earlier attempt. The full argument and
 * the mechanism are in the SCHEDULE B comment in tas.c; read it before touching Q0.
 *
 * The constants stay because the two entries of g_q0_entries are still sized from them (both OPEN, summing to
 * one cycle -- deliberately two entries, see tas.c) and because app_ether_slot_name() labels the 0-200 us
 * region with them. They are a label, not a schedule. */
#define TAS_GPTP_WINDOW_START_NS    (0UL)
#define TAS_GPTP_WINDOW_END_NS      (200000UL)

/* Q1 carries lwIP: 200-400 us of every cycle.
 *
 * SETTLED -- the gate demonstrably shapes this stream, and the phase reported by app_ether.c is the gate's.
 * The proof was a moved-and-narrowed window: Q1 parked at 600-640 us instead of 200-400, on the rig, with
 * both receiving boards reporting
 *
 *     bridge rx port0: inside=360 outside=0 untimed=0   phase min=602.450 us max=633.246 us
 *     slave  rx port1: inside=355 outside=0 untimed=0   phase min=602.437 us max=635.385 us
 *
 * The phase followed the window from ~202 us to ~602 us and collapsed into the 40 us band, with nothing
 * outside it. A clock conversion that merely cancelled a real drift could not have done that, and neither
 * could coincidence. Do not re-open the question.
 *
 * If that test is ever repeated, note the one hazard: the HUM describes a hardware guardband, so outside the
 * gPTP-offset-correction and start-in-past exception paths ETHA does not start a frame that cannot finish
 * before the gate closes. A window shorter than a frame's wire time never transmits that frame at all --
 * queue 1 fills to its depth of 64, MFWD stops taking descriptors, and the stall propagates back down the
 * CPU-side AXI chain every class shares until gPTP cannot get out either. At 100 Mbps, with preamble and IFG,
 * a 64 B frame is 6.72 us and a 1518 B frame is 123.0 us, so 40 us was safe only because the only Q1 writers
 * in this build are lwip_shared_ether.c (64 B UDP probe, ARP) and lwip_bridge_relay.c relaying those same
 * frames. A wedged queue shows up as gPTP losing sync AND the [traffic-udp] counter freezing together. */
#define TAS_LWIP_WINDOW_START_NS    (200000UL)
#define TAS_LWIP_WINDOW_END_NS      (400000UL)

/* The RT slot plus its trailing guard band. tas.c's g_rt_entries is built from these, and
 * app_ether_slot_name() labels against them, for the same reason the lwIP pair exists: the schedule and the
 * thing that reports on the schedule cannot drift apart.
 *
 * tas.c programs these same entries into Q2 through Q7 (Q5 excepted, held open all cycle). Until
 * 2026-09-27 only Q2 carried traffic (Joint, APP_ETHER_CLASS_JOINT / IPV 2); Q3 now also carries Joint's
 * synthetic T5 contention stream (APP_ETHER_CLASS_JOINT_Q3 / IPV 3, see joint_feature.c). Reports still
 * name the window "Q2" in the TAS slot measurement (app_ether.c bins both by EtherType, not IPV, so it
 * cannot and need not tell them apart) -- joint_feature.c's own [joint] lines are what distinguish Q2 from
 * Q3 traffic. Q4, Q6 and Q7 are still gated into the window but nothing sends on them. */
#define TAS_RT_WINDOW_START_NS      (200000UL)   /* performance-test variant: was 400000. With the CPU relay a 6-hop chain needs far more than 500 us to carry a command out and the reply back; a frame that reaches a bridge while the gate is shut waits for the next cycle (~1 ms per hop). Q0 is not gated and Q1 keeps 200-400, so only Joint changes. */
#define TAS_RT_WINDOW_END_NS        (980000UL)   /* was 850000: the last command of a cycle leaves ~750 us and its reply has to start before ~815 us; 850 left too little margin */
/* 1 = TAS stays enabled and the cycle/entries stay as they are, but every gate entry of Q0..Q7 and of the cut-through gate is OPEN:
 * nothing is held back by a gate, so a time measured on the chain contains no gate wait. 0 = the windowed schedule above. */
#define TAS_ALL_GATES_OPEN          (1)
#define TAS_START_MARGIN_NS         (500000000ULL)  /* 500 ms look-ahead        */
#define TAS_ONE_SECOND_NS           (1000000000ULL)

/* ---- Sync-wait thresholds ------------------------------------------------- */
#define TAS_SYNC_LOCK_THRESHOLD_NS  (1000LL)
#define TAS_SYNC_LOCK_THRESHOLD_RAW (TAS_SYNC_LOCK_THRESHOLD_NS << 16)
#define TAS_SYNC_LOCK_STABLE_COUNT  (5U)
#define TAS_SYNC_TIMEOUT_OUTER      (6000U)

/* ---- Timer-stability ------------------------------------------------------ */
#define TIMER_STABLE_COUNT          (5U)
#define TIMER_JUMP_LIMIT_S          (2U)

/* ---- Port numbers --------------------------------------------------------- */
#define GTAS_CPU_PORT               (2U)   /* CPU / GWCA internal port         */

/* ---- Joint hardware forwarding (APP_FEATURE_JOINT_HW_FORWARD_BUILD) -------
 * One C-tag VLAN the Joint demo owns; gPTP stays untagged and outside it.
 * Frames matching it get ESWM internal priority GTAS_JOINT_QUEUE, i.e. the
 * same Q2 that R_RMAC_WriteWithIpv() puts CPU-originated Joint frames in. */
#define GTAS_JOINT_VLAN_ID          (100U)
#define GTAS_JOINT_QUEUE            (2U)

/* ---- TASSTSR: route gate states to ET_TAS_STA0..3 oscilloscope pins -------
 * Format: 0x(port)(queue)   e.g. 0x15 = Port 1, Q5
 * ---- */
#define GTAS_TASSTSR_MSS0           (0x14U)
#define GTAS_TASSTSR_MSS1           (0x15U)
#define GTAS_TASSTSR_MSS2           (0x16U)
#define GTAS_TASSTSR_MSS3           (0x17U)

/* ---- Public API ----------------------------------------------------------- */
fsp_err_t gptp_tas_open(void);
fsp_err_t gptp_tas_setup(void);
fsp_err_t gptp_tas_configure_aligned(void);
void tas_print_last_switch_event(void);   /* last layer3-switch event (e.g. TAS gate error); silent if none */

#endif /* TAS_H_ */
