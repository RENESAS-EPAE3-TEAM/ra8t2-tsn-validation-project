/***********************************************************************************************************************
 * File Name    : joint_feature.h
 * Description  : Multi-joint robot controller service -- see joint_protocol.h for the wire format.
 *
 *   One image, any board, any rig size. Nothing about the topology is compiled
 *   in: no MAC addresses, no board list, no per-role project variant.
 *
 *   Role comes from gPTP's own BMCA result (g_domains[0].selected_state[port],
 *   the same source main_thread_entry.c uses to pick the LwIP role):
 *     - port0 disabled + port1 master  -> GM     -> JOINT_ROLE_CONTROLLER
 *     - anything else settled          -> Bridge/Slave -> JOINT_ROLE_RESPONDER
 *     - not settled yet                -> keep waiting, do not guess
 *   "joint role controller|responder" overrides that for bring-up/testing;
 *   "joint role auto" hands control back to BMCA. An override only takes
 *   effect on the next "disable joint" + "enable joint" -- the task latches
 *   its role at startup.
 *
 *   Slots are discovered, not configured. Every responder broadcasts an
 *   ANNOUNCE carrying its chip UID; the controller collects announces for
 *   JOINT_DISCOVERY_WINDOW_MS, sorts them by UID and hands out slots 0..N-1,
 *   so the same rig comes back with the same slot numbers after a reboot. A
 *   responder that shows up later is appended to the next free slot. Both
 *   sides learn each other's MAC and physical port from the frames they
 *   receive, so command traffic is unicast after the first exchange and
 *   discovery is the only thing ever broadcast.
 *
 *   Adding joints is a constant change (JOINT_FEATURE_MAX_JOINTS) plus wiring,
 *   never a code edit per board.
 *
 *   "enable joint" is all it takes to see traffic: until something calls
 *   joint_feature_submit_command() for a slot, the controller sends a built-in
 *   ramp setpoint every cycle, so the link, the CRC, the slot assignment and
 *   the latency stats are all exercised with no second command. A console
 *   "joint send" replaces that default for that slot from then on.
 *
 *   That default setpoint goes to the FAR END of the chain, not to the first
 *   responder: each responder reports JOINT_NODE_END or JOINT_NODE_TRANSIT in
 *   its ANNOUNCE (derived from its own BMCA port states -- a board with a
 *   master port has something downstream, one without is the end), and the
 *   controller commands the end nodes. Transit nodes are still discovered and
 *   assigned, and answer a "joint send" aimed at them explicitly. If no end
 *   node has been discovered, every known slot is commanded instead, so the
 *   feature is never silent.
 *
 *   Six real channels, not one: Q2-Q7 (INFO1.IPV 2..7 via R_RMAC_WriteWithIpv())
 *   are six equally-capable command/feedback channels sharing one discovered
 *   slot table -- gPTP keeps Q0 and lwIP keeps Q1, tas.c has the gate schedule.
 *   Every channel carries a real, independently-submittable setpoint
 *   (joint_feature_submit_command(joint_id, stream_id, ...)) and drives the
 *   same responder callback, told apart by the stream_id it receives. None of
 *   Q2-Q7 is privileged: same discovery, same wire format, same TX/RX/
 *   alignment code, same WINDOW timing (JOINT_STREAM_Q2..Q7, joint_protocol.h,
 *   are the only difference between them, alongside the ESWM class they ride).
 *
 *   This grew out of a 2026-09-27 experiment that put a single synthetic,
 *   payload-less contention stream on Q3 to measure whether TAS egress still
 *   follows queue priority when two RT queues actually contend (T5/T6,
 *   handoff plan) -- see map_archive and this file's git history for that
 *   step. It is now the multi-channel framework, not a one-off test harness:
 *   Q3-Q7 carry real data exactly like Q2 does.
 *
 *   Chains longer than one hop: with APP_FEATURE_JOINT_HW_FORWARD_BUILD off
 *   (the default -- the switch is not permitted to forward between physical
 *   ports, see that macro), a responder passes on any Joint frame that is not
 *   addressed to it, so the controller reaches boards behind a transit node.
 *   That relay is a stopgap and is expected to disappear into a shared
 *   Ethernet RX/TX layer later; it compiles out entirely once hardware
 *   forwarding is available.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef JOINT_FEATURE_H_
#define JOINT_FEATURE_H_

#include <stdint.h>
#include <stdbool.h>
#include "app_features_cfg.h"
#include "joint_protocol.h"

/** Upper bound on discovered responders. Raising this costs one joint_state_t
 *  of RAM per slot and nothing else.
 *
 *  Slots are discovered at run time (ANNOUNCE, sorted by UID); this is only the
 *  upper bound. 16 covers a chain of up to 17 boards (1 controller + 16
 *  responders); the target rig is at least 10 boards.
 *
 *  2026-09-29: raised from 2 to 16. It had been lowered to 2 on 2026-09-24
 *  because ~1 KB more .bss coincided with a loss of gPTP convergence. Every
 *  per-slot table (s_joints, s_announce_queue, s_channel) now lives in DTCM,
 *  so changing this value no longer moves the .bss layout. Cost per slot:
 *  ~0.9 KB of DTCM. */
#define JOINT_FEATURE_MAX_JOINTS  (16U)

typedef enum e_joint_role
{
    JOINT_ROLE_AUTO = 0,        /* follow gPTP BMCA (default) */
    JOINT_ROLE_CONTROLLER,
    JOINT_ROLE_RESPONDER,
} joint_role_t;

typedef struct st_joint_stats
{
    uint32_t cmd_sent_count;
    uint32_t feedback_count;
    uint32_t feedback_miss_count;
    uint32_t feedback_crc_error_count;
    uint32_t feedback_stale_count;
    uint32_t feedback_deadline_miss_count;
    uint32_t last_enqueue_phase_ns;
    uint32_t last_cmd_to_feedback_latency_us;
    uint32_t min_cmd_to_feedback_latency_us;
    uint32_t max_cmd_to_feedback_latency_us;
} joint_stats_t;

/** One discovered responder, as the controller sees it. */
typedef struct st_joint_peer_info
{
    bool     in_use;
    uint8_t  uid[JOINT_UID_LEN];
    uint8_t  mac[6];
    uint16_t port;
    uint8_t  node_kind;         /* joint_node_kind_t, from its ANNOUNCE */
    bool     assigned;          /* ASSIGN sent and confirmed by a FEEDBACK */
} joint_peer_info_t;

/** joint_feature_set_default_target() sentinels: follow the topology (every
 *  JOINT_NODE_END slot), or command every discovered slot. Any other value is
 *  a slot number and pins the default stream to that one slot. */
#define JOINT_TARGET_END   (0xFEU)
#define JOINT_TARGET_ALL   (0xFDU)

void joint_feature_start(void);
void joint_feature_stop(void);

/** Chooses which slots the built-in setpoint is sent to. Does not affect a
 *  slot that has an explicitly submitted command -- that one is always sent. */
void    joint_feature_set_default_target(uint8_t target);
uint8_t joint_feature_get_default_target(void);

/** Phase-aligned transmit. On (the default), the controller waits on the gPTP
 *  clock until just before the TAS RT window opens before queueing each cyclic
 *  COMMAND, so the frame leaves on the gate's opening edge instead of sitting out
 *  the closed part of the cycle. Off reverts to transmitting whenever the task
 *  happens to run, which is what the FreeRTOS tick gives and which drifts across
 *  the cycle at a few ppm.
 *
 *  Runtime rather than compile-time so both halves of the comparison run on the
 *  same binary: latency with and without alignment differ by the gate wait, and
 *  that difference is only readable if nothing else changed between the two runs.
 *  Takes effect on the next cycle; no restart needed. */
void joint_feature_set_tx_align(bool enable);
bool joint_feature_get_tx_align(void);
/** Test knob: the phase (us into the 1 ms TAS cycle) at which the controller starts sending; 0 restores the default. */
void     joint_feature_set_pace_phase_us(uint32_t us);
uint32_t joint_feature_get_pace_phase_us(void);

/** MFWD hardware cut-through for the JOINT_CT_STREAM relay traffic only, on a responder/transit
 *  board. See joint_feature.c's "MFWD cut-through offload" block comment for why this does not
 *  extend to the other streams. Runtime opt-in; CPU relay is the safe default -- build default is
 *  APP_FEATURE_JOINT_CUTTHROUGH_DEFAULT_ON (app_features_cfg.h). A console 'joint ct on/off'
 *  issued before 'enable joint' takes precedence over the build default. Disabling (or
 *  joint_feature_stop()) immediately disarms every rule this feature could have armed. */
void joint_feature_set_cutthrough(bool enable);
void joint_feature_set_ct_store_and_forward(bool store_and_forward);  /* CTDFM mode of rules armed from now on; re-arms */
bool joint_feature_get_ct_store_and_forward(void);
bool joint_feature_ct_tune(const char * p_name, uint32_t value);   /* "mt" | "opt" | "len" -- debug knobs */
void joint_feature_ct_queue_cfg(uint32_t ctqd, uint32_t ctdqd);    /* program ETHA EACTQC/EACTDQDC (CONFIG-mode bounce) */
void joint_feature_ct_dump_regs(void);                             /* prints the 8 MFWD cut-through rules */
/** Extra streams that go by hardware cut-through besides JOINT_CT_STREAM (Q7): bit n = stream Qn, n = 2..6 (0x7C = all
 *  of Q2-Q6). The MFWD rule matches the EtherType (JOINT_ETHERTYPE_CT), not a queue, so any stream sent with it is
 *  forwarded by the bridge hardware; the rule also sets the egress priority of everything it forwards to the CT
 *  stream's (Q7), so the streams lose their own priorities at a bridge. Must be set the same on every board: it
 *  chooses the EtherType a board SENDS (receivers accept both). Default 0. A comparison knob. */
void    joint_feature_set_ct_streams(uint8_t extra_mask);
/** One broadcast COMMAND frame for all joints of the CT stream (Q7) instead of one frame per joint. On by default; only
 *  used while channels Q4..Q6 are off (it borrows their TX buffers). Takes effect at once, same on every board. */
void    joint_feature_set_batch(bool on);
bool    joint_feature_get_batch(void);
uint8_t joint_feature_get_ct_streams(void);
void joint_feature_stats_rewarm(void);              /* the loss statistics settle again (called on a new gPTP election) */
bool joint_feature_get_cutthrough_enabled(void);  /* runtime policy, not whether a rule is armed right now */
bool joint_feature_get_cutthrough_active(void);   /* true once at least one rule is actually armed */

/** Controller-side per-channel on/off for the cyclic send, e.g. to isolate
 *  one or a few of Q2-Q7 for a performance test instead of always contending
 *  with all six. stream_mask bit i (0..5) is JOINT_STREAM_Q2+i (bit 0 = Q2 ..
 *  bit 5 = Q7); a channel with its bit clear is skipped by
 *  joint_controller_cycle() entirely -- no command sent, no stats movement.
 *  Resets to all-enabled on every "enable joint"/"enable all" (a fresh
 *  joint_feature_start()); does not affect a responder, which answers any
 *  channel it receives on regardless. */
void    joint_feature_set_active_queues(uint8_t stream_mask);
uint8_t joint_feature_get_active_queues(void);

/** Role requested by the console. JOINT_ROLE_AUTO returns control to BMCA. */
void         joint_feature_set_role(joint_role_t role);
/** Role the running task actually latched (never JOINT_ROLE_AUTO once started). */
joint_role_t joint_feature_get_role(void);
/** What gPTP's BMCA says the role is right now (JOINT_ROLE_AUTO while it has not settled, or while the console
 *  has forced a role). The auto-start compares it with joint_feature_get_role() to follow a changed election. */
joint_role_t joint_feature_get_bmca_role(void);

/** JOINT_STREAM_Q2..Q7 (joint_protocol.h) are the valid stream_id values
 *  everywhere below. Q2-Q7 are otherwise identical channels: same discovery,
 *  same wire format, same TX/RX/alignment code (joint_feature.c) -- stream_id
 *  is the only thing that tells them apart, on the wire and in this API. */

bool joint_feature_get_stats(uint8_t joint_id, uint8_t stream_id, joint_stats_t *p_stats);

/** Controller: describes slot <joint_id>. Returns false for a free slot. Not
 *  per-stream -- identity (uid/mac/port/node_kind) belongs to the slot, not
 *  to any one channel. */
bool joint_feature_get_peer(uint8_t joint_id, joint_peer_info_t *p_peer);

/** Responder: the slot this board was given, or JOINT_ID_UNASSIGNED. Also not
 *  per-stream: a board is assigned one slot, shared by every channel. */
uint8_t joint_feature_get_own_id(void);

/** This board's UID as it appears on the wire (for matching up console output
 *  with a physical board). */
void joint_feature_get_own_uid(uint8_t p_uid[JOINT_UID_LEN]);

/* Controller API: copies a command atomically into channel stream_id for slot
 * joint_id. That channel's task sends the latest submitted command every
 * cycle and inserts CRC automatically. Accepted for a slot that is not
 * discovered yet -- it is held and starts going out as soon as the slot
 * fills. Call from a task, not an ISR. */
bool joint_feature_submit_command(uint8_t joint_id, uint8_t stream_id, const joint_command_t *p_command);

/* Controller API: reads the newest CRC-validated feedback for slot joint_id
 * on channel stream_id. Returns false until the first valid feedback for
 * that (joint_id, stream_id) pair has arrived. */
bool joint_feature_get_feedback(uint8_t joint_id, uint8_t stream_id, joint_feedback_t *p_feedback);

/* Responder API: installs the actual motor-control adapter, shared by every
 * channel (Q2-Q7 alike) -- the stream_id the callback receives says which
 * one a given command arrived on. If no callback is installed, the sample
 * echoes targets as simulated actual values. */
void joint_feature_set_responder_callback(joint_responder_callback_t p_callback,
                                          void *p_context);

#if APP_FEATURE_FP_BUILD
/* Frame-preemption stimulus (fp_feature.c): true pads every Joint frame to a full-size 1500 B so Q2-Q7 frames
 * overlap on the wire; false returns to the normal 60 B minimum. Takes effect on the next frame sent. */
void joint_feature_set_fp_stimulus(bool full_size);
#endif
/* ---- Real-time services (2026-10-26) --------------------------------------------------------------
 * All three are runtime switches (console: "joint pace|apply|safe"), on by default, so both halves of any
 * comparison run on one binary.
 *
 * pace  (controller) The cyclic COMMAND is released by a hardware timer (GPT0) that is re-aimed at a fixed phase
 *       of the TAS cycle from the gPTP clock every cycle, instead of by the FreeRTOS tick. Without it the send
 *       phase is whatever the tick happens to be at boot (400..780 us seen), and so is the round-trip time.
 * apply (both)       The controller stamps each COMMAND with an instant on the gPTP clock; every responder takes it
 *       to its application (joint_feature_set_apply_callback()) at exactly that instant.
 * safe  (responder)  After <ms> without a valid COMMAND on a channel the responder commands outputs off
 *       (enable = 0, velocity 0, torque 0) through the callbacks, reports it, and resumes only after a few valid
 *       commands again. 0 disables. */
void     joint_feature_set_pace(bool enable);
bool     joint_feature_get_pace(void);
void     joint_feature_set_apply(bool enable);
bool     joint_feature_get_apply(void);
void     joint_feature_set_safe_timeout_ms(uint32_t ms);
uint32_t joint_feature_get_safe_timeout_ms(void);
void     joint_feature_set_apply_callback(joint_apply_callback_t p_callback, void *p_context);

#endif /* JOINT_FEATURE_H_ */
