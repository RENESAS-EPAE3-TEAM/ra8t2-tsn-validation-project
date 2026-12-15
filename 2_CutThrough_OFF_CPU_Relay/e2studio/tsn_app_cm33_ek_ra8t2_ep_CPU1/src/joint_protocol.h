/***********************************************************************************************************************
 * File Name    : joint_protocol.h
 * Description  : Wire format for the TSN motor Joint service.
 *
 * All four message types share one EtherType (JOINT_ETHERTYPE) and one fixed
 * header, so a node can tell them apart without a second EtherType and new
 * types can be added without touching the RX demux.
 *
 *   ANNOUNCE  responder  -> broadcast : "I exist, here is my chip UID"
 *   ASSIGN    controller -> responder : "your UID gets slot <joint_id>"
 *   COMMAND   controller -> responder : setpoint for slot <joint_id>
 *   FEEDBACK  responder  -> controller: reply for slot <joint_id>
 *
 * There are no MAC addresses anywhere in the source: a responder learns the
 * controller from the frame that reaches it, and the controller learns each
 * responder from its ANNOUNCE. Slot numbers are handed out by the controller,
 * ordered by UID so the same physical rig gets the same slots after a reboot.
 *
 * Multibyte fields and IEEE754 floats are sent in the native little-endian
 * representation used by RA8T2; every node on this RA-only network uses that
 * representation. CRC is CRC-16/CCITT-FALSE over every byte before the crc
 * field (initial 0xFFFF, polynomial 0x1021, no final XOR).
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef JOINT_PROTOCOL_H_
#define JOINT_PROTOCOL_H_

#include <stdint.h>
#include <stdbool.h>

#if defined(__GNUC__) || defined(__clang__)
#define JOINT_PROTOCOL_PACKED __attribute__((packed))
#else
#define JOINT_PROTOCOL_PACKED
#endif

/** EtherType of every Joint message except the cut-through stream below;
 *  joint_header_t.msg_type separates them. */
#define JOINT_ETHERTYPE             (0x88B5U)

/** EtherType of the cut-through stream: unicast COMMAND and FEEDBACK of JOINT_CT_STREAM.
 *
 *  An MFWD cut-through rule can only match header fields (destination MAC, EtherType, ingress
 *  port, RA8T2 UM 30.5.2.1.1) and never sees joint_header_t.stream_id. All streams of a board
 *  share one destination MAC, so the EtherType is the only field that separates the stream that
 *  is cut through on a bridge from the streams (Q3..Q7) that stay on the CPU relay and keep
 *  their own egress queue. Receivers accept both EtherTypes. */
#define JOINT_ETHERTYPE_CT          (0x88B6U)

/** Bump whenever a struct below changes shape. A node ignores other versions
 *  rather than misparsing them, so a half-updated rig fails loudly. */
#define JOINT_PROTOCOL_VERSION      (8U)   /* 5: joint_command_t.apply_at_ns; 6: JOINT_MSG_COMMAND_BATCH; 7: joint_identity_t.hops; 8: joint_feedback_t.one_way_us */

/* modify 2026-09-27 (T2 in handoff_rec/handoff_tx_alignment_and_q3q7_plan_2026-09-27.md):
 * joint_header_t.reserved -> stream_id. Egress mode is NO_VLAN and a bridge
 * de-tags every frame it forwards, so a receiver has no way to see which ESWM
 * queue a frame left its sender on -- necessary for T5/T6 (does egress still
 * follow queue priority when Q2 and Q3+ contend for the same RT window).
 *
 * Reuses the byte that used to be padding rather than growing the struct, so
 * every wire size and CRC offset is unchanged. Bumped JOINT_PROTOCOL_VERSION
 * anyway: the byte's MEANING changed from "always 0, ignored" to "load-bearing
 * for T5", and this project's own rule is a half-updated rig should fail loudly
 * rather than have an old board's stray zero silently read as JOINT_STREAM_Q2.
 *
 * Deliberately numeric and equal to the ESWM queue/IPV the frame was sent on
 * (JOINT_STREAM_Q2 == APP_ETHER_CLASS_JOINT == INFO1.IPV 2), not an opaque
 * enum -- one constant per new stream as Q4..Q7 arrive, and every existing log
 * line that prints stream_id is already printing "which queue" with no lookup
 * table needed. */
#define JOINT_STREAM_Q2             (2U)   /* the original Joint robot traffic, ESWM Q2 */
#define JOINT_STREAM_Q3             (3U)   /* T5's synthetic RT contention traffic, ESWM Q3 */
#define JOINT_STREAM_Q4             (4U)
#define JOINT_STREAM_Q5             (5U)
#define JOINT_STREAM_Q6             (6U)
#define JOINT_STREAM_Q7             (7U)

/** The one stream a bridge may forward by MFWD hardware cut-through (sent with JOINT_ETHERTYPE_CT).
 *  Any of JOINT_STREAM_Q2..Q7 works: the hardware does not tie cut-through to a queue (the frame
 *  leaves a bridge through ETHA's own cut-through queue and gate), so this only picks which stream
 *  is forwarded that way and which ones keep the CPU relay and their own egress queue. Q7 is the
 *  highest-priority queue, so on the CPU path (controller, end boards) it also wins arbitration.
 *  Q2 stays the stream of ANNOUNCE/ASSIGN and the default for unrecognised frames. */
#define JOINT_CT_STREAM             (JOINT_STREAM_Q7)

/** Bytes of the RA8T2 factory UID used to identify a board on the wire. */
#define JOINT_UID_LEN               (8U)

/** joint_header_t.joint_id value meaning "no slot handed out yet". */
#define JOINT_ID_UNASSIGNED         (0xFFU)

typedef enum e_joint_msg_type
{
    JOINT_MSG_ANNOUNCE = 1U,
    JOINT_MSG_ASSIGN   = 2U,
    JOINT_MSG_COMMAND  = 3U,
    JOINT_MSG_FEEDBACK = 4U,
    /* One broadcast frame carrying the COMMAND of several joints: joint_header_t (joint_id = entry count) followed by
     * that many joint_command_t, each with its own header (joint_id = slot) and CRC. A responder takes the entry whose
     * joint_id is its own slot and handles it exactly like a unicast COMMAND. Replaces N frames, ~60 us of TX work
     * each, by one. */
    JOINT_MSG_COMMAND_BATCH = 5U,
} joint_msg_type_t;

/** Where a responder sits in the daisy chain, taken from its own gPTP BMCA
 *  port states and reported in its ANNOUNCE. The controller needs this because
 *  UID order says nothing about topology: without it, "the far end of the
 *  chain" is not something the controller can identify. */
typedef enum e_joint_node_kind
{
    JOINT_NODE_UNKNOWN = 0U,
    JOINT_NODE_TRANSIT = 1U,    /* bridge: port0 slave, port1 master */
    JOINT_NODE_END     = 2U,    /* end station: port1 slave, no downstream */
} joint_node_kind_t;

typedef struct JOINT_PROTOCOL_PACKED st_joint_header
{
    uint8_t version;                    /* JOINT_PROTOCOL_VERSION */
    uint8_t msg_type;                   /* joint_msg_type_t */
    uint8_t joint_id;                   /* slot, or JOINT_ID_UNASSIGNED */
    uint8_t stream_id;                  /* JOINT_STREAM_Q2 / JOINT_STREAM_Q3 -- see above.
                                          * Also keeps the payloads 4-byte aligned, as
                                          * the old `reserved` byte it replaces did. */
} joint_header_t;

/** ANNOUNCE and ASSIGN share this shape -- both are "this UID, that slot".
 *  node_kind is meaningful in an ANNOUNCE (the responder describing itself)
 *  and is JOINT_NODE_UNKNOWN in an ASSIGN. */
typedef struct JOINT_PROTOCOL_PACKED st_joint_identity
{
    joint_header_t header;
    uint8_t        uid[JOINT_UID_LEN];
    uint8_t        node_kind;           /* joint_node_kind_t */
    uint8_t        hops;                /* ANNOUNCE: gPTP steps from the grandmaster (distance along the chain), 0 in an ASSIGN */
    uint16_t       crc;
} joint_identity_t;

typedef struct JOINT_PROTOCOL_PACKED st_joint_command
{
    joint_header_t header;
    uint32_t cycle_id;
    float    target_position;
    float    target_velocity;
    float    target_torque;
    uint8_t  enable;
    uint8_t  watchdog;

    /* modify 2026-09-27 (JOINT_PROTOCOL_VERSION 3 -> 4): the sub-second instant
     * (synchronized gPTP clock, same domain every board's RX timestamp is
     * already converted into) the CONTROLLER handed this frame to its
     * hardware. Lets ANY receiver -- not just the controller closing a round
     * trip -- compute its own one-hop-from-GM latency directly:
     * (this board's rx_synced_ns - tx_instant_ns), same wraparound-safe
     * subtraction joint_channel_handle_feedback() already does for the
     * round-trip number. Covered by CRC like every other field; a stray zero
     * from an old peer would otherwise read as "arrived before it was sent"
     * on some receivers and not others, silently. */
    uint32_t tx_instant_ns;

    /* modify 2026-10-26 (JOINT_PROTOCOL_VERSION 4 -> 5): the sub-second instant on the synchronized gPTP clock at
     * which every board is to make this command take effect, 0 = "when you get it". The controller picks one
     * instant for the whole chain, at least JOINT_APPLY_MIN_LEAD_NS after it sends and on a TAS cycle boundary,
     * so all axes act at the same moment however far down the chain they are and however long their own
     * receive path took. Sub-second, so a receiver works out the wait modulo one second; a command that
     * arrives after its instant is applied at once and counted late. */
    uint32_t apply_at_ns;

    uint16_t crc;
} joint_command_t;

typedef struct JOINT_PROTOCOL_PACKED st_joint_feedback
{
    joint_header_t header;
    uint32_t cycle_id;
    float    actual_position;
    float    actual_velocity;
    float    actual_torque;
    uint16_t status;
    uint16_t fault_code;
    /* JOINT_PROTOCOL_VERSION 7 -> 8: one-way time in us of the COMMAND this FEEDBACK answers, from the controller (GM) to this board:
     * this board's hardware RX stamp of the COMMAND minus the COMMAND's tx_instant_ns, both on the synchronized gPTP clock.
     * 0xFFFF = not measured (untimed frame or no tx_instant_ns), 0xFFFE = 65534 us or more.
     * The controller shows it in its own log, next to the round trip. */
    uint16_t one_way_us;
    uint16_t crc;
} joint_feedback_t;

/* Standard status bits owned by the responder application. */
#define JOINT_STATUS_COMMAND_VALID  (1U << 0)
#define JOINT_STATUS_ENABLED        (1U << 1)
#define JOINT_STATUS_WATCHDOG_OK    (1U << 2)
#define JOINT_STATUS_FAULT          (1U << 15)

/* joint_feedback_t.fault_code values set by the TSN layer itself (an application may define its own above 0x100). */
#define JOINT_FAULT_COMMAND_LOST    (1U)    /* no valid COMMAND for the safe-state timeout: outputs were disabled */

/* The TSN task invokes this in task context, never inside the gPTP RX task.
 * A motor app should populate actual_* / status / fault_code here.
 *
 * stream_id (2026-09-27): which channel (JOINT_STREAM_Q2..Q7) the command
 * arrived on. One callback, not one per channel -- Q2-Q7 are otherwise
 * identical channels sharing all the same wire/TX/RX code (joint_feature.c),
 * so a single registered callback covers every one of them; this parameter
 * is how it tells them apart, e.g. to route different channels to different
 * joints/axes on the same board. */
typedef void (* joint_responder_callback_t)(const joint_command_t * p_command,
                                            joint_feedback_t      * p_feedback,
                                            uint8_t                 stream_id,
                                            void                  * p_context);

/* modify 2026-10-26: called at the synchronized instant a command is to take effect (joint_command_t.apply_at_ns).
 * Unlike the callback above this runs in the TIMER INTERRUPT (GPT0, priority 1), so that the jitter of the
 * instant is a couple of microseconds and not a task wake-up: keep it to a few register writes, never block,
 * never call a FreeRTOS API that is not an ...FromISR one. A command without apply_at_ns, a stream other than
 * the cut-through one, and the safe state (enable = 0, velocity 0, torque 0) call it from task context instead. */
typedef void (* joint_apply_callback_t)(const joint_command_t * p_command,
                                        uint8_t                 stream_id,
                                        void                  * p_context);

#endif /* JOINT_PROTOCOL_H_ */
