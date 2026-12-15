/***********************************************************************************************************************
 * File Name    : app_features_cfg.h
 * Description  : Compile-time master switches for optional TSN features.
 *
 *   - APP_FEATURE_*_BUILD   : compile-time. 0 = code is not even compiled in.
 *   - Runtime enable/disable (app_feature_enable()) only ever applies to a
 *     feature whose *_BUILD macro is 1.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef APP_FEATURES_CFG_H
#define APP_FEATURES_CFG_H

/** Core gPTP (BMCA + Sync/FollowUp/Announce/Pdelay). */
#define APP_FEATURE_GPTP_BUILD          (1)

/** IEEE 802.1Qbv Time-Aware Shaper (gate control list on the ESWM switch). */
#define APP_FEATURE_TAS_BUILD           (1)

/** LwIP (role-detected: GM sender / Bridge relay / Slave receiver on Main Thread). */
#define APP_FEATURE_LWIP_BUILD          (1)

/** Multi-joint robot controller demo, ported from
 *  tsn_app_controller_freertos_mck_ra8t2. Sends a command frame to each joint
 *  once per Joint cycle and matches the feedback -- see joint_feature.h for
 *  scope/limitations. Needs: layer3_switch (TAS), and a stable gPTP sync for
 *  the latency numbers to mean anything. */
#define APP_FEATURE_JOINT_BUILD         (1)

/** IEEE 802.3br frame preemption support code (fp_feature.c): the "fp" console status block and the Joint FP
 *  stimulus (full-size Q2-Q7 frames, so a later-queued higher-priority frame meets a lower one still on the wire).
 *
 *  The preemption HARDWARE is not switched by this macro. The FSP driver turns it on from the generated
 *  configuration: ether_phy.frame_preemption_enable (verification handshake) plus layer3_switch
 *  ipv_queue_preemptable_bitmask / fragment size. Both are const data in ra_gen/common_data.c and are OFF in this
 *  project's configuration.xml (EK bring-up: enabling it hung r_rmac_phy_set_operation_mode while a PHY had no
 *  clock). With them off, "fp" reports "verification disabled in configuration" and the Joint stimulus still
 *  runs, but nothing is preempted. Turning the hardware on is a Configurator change, see the task report.
 *
 *  1 also grows Joint's TX frame buffer from 6 x 82 B to 6 x 1518 B (.bss), the shape the controller project
 *  carries for its FP test. */
#define APP_FEATURE_FP_BUILD            (1)

/** Put all Joint Ethernet frames in ESWM internal-priority/Q2 (via
 *  R_RMAC_WriteWithIpv). Q0 stays gPTP and Q1 stays lwIP; Q2's time slot is
 *  the 400..850us RT window of tas.c's Schedule B. Set to 0 for a Q0
 *  baseline.
 *
 *  Keep this at 1 unless a Q0 baseline is the point of the run. At 0,
 *  joint_write() (joint_feature.c) falls to its R_RMAC_Write() branch, which
 *  passes internal_priority 0 -- so Joint shares descriptor queue 0 with gPTP
 *  and PTP event frames queue behind Joint traffic. Measured on the 3-board rig
 *  while Q0 was also open for the whole cycle: heavy offset jitter on the 2-hop
 *  slave, which times off the bridge's port1 -- the egress carrying every
 *  relayed class at once -- while the 1-hop bridge stayed clean. */
#define APP_FEATURE_JOINT_TAS_Q2_BUILD  (1)

/** Forward Joint frames inside the RA8T2 ESWM switch (VLAN 100 C-tag plus the
 *  transit entry tas.c installs) instead of relaying them on the transit
 *  node's CPU.
 *
 *  Off, because hardware forwarding cannot work with the current Configurator
 *  settings: `fowarding_target_port_masks` is {PORT2, PORT2, 0}, i.e. every
 *  physical port may forward to the CPU port only, so the VLAN100 entry can
 *  never select the opposite port. Measured on the rig: the first responder
 *  works end to end, the board behind it never receives a slot. The reference
 *  project carries the same masks and the same one-hop limit.
 *
 *  With this off, joint_feature.c relays on the transit node's CPU instead --
 *  a stopgap in the same spirit as lwip_bridge_relay.c, and like that one it
 *  should give way to a shared Ethernet RX/TX layer that owns the RMAC channel
 *  and dispatches by EtherType, rather than every protocol borrowing gPTP's
 *  path. Set this to 1 once the masks are opened to
 *  {PORT1|PORT2, PORT0|PORT2, 0}, and the relay compiles out again. */
#define APP_FEATURE_JOINT_HW_FORWARD_BUILD (0)

/** MFWD per-flow cut-through rules for Q2 (queue_index 0) Joint relay traffic, ported from the
 *  29_09 sibling project. Independent of APP_FEATURE_JOINT_HW_FORWARD_BUILD above: that flag is
 *  this project's OWN (unimplemented) ESWM VLAN/MAC-table forwarding scheme, not MFWD cut-through.
 *  Deliberately scoped to one queue -- see joint_feature.c's "MFWD cut-through offload" block
 *  comment: Q2-Q7 all share one EtherType/VLAN, so an MFWD rule (frame-header match only) cannot
 *  tell queues apart, and arming it for a MAC also used by another queue would force that queue's
 *  traffic into Q2's priority class.
 *
 *  modify 2026-10-07: default ON (user request) -- "enable joint" / "enable all" now starts with
 *  cut-through armed, no need to type "joint ct on". Safe only while Q3-Q7 stay off: the default
 *  active-queue mask is Q2 only (joint_feature_start()), so keep it that way; "enable joint q2 q3 ..."
 *  with ct on would force those queues' traffic into Q2's priority class. "joint ct off" still
 *  turns it off at runtime. */
#define APP_FEATURE_JOINT_CUTTHROUGH_DEFAULT_ON (1)

/** Default runtime state at boot, for every feature whose *_BUILD is 1.
 *  gPTP defaults ON (nothing else is useful without it); TAS defaults OFF so
 *  first boot is a known-quiet baseline you turn on from the RTT console
 *  ("enable tas") once gPTP has synchronized. LwIP defaults OFF for the same
 *  reason -- turn on with "enable lwip" once gPTP has picked a role.
 *
 *  modify 2026-10-07 (tried twice, reverted both times): TAS_DEFAULT_ON=1.
 *  First attempt looked like a regression (all 3 boards stuck DOWN) but the
 *  Ethernet cables genuinely were not plugged in for that run. Second
 *  attempt, same build, cables actually connected: confirmed real link-up
 *  (P1=UP, real gPTP offsets) on all 3 boards at boot, but on the two
 *  NON-root boards (BR5, BR7) the link dropped to DOWN and never recovered
 *  within 3 minutes, starting right after the "[TAS] gPTP sync timeout --
 *  arming TAS anyway" line -- i.e. TAS forcibly arming its gate schedule
 *  before gPTP has actually locked appears to break the link on downstream/
 *  transit boards specifically (the root/GM board, BR6, stayed up fine).
 *  Root cause not yet fixed -- needs investigating why forcing TAS gates
 *  onto an unsynchronized port drops the link on non-root boards before
 *  trying this default again. */
#define APP_FEATURE_GPTP_DEFAULT_ON     (1)
#define APP_FEATURE_TAS_DEFAULT_ON      (0)
#define APP_FEATURE_LWIP_DEFAULT_ON     (0)
/** Joint defaults OFF for the same reason -- turn on with "enable joint"
 *  after gPTP has synchronized and TAS is armed. */
#define APP_FEATURE_JOINT_DEFAULT_ON    (0)
/** FP starts OFF: "enable fp" prints the status block and switches Joint to full-size frames. */
#define APP_FEATURE_FP_DEFAULT_ON       (0)

/** Boot sequence 1 = after gPTP is up and its election has settled (3 s unchanged), TAS is requested and 6 s later
 *  Joint starts with every slot as its target (app_feature_autostart_poll()). The *_DEFAULT_ON switches above stay 0
 *  on purpose: they would start TAS and Joint at the very first instant, before the election, which is what broke the
 *  links and latched the wrong Joint role. lwIP is started by the same poll once a GM with priority1 below 248 has been
 *  stable for 3 s (i.e. after "gptp prio 100" on the Master), because it latches its role once and cannot be torn down;
 *  APP_FEATURE_LWIP_DEFAULT_ON stays 0 for that reason. "disable lwip" keeps it off. */
#define APP_FEATURE_AUTOSTART_TAS_JOINT (1)

#endif /* APP_FEATURES_CFG_H */
