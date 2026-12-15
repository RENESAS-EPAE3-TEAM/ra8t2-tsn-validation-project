/***********************************************************************************************************************
 * File Name    : fp_feature.h
 * Description  : IEEE 802.3br frame preemption feature: status report plus the Joint test stimulus.
 *
 *   What this feature is NOT: a switch for the preemption hardware. The FSP drivers turn preemption on from const
 *   generated configuration (ether_phy.frame_preemption_enable for the verification handshake, layer3_switch
 *   ipv_queue_preemptable_bitmask / frame_preemption_fragment_size for the queues), and re-arm it themselves from
 *   the PHY verify callbacks. There is no runtime API, and writing ETHA EATPEC from the application would repeat
 *   the driver's DISABLE -> CONFIG -> previous-mode ETHA switch under live gPTP traffic. So the hardware side is a
 *   Configurator setting; this feature reports what the configuration and the link verification say, and drives
 *   the stimulus that makes preemption observable (see joint_feature.c, JOINT_FP_* ).
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef FP_FEATURE_H
#define FP_FEATURE_H

#include <stdbool.h>

/** Registry hooks. start() prints the status block and switches the Joint stimulus to full-size frames; stop()
 *  switches it back. Both are idempotent. */
void fp_feature_start(void);
void fp_feature_stop(void);

/** True between start() and stop(). */
bool fp_feature_is_active(void);

/** The "[FP]" status block: per PHY whether verification is enabled in the configuration, per port whether the
 *  driver has verified the link partner (layer3_switch frame_preemption_available), the preemptable-queue bitmask
 *  and fragment size the driver programs on verification, and the state of the Joint stimulus. Also the "fp"
 *  console command. */
void fp_feature_print_status(void);

#endif /* FP_FEATURE_H */
