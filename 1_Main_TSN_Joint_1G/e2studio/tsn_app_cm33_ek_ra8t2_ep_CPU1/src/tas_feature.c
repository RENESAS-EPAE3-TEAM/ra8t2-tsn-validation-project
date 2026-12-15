/***********************************************************************************************************************
 * File Name    : tas_feature.c
 * Description  : Enable/disable wrapper for the IEEE 802.1Qbv Time-Aware Shaper.
 *
 *   stop(): NOT implemented as a real "turn the gates back off" -- deliberately
 *   left as a TODO rather than guessing. tas.c only exposes gptp_tas_open()/
 *   gptp_tas_setup()/gptp_tas_configure_aligned(); there is no public
 *   "disable/re-open all gates" call yet.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "tas_feature.h"
#include "gptp_feature.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"

void tas_feature_start(void)
{
    gptp_feature_request_tas_setup();
}

void tas_feature_stop(void)
{
    SEGGER_RTT_printf(0, "[tas] stop() not implemented yet -- see tas_feature.c header\r\n");
}
