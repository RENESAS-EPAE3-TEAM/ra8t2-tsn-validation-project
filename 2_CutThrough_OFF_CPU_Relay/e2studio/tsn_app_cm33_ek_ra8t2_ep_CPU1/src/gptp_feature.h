/***********************************************************************************************************************
 * File Name    : gptp_feature.h
 * Description  : Enable/disable + TAS-handoff API for the "gPTP Thread" RA thread.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef GPTP_FEATURE_H
#define GPTP_FEATURE_H

/** gptp_thread (ra_gen/gptp_thread.c) is created and started automatically at
 *  boot by the RTOS startup code the Configurator generated -- there is no
 *  "create/delete" for it from app code. So unlike other features, start()/
 *  stop() here just resume/suspend that already-existing task
 *  (gptp_thread_entry() waits on a polling flag as its very first action --
 *  see gptp_thread_entry.c). */
void gptp_feature_start(void);
void gptp_feature_stop(void);

/** Hands the blocking gPTP-sync-then-enable-gates sequence off to
 *  gptp_thread's own task instead of running it on a second task. Non-
 *  blocking: returns immediately. */
void gptp_feature_request_tas_setup(void);

#endif /* GPTP_FEATURE_H */
