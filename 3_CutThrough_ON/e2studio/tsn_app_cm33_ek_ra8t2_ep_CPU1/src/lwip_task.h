/***********************************************************************************************************************
 * File Name    : lwip_task.h
 * Description  : The lwIP task of the CM33 (CPU1) image -- the app-created replacement for the controller project's
 *                RA-Configurator "Main Thread" (main_thread_entry.c). Compiled only when APP_FEATURE_LWIP_BUILD is 1.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef LWIP_TASK_H
#define LWIP_TASK_H

#include <stdbool.h>

/** Creates the lwIP task if it does not exist yet; safe to call more than once. The task waits for gPTP to settle
 *  a role (GM / Slave / Bridge), brings up the matching lwIP behaviour, then drives lwIP's timers. Returns false if
 *  the task could not be created (FreeRTOS heap exhausted). Called from lwip_feature_start(). */
bool lwip_task_start(void);

#endif /* LWIP_TASK_H */
