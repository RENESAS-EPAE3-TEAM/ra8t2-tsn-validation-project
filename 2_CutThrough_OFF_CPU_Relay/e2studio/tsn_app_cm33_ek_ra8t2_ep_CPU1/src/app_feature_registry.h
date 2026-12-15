/***********************************************************************************************************************
 * File Name    : app_feature_registry.h
 * Description  : Runtime enable/disable registry for optional TSN features.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef APP_FEATURE_REGISTRY_H
#define APP_FEATURE_REGISTRY_H

#include <stdbool.h>
#include "app_features_cfg.h"

typedef enum e_app_feature_id
{
    APP_FEATURE_GPTP = 0,
    APP_FEATURE_TAS,
    APP_FEATURE_LWIP,
#if APP_FEATURE_JOINT_BUILD
    APP_FEATURE_JOINT,
#endif
#if APP_FEATURE_FP_BUILD
    APP_FEATURE_FP,
#endif
    APP_FEATURE_COUNT
} app_feature_id_t;

/** One start/stop pair per feature. start() must be idempotent (safe to call
 *  when already started) -- app_feature_enable() relies on that instead of
 *  tracking "is this the very first enable" itself. Same for stop(). */
typedef struct st_app_feature
{
    const char * p_name;
    bool         build_enabled;   /* from *_BUILD in app_features_cfg.h, fixed at compile time */
    bool         running;         /* current runtime state */
    void      (* p_start)(void);
    void      (* p_stop)(void);
} app_feature_t;

/** Registers every feature's start/stop hooks and applies the *_DEFAULT_ON
 *  state from app_features_cfg.h. Call once, before anything else in this
 *  file is used. */
void app_feature_registry_init(void);

/** Starts/stops a feature. No-op (returns false) if that feature's *_BUILD
 *  macro is 0 -- i.e. you cannot runtime-enable a feature that was compiled
 *  out. Safe to call repeatedly with the same value. */
bool app_feature_enable(app_feature_id_t id, bool enable);

bool app_feature_is_running(app_feature_id_t id);

/** Call about every 50 ms from one task. After boot it starts TAS and then Joint (see APP_FEATURE_AUTOSTART_TAS_JOINT
 *  in app_features_cfg.h) once gPTP's election has settled, and restarts Joint if the election later changes its role. */
void app_feature_autostart_poll(void);

/** Prints a "<name>: BUILT/NOT BUILT, RUNNING/STOPPED" line per feature over
 *  RTT -- used by the "status" console command. */
void app_feature_print_status(void);

#endif /* APP_FEATURE_REGISTRY_H */
