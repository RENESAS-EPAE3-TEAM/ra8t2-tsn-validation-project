/***********************************************************************************************************************
 * File Name    : app_feature_registry.c
 * Description  : Runtime enable/disable registry for optional TSN features.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "app_feature_registry.h"
#include "app_ether.h"          /* app_ether_rx_init() */
#include "bsp_api.h"
#include "FreeRTOS.h"
#include "task.h"
#include "gptp_gm_ep.h"         /* gptp_is_ready() */
#include <string.h>
#include "gptp_feature.h"
#include "tas_feature.h"
#include "lwip_feature.h"
#if APP_FEATURE_JOINT_BUILD
 #include "joint_feature.h"
#endif
#if APP_FEATURE_FP_BUILD
 #include "fp_feature.h"
#endif
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"
#include "types.h"            /* st_master_selection_information_t, for the grandmaster priority1 */
#include "bmca.h"
#include "data_sets.h"       /* read_priority1() */

extern st_master_selection_information_t g_master_selection[];

static app_feature_t g_features[APP_FEATURE_COUNT] =
{
    [APP_FEATURE_GPTP] =
    {
        .p_name       = "gptp",
        .build_enabled = (APP_FEATURE_GPTP_BUILD == 1),
        .running      = false,
        .p_start      = gptp_feature_start,
        .p_stop       = gptp_feature_stop,
    },
    [APP_FEATURE_TAS] =
    {
        .p_name       = "tas",
        .build_enabled = (APP_FEATURE_TAS_BUILD == 1),
        .running      = false,
        .p_start      = tas_feature_start,
        .p_stop       = tas_feature_stop,
    },
    [APP_FEATURE_LWIP] =
    {
        .p_name       = "lwip",
        .build_enabled = (APP_FEATURE_LWIP_BUILD == 1),
        .running      = false,
        .p_start      = lwip_feature_start,
        .p_stop       = lwip_feature_stop,
    },
#if APP_FEATURE_JOINT_BUILD
    [APP_FEATURE_JOINT] =
    {
        .p_name       = "joint",
        .build_enabled = true,
        .running      = false,
        .p_start      = joint_feature_start,
        .p_stop       = joint_feature_stop,
    },
#endif
#if APP_FEATURE_FP_BUILD
    [APP_FEATURE_FP] =
    {
        .p_name       = "fp",
        .build_enabled = true,
        .running      = false,
        .p_start      = fp_feature_start,
        .p_stop       = fp_feature_stop,
    },
#endif
};

static void autostart_reset(void);

void app_feature_registry_init(void)
{
    /* Unconditional, and first: installs the RX pump (app_ether.c) that gptp_read() (hw_adapt.c) delegates
     * to. This MUST run before the gPTP RX task can exist -- that task is only ever created from inside
     * gptp_service_tick(), reached through gptp_thread_entry()'s wait on gptp_feature_start(), which in turn
     * is only reachable through app_feature_enable(APP_FEATURE_GPTP, ...) below or a later "enable gptp"
     * console command -- both strictly after this line runs. Without the pump installed, gptp_read() falls
     * back to treating every received frame as PTP, including feeding non-PTP frames into the 802.1AS
     * parser's unguarded Pdelay path (see hw_adapt.h). */
    app_ether_rx_init();

    autostart_reset();
    app_feature_enable(APP_FEATURE_GPTP, APP_FEATURE_GPTP_DEFAULT_ON == 1);
    app_feature_enable(APP_FEATURE_TAS, APP_FEATURE_TAS_DEFAULT_ON == 1);
    app_feature_enable(APP_FEATURE_LWIP, APP_FEATURE_LWIP_DEFAULT_ON == 1);
#if APP_FEATURE_JOINT_BUILD
    app_feature_enable(APP_FEATURE_JOINT, APP_FEATURE_JOINT_DEFAULT_ON == 1);
#endif
#if APP_FEATURE_FP_BUILD
    app_feature_enable(APP_FEATURE_FP, APP_FEATURE_FP_DEFAULT_ON == 1);
#endif
}

/* Auto-start after boot: gPTP is already on. Once the BMCA election has stayed the same for AUTO_ROLE_STABLE_MS, TAS
 * is requested (it waits for the clock to lock by itself), and AUTO_JOINT_DELAY_MS later Joint starts, commanding
 * every slot (joint_feature.c default target). A Joint that latched its role before the election finished, or
 * before "gptp prio" changed it, is restarted when the election says otherwise for AUTO_ROLE_FOLLOW_MS. Anything
 * the user switches off by hand stays off: only a Joint that is running is ever restarted. */
#define AUTO_ROLE_STABLE_MS   (3000U)
#define AUTO_JOINT_DELAY_MS   (6000U)
#define AUTO_ROLE_FOLLOW_MS   (3000U)

/* lwIP: started by itself once a deliberately prioritised grandmaster has been in charge for AUTO_ROLE_STABLE_MS (the
 * rig convention: "gptp prio 100" on the Master; every board boots at 248). lwIP latches its role (GM / Slave / Bridge)
 * once, from the election, and cannot be torn down, so it must not start before the election is final -- a Master
 * started at boot would latch the Slave role. Typing "disable lwip" afterwards keeps it off. */
#define AUTO_LWIP_BOOT_PRIO1  (248U)

typedef struct st_autostart
{
    uint8_t      stage;                 /* 0 waiting for a stable election, 1 TAS requested, 2 Joint started */
    bool         seen_valid;
    uint8_t      seen_role;             /* joint_role_t the election showed when it began to be stable */
    uint32_t     seen_ms;
    uint32_t     stage_ms;
    uint32_t     differ_ms;             /* 0 = Joint agrees with the election */
    uint32_t     lwip_seen_ms;          /* 0 = no prioritised grandmaster seen yet */
    bool         lwip_done;
} autostart_t;

static autostart_t s_auto BSP_PLACE_IN_SECTION(".stcm");   /* .dtcm is not initialised: see app_feature_registry_init() */

static void autostart_reset(void)
{
    memset(&s_auto, 0, sizeof(s_auto));
}

void app_feature_autostart_poll(void)
{
#if (APP_FEATURE_AUTOSTART_TAS_JOINT && APP_FEATURE_JOINT_BUILD)
    uint32_t     now  = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ) | 1U;   /* never 0 */
    joint_role_t bmca = gptp_is_ready() ? joint_feature_get_bmca_role() : JOINT_ROLE_AUTO;

    if ((!s_auto.lwip_done) && gptp_is_ready())
    {
        uint8_t gm_prio  = g_master_selection[0].gm_priority.system_identity.priority1;
        uint8_t own_prio = 255U;

        (void) read_priority1(0U, &own_prio);
        if ((gm_prio < AUTO_LWIP_BOOT_PRIO1) || (own_prio < AUTO_LWIP_BOOT_PRIO1))
        {
            if (0U == s_auto.lwip_seen_ms)
            {
                s_auto.lwip_seen_ms = now;
            }
            else if ((now - s_auto.lwip_seen_ms) >= AUTO_ROLE_STABLE_MS)
            {
                (void) app_feature_enable(APP_FEATURE_LWIP, true);
                s_auto.lwip_done = true;
            }
        }
        else
        {
            s_auto.lwip_seen_ms = 0U;
        }
    }

    if (0U == s_auto.stage)
    {
        if (JOINT_ROLE_AUTO == bmca)
        {
            s_auto.seen_valid = false;
            return;
        }
        if ((!s_auto.seen_valid) || ((uint8_t) bmca != s_auto.seen_role))
        {
            s_auto.seen_valid = true;
            s_auto.seen_role  = (uint8_t) bmca;
            s_auto.seen_ms    = now;
            return;
        }
        if ((now - s_auto.seen_ms) >= AUTO_ROLE_STABLE_MS)
        {
            (void) app_feature_enable(APP_FEATURE_TAS, true);
            s_auto.stage    = 1U;
            s_auto.stage_ms = now;
        }
        return;
    }

    if (1U == s_auto.stage)
    {
        if ((now - s_auto.stage_ms) >= AUTO_JOINT_DELAY_MS)
        {
            joint_feature_set_default_target(JOINT_TARGET_ALL);
            (void) app_feature_enable(APP_FEATURE_JOINT, true);
            s_auto.stage     = 2U;
            s_auto.differ_ms = 0U;
        }
        return;
    }

    /* stage 2: keep Joint's role in line with the election */
    if ((!g_features[APP_FEATURE_JOINT].running) || (JOINT_ROLE_AUTO == bmca) || (bmca == joint_feature_get_role()))
    {
        s_auto.differ_ms = 0U;
        return;
    }
    if (0U == s_auto.differ_ms)
    {
        s_auto.differ_ms = now;
    }
    else if ((now - s_auto.differ_ms) >= AUTO_ROLE_FOLLOW_MS)
    {
        SEGGER_RTT_printf(0, "[joint] gPTP role changed -- restarting Joint\r\n");
        (void) app_feature_enable(APP_FEATURE_JOINT, false);
        (void) app_feature_enable(APP_FEATURE_JOINT, true);
        s_auto.differ_ms = 0U;
    }
#endif
}

bool app_feature_enable(app_feature_id_t id, bool enable)
{
    if ((id >= APP_FEATURE_COUNT) || (!g_features[id].build_enabled))
    {
        return false;
    }

    app_feature_t * p_feature = &g_features[id];

    if (enable && (!p_feature->running))
    {
        p_feature->p_start();
        p_feature->running = true;
    }
    else if ((!enable) && p_feature->running)
    {
        p_feature->p_stop();
        p_feature->running = false;
    }

    return true;
}

bool app_feature_is_running(app_feature_id_t id)
{
    if (id >= APP_FEATURE_COUNT)
    {
        return false;
    }

    return g_features[id].running;
}

void app_feature_print_status(void)
{
    for (int i = 0; i < APP_FEATURE_COUNT; i++)
    {
        SEGGER_RTT_printf(0, "  %-10s : %-9s %s\r\n",
                           g_features[i].p_name,
                           g_features[i].build_enabled ? "BUILT" : "NOT BUILT",
                           g_features[i].running ? "RUNNING" : "STOPPED");
    }
}
