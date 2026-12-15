/***********************************************************************************************************************
 * File Name    : lwip_feature.c
 * Description  : Enable/disable wrapper for the LwIP feature -- see lwip_feature.h.
 *
 *   Same pattern as gptp_feature.c: main_thread (ra_gen/main_thread.c) is
 *   created and started automatically at boot by RTOS startup code. start()/
 *   stop() just resume/suspend that already-existing task; main_thread_entry()
 *   waits on a polling flag as its first action (see main_thread_entry.c).
 *
 *   stop(): NOT a real "tear the netif/relay back down" -- same caveat as
 *   tas_feature_stop(). Once role-based bring-up has run inside
 *   main_thread_entry(), there is no public "close everything" call yet.
 **********************************************************************************************************************/
#include "lwip_feature.h"
#include "app_features_cfg.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "FreeRTOS.h"
#include "task.h"
#include "log_format.h"

#if APP_FEATURE_LWIP_BUILD
 #include "lwip_task.h"
#endif

static volatile bool s_start_requested = false;

bool lwip_feature_is_start_requested(void)
{
    return s_start_requested;
}

void lwip_feature_start(void)
{
    s_start_requested = true;
#if APP_FEATURE_LWIP_BUILD
    (void) lwip_task_start();
#endif
}

void lwip_feature_stop(void)
{
    SEGGER_RTT_printf(0, "[lwip] stop() not implemented yet -- see lwip_feature.c header\r\n");
}
