/***********************************************************************************************************************
 * File Name    : lwip_task.c
 * Description  : lwIP task of the CM33 (CPU1) image. Ported from freertos_tsn_controller_mck_ra8t2_ep/src/
 *                main_thread_entry.c with one structural change: the controller runs this body in the Configurator
 *                generated "Main Thread" (main_thread, priority 1, 20480 B stack, started by vTaskResume from
 *                lwip_feature_start()). CPU1's configuration.xml has no such thread and may not be regenerated here,
 *                so the same body runs in a task this file creates with xTaskCreate() the first time the lwIP
 *                feature is enabled -- same priority, same stack size, taken from the FreeRTOS heap.
 *
 *                Detects this board's gPTP-BMCA role at runtime and dispatches to the matching lwIP behaviour -- no
 *                per-role image, same "one image, any board" idea as gptp_gm_ep.c's MAC-from-UniqueID /
 *                priority1-from-RTT design.
 *
 *                Role detection uses g_domains[instance].selected_state[port] (e_port_state_t, types.h), the same
 *                per-port BMCA result print_gptp_status() already reads for P0/P1 UP/DOWN:
 *                  - port0=disabled_port, port1=master_port  -> GM
 *                  - port0=disabled_port, port1=slave_port   -> Slave
 *                  - port0=slave_port,    port1=master_port  -> Bridge (port0 receives, port1 sends)
 *                Any other combination means BMCA has not settled yet (just after boot, or mid re-election after a
 *                priority1 change) -- keep polling rather than guessing.
 *
 *                Queue note: lwIP frames go out on APP_ETHER_CLASS_LWIP (ESWM Q1 in this project, its window is
 *                tas.c's TAS_LWIP_WINDOW_*), gPTP stays on Q0 -- see app_ether.h.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "app_features_cfg.h"

#if APP_FEATURE_LWIP_BUILD

#include <stdbool.h>
#include "lwip_task.h"
#include "bsp_api.h"            /* BSP_PLACE_IN_SECTION */
#include "FreeRTOS.h"
#include "task.h"
#include "gptp_gm_ep.h"
#include "types.h"
#include "sync_8021_as.h"
#include "device_properties.h"
#include "lwip_app_gm.h"
#include "lwip_app_server.h"
#include "lwip_bridge_relay.h"
#include "lwip_shared_ether.h"
#include "lwip/timeouts.h"
#include "lwip/ip4_addr.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"
#include "app_ether.h"
#include "dashboard.h"
#include "lwip_feature.h"

/* Same numbers the controller's generated main_thread carries (configuration.xml: priority 1, stack 20480 B). */
#define LWIP_TASK_PRIORITY      (1)
#define LWIP_TASK_STACK_WORDS   (20480U / sizeof(StackType_t))

#define LWIP_STATS_PERIOD_MS    (5000U)

/* Non-static, defined in ra_gen/gptp_task.c (external linkage, same pattern gptp_gm_ep.c already uses for this
 * exact symbol). */
extern st_domain_information_t g_domains[];

typedef enum e_lwip_role
{
    LWIP_ROLE_UNKNOWN = 0,
    LWIP_ROLE_GM,
    LWIP_ROLE_SLAVE,
    LWIP_ROLE_BRIDGE
} lwip_role_t;

/* In STCM (the CM33's core-local RAM) so this file adds nothing to .bss; zero (= false) after reset. */
static volatile bool s_task_created BSP_PLACE_IN_SECTION(".stcm");

static lwip_role_t detect_role(void)
{
    uint8_t const instance = 0;
    uint8_t const p0 = g_domains[instance].selected_state[0];
    uint8_t const p1 = g_domains[instance].selected_state[1];

    if ((disabled_port == p0) && (master_port == p1))
    {
        return LWIP_ROLE_GM;
    }
    if ((disabled_port == p0) && (slave_port == p1))
    {
        return LWIP_ROLE_SLAVE;
    }
    if ((slave_port == p0) && (master_port == p1))
    {
        return LWIP_ROLE_BRIDGE;
    }

    return LWIP_ROLE_UNKNOWN;
}

/* Status screen lines for lwIP (dashboard.h). The role is worked out again from the BMCA result, as at start-up. */
void lwip_dash(void)
{
    if (!lwip_feature_is_start_requested())
    {
        dash_line(DASH_HEAD "LWIP" DASH_OFF "    stopped");
        return;
    }

    switch (detect_role())
    {
        case LWIP_ROLE_GM:
            dash_line(DASH_HEAD "LWIP" DASH_OFF "    GM      UDP sent %lu (192.168.10.3)   gateway: laptop to chain %lu   chain to laptop %lu   limit %lu/s  over limit %lu  queue full %lu",
                      (unsigned long) lwip_app_gm_sent_count(),
                      (unsigned long) lwip_gm_gateway_count(0U), (unsigned long) lwip_gm_gateway_count(1U),
                      (unsigned long) lwip_nrt_get_rate(), (unsigned long) lwip_nrt_policed(),
                      (unsigned long) lwip_nrt_dropped());
            if (dash_detail())
            {
                dash_line("        rate limiter %s (dropped %lu)", app_ether_lwip_limit_get() ? "on" : "off",
                          (unsigned long) app_ether_lwip_dropped());
            }
            break;

        case LWIP_ROLE_SLAVE:
            dash_line(DASH_HEAD "LWIP" DASH_OFF "    SLAVE   192.168.10.3   UDP received %lu", (unsigned long) lwip_app_server_rx_count());
            break;

        case LWIP_ROLE_BRIDGE:
            {
                uint8_t ip[4];

                if (lwip_nrt_host_ip(ip))
                {
                    dash_line(DASH_HEAD "LWIP" DASH_OFF "    BRIDGE  %u.%u.%u.%u   UDP received %lu (lost %lu)   relayed: down %lu   up %lu   queue peak %lu dropped %lu",
                              ip[0], ip[1], ip[2], ip[3],
                              (unsigned long) lwip_nrt_host_udp_rx(), (unsigned long) lwip_nrt_host_udp_lost(),
                              (unsigned long) lwip_bridge_relay_count(0U), (unsigned long) lwip_bridge_relay_count(1U),
                              (unsigned long) lwip_nrt_peak(), (unsigned long) lwip_nrt_dropped());
                }
                else
                {
                    dash_line(DASH_HEAD "LWIP" DASH_OFF "    BRIDGE  (no address until Joint gives it a slot)   relayed: down %lu   up %lu",
                              (unsigned long) lwip_bridge_relay_count(0U), (unsigned long) lwip_bridge_relay_count(1U));
                }
            }
            break;

        default:
            dash_line(DASH_HEAD "LWIP" DASH_OFF "    waiting for the gPTP role");
            break;
    }
}

static void lwip_task_entry(void * pvParameters)
{
    FSP_PARAMETER_NOT_USED(pvParameters);

    /* BMCA needs gPTP up and a settled election before selected_state[] means anything. Poll until gptp_gm_init()
     * finished AND one of the three known role patterns appears. */
    lwip_role_t role = LWIP_ROLE_UNKNOWN;
    while (LWIP_ROLE_UNKNOWN == role)
    {
        if (gptp_is_ready())
        {
            role = detect_role();
        }
        if (LWIP_ROLE_UNKNOWN == role)
        {
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }

    ip4_addr_t ipaddr, netmask, gw, dest;
    IP4_ADDR(&netmask, 255, 255, 255, 0);
    IP4_ADDR(&gw, 0, 0, 0, 0);

    switch (role)
    {
        case LWIP_ROLE_GM:
            IP4_ADDR(&ipaddr, 192, 168, 10, 2);
            IP4_ADDR(&dest, 192, 168, 10, 3);
            SEGGER_RTT_printf(0, LOG_BANNER "[lwip] role=GM (port0=disabled, port1=master)\r\n");
            lwip_app_gm_init(&ipaddr, &netmask, &gw, &dest);
            lwip_gm_gateway_init();
            break;

        case LWIP_ROLE_SLAVE:
            IP4_ADDR(&ipaddr, 192, 168, 10, 3);
            SEGGER_RTT_printf(0, LOG_BANNER "[lwip] role=Slave (port0=disabled, port1=slave) IP 192.168.10.3\r\n");
            lwip_app_server_init(&ipaddr, &netmask, &gw);
            break;

        case LWIP_ROLE_BRIDGE:
            /* No lwIP netif for Bridge -- raw frame relay only. */
            SEGGER_RTT_printf(0, LOG_BANNER "[lwip] role=Bridge (port0=slave, port1=master)\r\n");
            lwip_bridge_relay_init();
            break;

        default:
            /* Unreachable: the loop above only exits with a known role. */
            break;
    }

    uint32_t last_stats_ms = 0;
    uint32_t last_rx_log_ms = 0;
    uint32_t last_rx_count = 0;
    while (1)
    {
        /* One log line per second while UDP datagrams are arriving (Slave and Bridge) or being sent (GM). Done here,
         * in the non-real-time thread, so the receive path stays untouched. */
        if (((sys_now() - last_rx_log_ms) >= 1000U) && (LWIP_ROLE_UNKNOWN != role))
        {
            uint32_t n = (LWIP_ROLE_GM == role)    ? lwip_app_gm_sent_count() :
                         (LWIP_ROLE_SLAVE == role) ? lwip_app_server_rx_count() : lwip_nrt_host_udp_rx();

            last_rx_log_ms = sys_now();
            if (n != last_rx_count)
            {
                if (LWIP_ROLE_GM == role)
                {
                    SEGGER_RTT_printf(0, "[udp-tx] sent total %u (+%u in the last second)\r\n", n, n - last_rx_count);
                }
                else
                {
                    uint8_t mac[6], ip[4];     /* ip is read but not printed: it would not fit */

                    lwip_udp_src_last(mac, ip);
                    /* Short on purpose: the status screen is 80 columns wide and cuts a longer line. */
                    SEGGER_RTT_printf(0, "[udp-rx] total %u +%u/s GM %u other %u src %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                                      n, n - last_rx_count, lwip_udp_src_from_gm(), lwip_udp_src_from_other(),
                                      mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
                }
                last_rx_count = n;
            }
        }

        if (LWIP_ROLE_GM == role)
        {
            lwip_app_gm_poll();
        }

        /* NO_SYS=1 build -- lwIP relies on the application to drive its timers (ARP aging, TCP retransmit, etc.)
         * instead of a tcpip thread. */
        if (LWIP_ROLE_BRIDGE != role)
        {
            sys_check_timeouts();
        }

        if ((LWIP_ROLE_SLAVE == role) || (LWIP_ROLE_BRIDGE == role))
        {
            uint32_t now_ms = sys_now();
            if (((now_ms - last_stats_ms) >= LWIP_STATS_PERIOD_MS) && !dash_is_screen())    /* the status screen shows these */
            {
                last_stats_ms = now_ms;
                if (LWIP_ROLE_SLAVE == role)
                {
                    lwip_app_server_print_stats();
                }
                else
                {
                    lwip_bridge_relay_print_stats();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

bool lwip_task_start(void)
{
    bool ok = true;

    /* Called from lwip_feature_start(), i.e. from one task at a time (the feature registry is driven by the boot
     * path and the console task), but the check-and-set is still done under a critical section so a second
     * "enable lwip" can never create a second task. */
    taskENTER_CRITICAL();
    bool const already = s_task_created;
    s_task_created = true;
    taskEXIT_CRITICAL();

    if (!already)
    {
        if (pdPASS != xTaskCreate(lwip_task_entry, "lwip", LWIP_TASK_STACK_WORDS, NULL, LWIP_TASK_PRIORITY, NULL))
        {
            s_task_created = false;
            SEGGER_RTT_printf(0, LOG_BANNER "[lwip] xTaskCreate failed (FreeRTOS heap)\r\n");
            ok = false;
        }
    }

    return ok;
}

#endif /* APP_FEATURE_LWIP_BUILD */
