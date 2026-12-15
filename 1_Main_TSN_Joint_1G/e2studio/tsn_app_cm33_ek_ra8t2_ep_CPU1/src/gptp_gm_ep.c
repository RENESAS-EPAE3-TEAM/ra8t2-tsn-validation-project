/***********************************************************************************************************************
 * File Name    : gptp_gm_ep.c
 * Description  : Grand Master ESWM initialization for RA8T2.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/

#include "gptp_gm_ep.h"
#include "data_sets.h"
#include "bmca.h"
#include "board_mac.h"
#include "log_format.h"
#include "servo_dbg.h"

/* Mean link delay threshold in ns (default is 800). See gptp_gm_init(). */
#define GPTP_LINK_DELAY_THRESHOLD_NS (5000U)

extern uint8_t                           g_sync_state[];
extern st_domain_information_t           g_domains[];
extern uint8_t                           instance_using_hardware_clock;
extern st_master_selection_information_t g_master_selection[];

/* Non-static, defined in ra_gen/gptp_thread.c (external linkage, just not
 * declared in gptp_thread.h -- "do not edit" generated file, so declare our
 * own extern instead of adding to it). */
extern uint8_t g_ether0_mac_address[6];
extern uint8_t g_ether1_mac_address[6];
extern volatile uint32_t g_cpu1_diag[12];   /* gptp_thread_entry.c */

/* priority1 is a run-time BMCA setting. Keep its value in application state
 * so RTT diagnostics can report it without reading middleware internals. */
static volatile bool    s_gptp_ready       = false;
static volatile uint8_t s_local_priority1  = GPTP_DEFAULT_PRIORITY;

static bool gptp_apply_local_priority(uint8_t priority1)
{
    uint8_t api_result;

    /* modify 2026-09-27: fixed a double port_state_selection() call here.
     *
     * set_priority_1() -> update_priority1() -> process_configuration_change()
     * (data_sets.c, case index_priority1) already calls port_state_selection()
     * itself once the new priority1 is written to system_priority. That single
     * call only retriggers Announce/Sync TX if selected[port]==false or
     * sync_state changed (bmca.c's port_state_selection(), the condition on
     * g_master_selection[instance].selected[port_index]) -- a node already in
     * MASTER state with selected[port]==true (set unconditionally at the end
     * of every prior port_state_selection() call) does NOT get a fresh
     * Announce just because priority1 changed underneath it.
     *
     * The previous version of this function cleared selected[port] AFTER
     * set_priority_1() and then called port_state_selection() a second time by
     * hand to force that retrigger. Nothing changes between the two calls
     * (same system_priority, same peer data), so the second call is a pure
     * duplicate BMCA pass whose only effect is queuing Announce/Sync
     * generation and restarting the TX/RX-timeout timers a second time back
     * to back -- right at the moment "gptp prio" is used on multiple boards
     * during initial convergence (readme Step 1). That double-fire is a
     * plausible source of the boards contesting master role instead of
     * converging cleanly.
     *
     * Fix: clear selected[port] BEFORE set_priority_1(), so the ONE
     * port_state_selection() call already inside it sees selected==false and
     * retriggers Announce correctly -- no second call needed. */
    for (uint8_t i = 1; i <= NUMBER_OF_INSTANCES; i++)
    {
        for (uint8_t port = 0; port < NUMBER_OF_ETHERNET_PORTS; port++)
        {
            g_master_selection[i - 1U].selected[port] = false;
        }

        api_result = set_priority_1(i, priority1);
        if ((err_successful != api_result) && (err_parameter_already_set != api_result))
        {
            return false;
        }

        /* err_parameter_already_set means the value did not change, so
         * process_configuration_change() (and its port_state_selection()
         * call) never ran -- selected[port] is left cleared above until the
         * next thing that naturally calls port_state_selection() picks it up.
         * Harmless: at worst one extra Announce retrigger later, never a
         * duplicate pair back to back. */
    }

    s_local_priority1 = priority1;
    return true;
}

/***********************************************************************************************************************
 *  Function Name: gptp_gm_init
 *  Description  : Derives this board's per-port MAC from its factory unique ID, initializes the gPTP ESWM instance,
 *                 and applies the default (non-GM-candidate) BMCA priority1. Does not force this node to be
 *                 Grandmaster -- see gptp_set_local_priority() / the RTT console's "gptp prio" command.
 *  Arguments    : None.
 *  Return Value : FSP_SUCCESS   ESWM initialized and default priority applied.
 *                 Any other error code apart from FSP_SUCCESS.
 **********************************************************************************************************************/
fsp_err_t gptp_gm_init(void)
{
    fsp_err_t err = FSP_SUCCESS;

    /* One firmware image for every board: derive this board's MAC from its
     * factory unique ID instead of a per-project hardcoded value -- must run
     * BEFORE rm_gptp_eswm_init(), which opens the ether driver and reads
     * g_ether0_cfg.p_mac_address (== &g_ether0_mac_address) at that point. */
    board_mac_derive(g_ether0_mac_address, 0);
    board_mac_derive(g_ether1_mac_address, 1);

    /* Bring up the gPTP ESWM instance. */
    err = rm_gptp_eswm_init(&g_gptp_eswm0_ctrl, &g_gptp_eswm0_cfg);
    if (FSP_SUCCESS != err)
    {
        return err;
    }

    /* Do not force a priority here -- the Configurator's own priority1
     * default (set on the gPTP stack's "Domain" properties) already applies
     * once ESWM is initialized. Just read it back so RTT diagnostics report
     * the real value instead of assuming one. */
    uint8_t configured_priority1 = GPTP_DEFAULT_PRIORITY;
    (void) get_priority1(1, &configured_priority1);
    s_local_priority1 = configured_priority1;

    /* Experiment 2026-11-10 (100 Mb/s MII): the measured link delay is about 1.6 us on every link (the PHY latency is
     * not covered by RX/TX_PHY_DELAY), above the default 800 ns neighborPropDelayThresh, so as_capable never turned on and
     * every port stayed "down". Raise the threshold for both ports of instance 1. Revert = delete this block. */
    (void) set_mean_link_delay_threshold(1U, 1U, GPTP_LINK_DELAY_THRESHOLD_NS);
    (void) set_mean_link_delay_threshold(1U, 2U, GPTP_LINK_DELAY_THRESHOLD_NS);

    s_gptp_ready = true;

    return err;
}
/***********************************************************************************************************************
* End of function gptp_gm_init.
***********************************************************************************************************************/

bool gptp_set_local_priority(uint8_t priority1)
{
    if (!s_gptp_ready)
    {
        return false;
    }

    return gptp_apply_local_priority(priority1);
}

uint8_t gptp_get_local_priority(void)
{
    return s_local_priority1;
}

bool gptp_is_ready(void)
{
    return s_gptp_ready;
}

/* Diagnostic (2026-11-03): the middleware's own "Link down on Port" log is compiled out
 * (GPTP_MIDDLEWARE_CFG_LOG_ENABLE 0), and the status screen's "port up/down" is the gPTP as_capable flag, not the PHY
 * link. Print one line whenever any of these changes, so a drop can be told apart: link event (link_state_check),
 * peer-delay loss (as_capable), or a role change (sync). Polled from the terminal thread (50 ms), so a change shorter
 * than that can be missed. The previous word lives in a function-local STCM static, not in .bss (see the layout note in
 * gptp_thread_entry.c); the magic value marks "primed" because STCM is not cleared for us. */
extern uint8_t link_state_check[];

/* Link events as the driver reports them (ETHER_EVENT_LINK_ON / _OFF through gptp_link_status()). The 50 ms poll below can miss a
 * flap shorter than itself, and R_RMAC_LinkProcess() re-initialises the RX/TX descriptors on every link-up, so the count and the
 * time of the last event are kept here. Words: [0] magic, [1..2] on p0/p1, [3..4] off p0/p1, [5..6] last tick ms p0/p1, [7] total
 * already printed. Function-local STCM static (not .bss), primed by the magic because STCM is not cleared for us. */
static volatile uint32_t * link_event_store(void)
{
    static volatile uint32_t s_ev[8] BSP_PLACE_IN_SECTION(".stcm");

    if (0x4C4E4B45UL != s_ev[0])
    {
        for (uint32_t i = 1U; i < 8U; i++) { s_ev[i] = 0U; }
        s_ev[0] = 0x4C4E4B45UL;
    }
    return s_ev;
}

void gptp_link_event_note(uint8_t port, uint8_t on)
{
    volatile uint32_t * ev = link_event_store();

    if (port < 2U)
    {
        ev[(on ? 1U : 3U) + port] += 1U;
        ev[5U + port] = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ);
    }
}

/* Link health (2026-11-03). Seen on the 3-board EK chain after 8 to 42 minutes: the PHY still reports link up and the MAC still
 * counts frames, but every frame the peer sends is lost (the neighbour's RMAC shows 0 good frames and a few bad ones per second,
 * while the opposite direction is still fine). gPTP peer delay then fails, the Joint stream stops and nothing recovers until the
 * board is reset, which also re-trains the PHY link. So: once a port that had a gPTP peer has received no good frame for
 * LH_SICK_S seconds and its as_capable is gone, log the PHY registers (at most every LH_HOLDOFF_S). It must NOT restart the link: the link-up path can spin forever in R_LAYER3_SWITCH_ConfigurePort().
 * The RMAC good-frame counters clear on read, so each 1 s read is a per-second count. Words: [0] magic, [1] last ms, then per port
 * (4 each): up seconds, no-good-frame seconds, had-peer flag, bounces; and [10..11] last bounce ms. */
#define LH_MAGIC      (0x4C484C54UL)
#define LH_SICK_S     (5U)
#define LH_MIN_UP_S   (10U)
#define LH_HOLDOFF_S  (20U)

static void link_health_poll(void)
{
    static volatile uint32_t s_lh[12] BSP_PLACE_IN_SECTION(".stcm");
    static ether_instance_t const * const        k_eth[2] = { &g_ether0, &g_ether1 };
    static ether_phy_instance_t const * const    k_phy[2] = { &g_rmac_phy0, &g_rmac_phy1 };
    uint32_t now = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ);

    if (LH_MAGIC != s_lh[0])
    {
        for (uint32_t i = 1U; i < 12U; i++) { s_lh[i] = 0U; }
        s_lh[0] = LH_MAGIC;
        s_lh[1] = now;
        return;
    }
    if ((now - s_lh[1]) < 1000U) { return; }
    s_lh[1] = now;

    for (uint32_t p = 0U; p < 2U; p++)
    {
        rmac_instance_ctrl_t * c   = (rmac_instance_ctrl_t *) k_eth[p]->p_ctrl;
        volatile uint32_t *    w   = &s_lh[2U + (p * 4U)];       /* [0] up s, [1] sick s, [2] had peer, [3] bounces */
        uint32_t               good;

        if ((NULL == c) || (NULL == c->p_reg_rmac)) { continue; }
        good = c->p_reg_rmac->MRGFCE + c->p_reg_rmac->MRGFCP;     /* clear on read */

        if (LINK_DOWN == link_state_check[p]) { w[0] = 0U; w[1] = 0U; continue; }
        if (w[0] < 0xFFFFU) { w[0]++; }
        if (IS_AS_CAPABLE == g_domains[0].per_port[p].as_capable) { w[2] = 1U; }

        if (0U != good) { w[1] = 0U; continue; }
        w[1]++;

        if ((w[1] >= LH_SICK_S) && (w[0] >= LH_MIN_UP_S) && (0U != w[2]) &&
            (IS_AS_CAPABLE != g_domains[0].per_port[p].as_capable) &&
            ((0U == s_lh[10U + p]) || ((now - s_lh[10U + p]) >= (LH_HOLDOFF_S * 1000U))))
        {
            uint32_t r0 = 0U, r1 = 0U, r10 = 0U, r19 = 0U;

            taskENTER_CRITICAL();
            (void) k_phy[p]->p_api->read(k_phy[p]->p_ctrl, 0U,  &r0);
            (void) k_phy[p]->p_api->read(k_phy[p]->p_ctrl, 1U,  &r1);
            (void) k_phy[p]->p_api->read(k_phy[p]->p_ctrl, 10U, &r10);
            (void) k_phy[p]->p_api->read(k_phy[p]->p_ctrl, 19U, &r19);
            taskEXIT_CRITICAL();

            w[3]++;
            w[0] = 0U;
            w[1] = 0U;
            s_lh[10U + p] = now | 1U;
            SEGGER_RTT_printf(0, "[linkwd] p%u: link up but no good frame for %us, peer delay lost (#%lu), diagnostic only phy r0=%04x r1=%04x r10=%04x r19=%04x\r\n",
                              (unsigned) p, (unsigned) LH_SICK_S, (unsigned long) w[3],
                              (unsigned) r0, (unsigned) r1, (unsigned) r10, (unsigned) r19);
        }
    }
}

void gptp_link_watch_poll(void)
{
    static uint32_t s_lw[2] BSP_PLACE_IN_SECTION(".stcm");   /* [0] magic, [1] last packed state */
    uint32_t        cur = 0U;

    if (!s_gptp_ready) { return; }

    link_health_poll();

    for (uint32_t p = 0U; p < 2U; p++)
    {
        cur |= ((uint32_t) (LINK_DOWN != link_state_check[p]))                      << (p * 4U);
        cur |= ((uint32_t) (IS_AS_CAPABLE == g_domains[0].per_port[p].as_capable))  << ((p * 4U) + 1U);
        cur |= ((uint32_t) (0 != g_domains[0].per_port[p].ptp_port_enabled))        << ((p * 4U) + 2U);
    }
    cur |= ((uint32_t) g_sync_state[0] & 0xFU) << 8U;

    {
        volatile uint32_t * ev    = link_event_store();
        uint32_t            total = ev[1] + ev[2] + ev[3] + ev[4];

        if (total != ev[7])
        {
            SEGGER_RTT_printf(0, "[linkevt] p0 on=%lu off=%lu last=%lu ms | p1 on=%lu off=%lu last=%lu ms\r\n",
                              (unsigned long) ev[1], (unsigned long) ev[3], (unsigned long) ev[5],
                              (unsigned long) ev[2], (unsigned long) ev[4], (unsigned long) ev[6]);
            ev[7] = total;
        }
    }

    if (0x4C574154UL != s_lw[0])
    {
        s_lw[0] = 0x4C574154UL;
        s_lw[1] = cur;
        return;
    }
    if (cur != s_lw[1])
    {
        uint32_t ms = (uint32_t) (((uint64_t) xTaskGetTickCount() * 1000ULL) / configTICK_RATE_HZ);

        SEGGER_RTT_printf(0, "[linkwatch] t=%lu ms  p0 link=%u cap=%u en=%u | p1 link=%u cap=%u en=%u | sync=%u (was %u)\r\n",
                          (unsigned long) ms,
                          (unsigned) (cur & 1U), (unsigned) ((cur >> 1U) & 1U), (unsigned) ((cur >> 2U) & 1U),
                          (unsigned) ((cur >> 4U) & 1U), (unsigned) ((cur >> 5U) & 1U), (unsigned) ((cur >> 6U) & 1U),
                          (unsigned) ((cur >> 8U) & 0xFU), (unsigned) ((s_lw[1] >> 8U) & 0xFU));
        s_lw[1] = cur;
    }
}

/***********************************************************************************************************************
 *  Function Name: gptp_service_tick
 *  Description  : Services the gPTP stack for one tick: keeps the link state current, processes one RX/TX/timer
 *                 cycle, and blocks until the next tick is due. Call this in a tight loop; it never returns early.
 *  Arguments    : None.
 *  Return Value : None.
 **********************************************************************************************************************/
void gptp_service_tick(void)
{
    /* Create ptp task. */
    rm_gptp_sys_freertos_create_ptp_task(g_gptp_eswm0_ctrl.p_cfg->p_gptp_sys_port_instance->p_ctrl);

    /* Create ptp message generation task. */
    rm_gptp_sys_freertos_create_ptp_message_gen_task(g_gptp_eswm0_ctrl.p_cfg->p_gptp_sys_port_instance->p_ctrl);

    /* The porting layer's read task is deliberately NOT created: its whole body is gptp_read(), and reception
     * belongs to app_ether.c's own interrupt-driven task now. Creating it would leave a priority-7 task waking
     * 1000 times a second to call a function that returns immediately. */
}
/***********************************************************************************************************************
* End of function gptp_service_tick.
***********************************************************************************************************************/

static const char * gptp_role_name(uint8_t state)
{
    switch (state)
    {
        case SYNC_MASTER: return "MASTER";
        case SYNC_SLAVE:  return "SLAVE";
        default:          return "INIT";
    }
}

/***********************************************************************************************************************
 *  Function Name: print_gptp_status
 *  Description  : Prints this node's current role, priority1, clock offset and per-port link state to the console.
 *  Arguments    : None.
 *  Return Value : None.
 **********************************************************************************************************************/
void print_gptp_status(void)
{
    uint8_t const   instance  = 0;
    uint8_t         domain    = 0;
    uint8_t const   priority1 = gptp_get_local_priority();
    time_interval_t offset_raw = 0;
    int32_t         offset_ns;
    st_clock_identity_t const * p_gm_clock_id = &g_domains[instance].this_clock;

    (void) read_domain_number(instance, &domain);

    SEGGER_RTT_printf(0, "[cpu1] stage=%u init=0x%x phy0 e=%x %04x %04x id=%04x:%04x phy1 e=%x %04x %04x id=%04x:%04x\r\n",
                      (unsigned int) g_cpu1_diag[0], (unsigned int) g_cpu1_diag[1],
                      (unsigned int) g_cpu1_diag[2], (unsigned int) g_cpu1_diag[3], (unsigned int) g_cpu1_diag[4],
                      (unsigned int) g_cpu1_diag[5], (unsigned int) g_cpu1_diag[6],
                      (unsigned int) g_cpu1_diag[7], (unsigned int) g_cpu1_diag[8], (unsigned int) g_cpu1_diag[9],
                      (unsigned int) g_cpu1_diag[10], (unsigned int) g_cpu1_diag[11]);

    uint8_t p0_up = (IS_AS_CAPABLE == g_domains[instance].per_port[0].as_capable);
    uint8_t p1_up = (IS_AS_CAPABLE == g_domains[instance].per_port[1].as_capable);

    /* Priority 255 suppresses this node as a GM candidate. Show that state
     * explicitly instead of the middleware's internal fallback MASTER role. */
    if ((SYNC_MASTER == g_sync_state[instance]) && (255U == priority1))
    {
        SEGGER_RTT_printf(0,
                          LOG_BANNER "[gPTP D%u]\r\n",
                          domain);
        SEGGER_RTT_printf(0,
                          "WAIT_GM | prio=%u | P0=%s P1=%s\r\n",
                          priority1,
                          p0_up ? "UP" : "DOWN",
                          p1_up ? "UP" : "DOWN");
        SEGGER_RTT_printf(0, LOG_BANNER_END);
        return;
    }

    if (SYNC_SLAVE == g_sync_state[instance])
    {
        (void) read_offset_from_master(instance, &offset_raw);
        p_gm_clock_id = &g_master_selection[instance].gm_priority.system_identity.clock_identity;
    }

    /* SEGGER_RTT_printf does not support 64-bit format specifiers. */
    offset_ns = (int32_t) (offset_raw / 65536LL);

    SEGGER_RTT_printf(0, LOG_BANNER "[gPTP D%u]\r\n", domain);
    SEGGER_RTT_printf(0,
                      "%s | prio=%u | offset=%ld ns\r\n"
                      "GM=%02X:%02X:%02X:%02X:%02X:%02X:%02X:%02X | P0=%s P1=%s\r\n",
                      gptp_role_name(g_sync_state[instance]),
                      priority1,
                      (long) offset_ns,
                      p_gm_clock_id->element[0], p_gm_clock_id->element[1],
                      p_gm_clock_id->element[2], p_gm_clock_id->element[3],
                      p_gm_clock_id->element[4], p_gm_clock_id->element[5],
                      p_gm_clock_id->element[6], p_gm_clock_id->element[7],
                      p0_up ? "UP" : "DOWN",
                      p1_up ? "UP" : "DOWN");
    SEGGER_RTT_printf(0, LOG_BANNER_END);
}
/***********************************************************************************************************************
* End of function print_gptp_status.
***********************************************************************************************************************/

/***********************************************************************************************************************
 *  Function Name: gptp_dash
 *  Description  : Status screen lines for gPTP (dashboard.h): role, offset, grandmaster, priority, port links.
 **********************************************************************************************************************/
void gptp_dash(void)
{
    uint8_t const   instance  = 0;
    uint8_t const   priority1 = gptp_get_local_priority();
    uint8_t const   state     = g_sync_state[instance];
    uint8_t         p0_up     = (IS_AS_CAPABLE == g_domains[instance].per_port[0].as_capable);
    uint8_t         p1_up     = (IS_AS_CAPABLE == g_domains[instance].per_port[1].as_capable);
    time_interval_t offset_raw = 0;
    st_clock_identity_t const * p_gm = &g_domains[instance].this_clock;

    if ((SYNC_MASTER == state) && (255U == priority1))
    {
        dash_line(DASH_HEAD "GPTP" DASH_OFF "    waiting for a grandmaster");
    }
    else if (SYNC_MASTER == state)
    {
        dash_line(DASH_HEAD "GPTP" DASH_OFF "    GRANDMASTER (this board is the time source)");
    }
    else if (SYNC_SLAVE == state)
    {
        (void) read_offset_from_master(instance, &offset_raw);
        p_gm = &g_master_selection[instance].gm_priority.system_identity.clock_identity;

        int32_t offset_ns = (int32_t) (offset_raw / 65536LL);
        bool    good      = (offset_ns > -1000) && (offset_ns < 1000);

        dash_line(DASH_HEAD "GPTP" DASH_OFF "    SLAVE    clock offset %+ld ns   %s",
                  (long) offset_ns, good ? DASH_S_OK : DASH_S_CHECK);
        /* DEBUG servo counters (servo_dbg.h): syncs seen, steps (set) vs slews (adj), offset before/after the last step, lock history */
        dash_line("        servo        syncs %lu  set %lu  adj %lu  virt %lu  last %ld us  set@ %ld us  after-set %ld us  range %ld..%ld us  lock@%lu unlock %lu",
                  (unsigned long) g_servo_dbg.n_calls, (unsigned long) g_servo_dbg.n_set, (unsigned long) g_servo_dbg.n_adj,
                  (unsigned long) g_servo_dbg.n_virtual, (long) g_servo_dbg.last_off_us, (long) g_servo_dbg.last_set_off_us,
                  (long) g_servo_dbg.after_set_off_us, (long) g_servo_dbg.min_off_us, (long) g_servo_dbg.max_off_us,
                  (unsigned long) g_servo_dbg.first_lock_call, (unsigned long) g_servo_dbg.unlock_events);
    }
    else
    {
        dash_line(DASH_HEAD "GPTP" DASH_OFF "    starting");
    }

    if (dash_detail())
    {
        dash_line("        grandmaster  %02X:%02X:%02X:%02X:%02X:%02X   priority %u   port0 %s   port1 %s",
                  p_gm->element[0], p_gm->element[1], p_gm->element[2], p_gm->element[3], p_gm->element[4],
                  p_gm->element[5], priority1, p0_up ? "up" : "down", p1_up ? "up" : "down");
    }
    else
    {
        dash_line("        ports        port0 %s   port1 %s   priority %u",
                  p0_up ? "up" : (DASH_WARN "down" DASH_OFF), p1_up ? "up" : (DASH_WARN "down" DASH_OFF), priority1);
    }
}
