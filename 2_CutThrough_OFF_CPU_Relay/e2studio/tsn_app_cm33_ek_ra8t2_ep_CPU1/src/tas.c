#include <stdio.h>
#include "tas.h"
#include "app_features_cfg.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"

extern uint8_t g_sync_state[];
extern uint8_t instance_using_hardware_clock;

/* Ports carrying TAS-gated traffic. */
static const uint8_t g_tas_ports[] = { 0U, 1U };

/* ---- SCHEDULE B -- (cycle_time = 1,000,000 ns)
 * [0]     : {OPEN,200000} {OPEN,800000}  -- gPTP, open all cycle. NOT gated, see below.
 * [1]     : {CLOSE,200000} {OPEN,200000} {CLOSE,600000}  -- lwIP, from TAS_LWIP_WINDOW_*.
 * [2]..[7]: {CLOSE,400000} {OPEN,450000} {CLOSE,150000}  -- RT slot + guard band.
 *           [5] was {OPEN,1000000} (switched transit traffic, always open) until
 *           T1 2026-09-27; now gated the same as the rest of [2]..[7], retested
 *           good -- see the T1 note below g_rt_cfg.
 *           Q2 within that slot is the Joint robot demo's queue (IPV 2, set by
 *           R_RMAC_WriteWithIpv() via app_ether_tx() (app_ether.c), called
 *           from joint_feature.c, and by the VLAN100 transit entry installed
 *           below for hardware-forwarded frames).
 *
 * ######## QUEUE 0 (gPTP): HISTORY OF GATING IT ########
 *
 * CURRENT STATE (since the 2026-10-07 experiment, see g_q0_entries below): Q0 IS gated, open only
 * TAS_GPTP_WINDOW_START..END (0-200 us) of every 1 ms cycle. The text below records why gating it was
 * abandoned on 2026-09-25 (it lost asCapable on the old FSP); it is kept because the failure mechanism
 * (the TX-timestamp busy-poll in r_rmac_start_tx_queue()) was the thing to suspect if gPTP
 * degrades after a schedule change. Since 2026-10-26 that wait no longer runs with interrupts masked or
 * under the TX mutex (R_RMAC_WaitTxTimestamp(), see readme issue #8), and the gPTP frames are parsed in
 * their own task (issue #10); with a Q0 window of 0-200 us gPTP kept its offset within a few tens of ns
 * over 4 million cycles.
 *
 * Gating Q0 into 0-200 us was tried on 2026-09-25 to see whether giving gPTP the
 * head of the cycle reduced the 400-500 ns offset jitter seen with every feature
 * running. It was reverted the same day. The window did start at cycle offset 0,
 * which is the one shape that had ever worked -- a 10 us window at t=0 syncs
 * cleanly while the same 10 us at t=200 us loses sync immediately -- and it still
 * failed, just slowly:
 *
 *   - the far (2-hop) node's Joint round trip went from a ~20 us transport floor
 *     to a 3.1 ms floor with 57-78 ms outliers, then it stopped answering
 *     altogether while the controller kept sending (fb frozen, miss climbing);
 *   - the user had already seen this shape before: with Q0 gated the rig runs for
 *     a while and then loses asCapable. That prior observation is what settles it,
 *     because it is independent of this build.
 *
 * The mechanism is r_rmac_start_tx_queue(), which busy-polls a bounded loop
 * (RMAC_GET_TX_TIMESTAMP_WAIT_TIME, 10000 iterations, no delay) for the TX egress
 * timestamp immediately after queueing. The timestamp only appears once the frame
 * is physically out, so any gate that can park a PTP event frame makes that poll
 * expire and the message loses its egress timestamp. Starting at offset 0 does not
 * save it: a Sync is timer-driven and lands near the cycle start, but a Pdelay_Resp
 * goes out whenever a Pdelay_Req arrives, at an arbitrary phase, and one landing
 * just after the window closes waits most of a cycle. That is why the failure is
 * gradual and looks like a slow degradation rather than an immediate loss -- it
 * needs a Pdelay to fall in the wrong place, which happens eventually, not at once.
 * Only Sync, Pdelay_Req and Pdelay_Resp carry tx_timestamp_enable.
 *
 * Gating Q0 could not have bought much anyway: at the time, Q5 was open the
 * whole cycle and load-bearing (see below), so transit traffic contended inside
 * any gPTP window, and with preemption off (ipv_queue_preemptable_bitmask is 0)
 * a frame already on the wire at the cycle boundary delays the next Sync
 * whatever the gate says. Q5 is gated as of T1 2026-09-27 (see below); this
 * argument was about the rig as it stood on 2026-09-25 and is not re-derived.
 *
 * ######## WHY TWO ENTRIES FOR A GATE THAT NEVER CLOSES ########
 *
 * Both entries are OPEN and together they span exactly one cycle, so the gate is
 * open all cycle, the same as the single-entry list this file carried before. The
 * list is kept at two entries ON PURPOSE. g_q0_entries is initialised .data, so
 * going back to one entry would shrink .data by 8 bytes and shift every .bss object
 * by 8 -- and on this project an 8-byte .bss shift is the same class of change that
 * stops the 2-hop slave's servo converging (see app_ether.c's declaration block).
 * Reverting the gate and the layout together would leave the two confounded. This
 * way the gate is the only variable: if the far node recovers, the gate caused it.
 *
 * Collapse this back to a single {OPEN, TAS_CYCLE_TIME_NS} entry only as a
 * deliberate layout experiment, never as a tidy-up.
 *
 * The RT slot's trailing 150us all-closed guard band is sized against the 100 Mbps
 * worst case: a 1522-byte frame plus preamble and inter-frame gap is 1542 bytes,
 * 123.4us, so nothing started inside the RT window is still on the wire at the next
 * cycle boundary.
 * ---------------------------------------------------------------------- */
/* EXPERIMENT 2026-10-07 (user request): Q0 open only TAS_GPTP_WINDOW_START..END (0-200 us), closed for the
 * rest of the cycle. Same schedule that cost asCapable on 2026-09-25 (see comment above); retesting on the
 * FSP 6.7.0 port. Revert = change the second entry's state back to OPEN. Still two entries, same layout. */
/* What "closed" means in the gate lists below: with TAS_ALL_GATES_OPEN (tas.h) it is OPEN, so no gate ever holds a frame. */
#if TAS_ALL_GATES_OPEN
#define TAS_STATE_CLOSED LAYER3_SWITCH_TAS_GATE_STATE_OPEN
#else
#define TAS_STATE_CLOSED LAYER3_SWITCH_TAS_GATE_STATE_CLOSE
#endif

static layer3_switch_tas_entry_t g_q0_entries[2] = {
    { .state = LAYER3_SWITCH_TAS_GATE_STATE_OPEN,  .time = TAS_GPTP_WINDOW_END_NS - TAS_GPTP_WINDOW_START_NS },
    { .state = TAS_STATE_CLOSED, .time = TAS_CYCLE_TIME_NS - TAS_GPTP_WINDOW_END_NS },
};
static layer3_switch_tas_gate_cfg_t g_q0_cfg =
{ .initial_gate_state = LAYER3_SWITCH_TAS_GATE_STATE_OPEN, .tas_entry_num = 2, .p_tas_entry_list = g_q0_entries };

/* Q1 carries lwIP: open TAS_LWIP_WINDOW_START_NS..TAS_LWIP_WINDOW_END_NS of every cycle.
 *
 * ---- SETTLED: this gate has authority over CPU-originated traffic -----------
 * Closing Q1 for the whole cycle stopped lwIP dead -- not a frame reached the
 * peer, with Q0 and Q5 both wide open the entire time, so there was no other
 * queue to escape through. The chain therefore works end to end:
 *
 *   R_RMAC_WriteWithIpv(.., 1) -> INFO1.IPV = 1 -> ETHA TX descriptor queue 1
 *   -> TAS gate 1
 *
 * That kills three hypotheses at once, and they should not be revisited: a
 * direct-format descriptor with INFO1.DV set does NOT bypass the TAS scheduler;
 * EAIRC does not collapse every IPV onto queue 0; and nothing leaks out via the
 * permanently open Q5.
 *
 * Two side effects of that run, both real:
 *   - gPTP lost sync. Every class on a port shares one CPU-side AXI descriptor
 *     chain -- r_rmac_write() takes its queue from
 *     p_instance_ctrl->write_queue_index (r_rmac.c), which is per RMAC channel
 *     and owes nothing to internal_priority; IPV only splits the traffic later,
 *     inside ETHA. So queue 1 filled to its depth (64, ipv_queue_depth_list in
 *     common_data.c), MFWD could no longer hand descriptors over, and the stall
 *     propagated back until PTP could not get out either. A bounded queue behind
 *     a gate that never opens head-of-line blocks everything sharing the path.
 *   - It follows that a full-cycle CLOSE on any queue the CPU transmits into is
 *     never a safe diagnostic to leave running.
 *
 * ---- The arrival-phase measurement was wrong, and the reason is now known ----
 * app_ether.c's slot phases used to spread uniformly across the cycle (21.7% and
 * 20.7% inside a 20%-duty window) for the very frames this gate demonstrably
 * holds. The schedule was never the suspect; the measurement was, and its
 * unverified premise -- that the RMAC RX timestamp comes from the same timer the
 * gate control list runs on -- turns out to be false:
 *
 *   gate list      EATASC.TASTS <- tas_cfg.gptp_timer_number  = TAS_GPTP_TIMER = 1
 *   RX timestamp   MTRC.DTN     <- gptp_timer_numbers[channel] = 0
 *
 * Timer 1 is SYNCRHONIZED_CLOCK_TIMER, timer 0 is the free-running local clock.
 * Binning a timer-0 stamp against a timer-1 schedule makes the phase march at the
 * measuring board's own servo correction rate. app_ether.c now converts between
 * the domains per frame; its header carries the full note and the reason
 * gptp_timer_numbers must NOT be changed to 1 to "match".
 * -------------------------------------------------------------------------- */
static layer3_switch_tas_entry_t g_q1_entries[3] = {
    { .state = TAS_STATE_CLOSED, .time = TAS_LWIP_WINDOW_START_NS },
    { .state = LAYER3_SWITCH_TAS_GATE_STATE_OPEN,  .time = TAS_LWIP_WINDOW_END_NS - TAS_LWIP_WINDOW_START_NS },
    { .state = TAS_STATE_CLOSED, .time = TAS_CYCLE_TIME_NS - TAS_LWIP_WINDOW_END_NS },
};
static layer3_switch_tas_gate_cfg_t g_q1_cfg =
{ .initial_gate_state = TAS_STATE_CLOSED, .tas_entry_num = 3, .p_tas_entry_list = g_q1_entries };

static layer3_switch_tas_entry_t g_rt_entries[3] = {
    { .state = TAS_STATE_CLOSED, .time = TAS_RT_WINDOW_START_NS },
    { .state = LAYER3_SWITCH_TAS_GATE_STATE_OPEN,  .time = TAS_RT_WINDOW_END_NS - TAS_RT_WINDOW_START_NS },
    { .state = TAS_STATE_CLOSED, .time = TAS_CYCLE_TIME_NS - TAS_RT_WINDOW_END_NS },
};
static layer3_switch_tas_gate_cfg_t g_rt_cfg =
{ .initial_gate_state = TAS_STATE_CLOSED, .tas_entry_num = 3, .p_tas_entry_list = g_rt_entries };

/* T1, 2026-09-27: Q5 is gated to the RT window like Q2-Q7, via the loop below --
 * no dedicated always-open list for it any more.
 *
 * An earlier run had it permanently open and recorded that closing it cost sync
 * (offsets went jittery immediately). That verdict was reached under conditions
 * that no longer hold: hardware forwarding was off so the relay was CPU-based,
 * and Q0 was gated at the time -- and gating Q0 is now known to be what killed
 * the far node, which is a candidate cause for that failure too.
 *
 * Retested gated, under current conditions (Q0 ungated, no hardware forward):
 * the 2-hop slave held offset and asCapable for 60 s, outside=0. Q1/lwIP stayed
 * live as the control. Confirmed good -- the always-open case is retired. */

uint32_t g_tas_ct_gate_probe[2] BSP_PLACE_IN_SECTION(".stcm");

/* Configure and enable TAS on one egress port. */
static fsp_err_t tas_configure_port(uint8_t port, uint64_t start_ns)
{
    layer3_switch_tas_cfg_t tas_cfg = {0};
    fsp_err_t err;

    tas_cfg.gptp_timer_number     = TAS_GPTP_TIMER;
    tas_cfg.cycle_time            = TAS_CYCLE_TIME_NS;
    tas_cfg.cycle_time_start_high = (uint32_t)(start_ns >> 32);
    tas_cfg.cycle_time_start_low  = (uint32_t)(start_ns & 0xFFFFFFFFUL);

    tas_cfg.gate_cfg_list[0] = g_q0_cfg;
    tas_cfg.gate_cfg_list[1] = g_q1_cfg;
    for (uint8_t q = 2U; q < 8U; q++)
    {
        tas_cfg.gate_cfg_list[q] = g_rt_cfg;
    }
    /* Q5 keeps the g_rt_cfg the loop above already gave it -- gated to the RT
     * window, see above. */

    err = R_LAYER3_SWITCH_ConfigureTAS(&g_layer3_switch0_ctrl, port, &tas_cfg);
    if (FSP_SUCCESS != err) { return err; }

    /* The ETHA has a ninth gate, the cut-through gate, that holds MFWD cut-through (CTDFM=0) frames the
     * same way gates 0-7 hold queued frames (UM 32.3.5.2-32.3.5.4). R_LAYER3_SWITCH_ConfigureTAS() only
     * programs gates 0-7, so once TAS is enabled the cut-through gate sits at its reset state -- initial
     * state closed, no entries -- and every cut-through descriptor stays in the ETHA cut-through queue
     * (EACTDQM stuck at EACTDQDC) while the egress port never sends it.
     *
     * modify 2026-10-12 (user request): the gate follows the RT window (TAS_RT_WINDOW_START_NS..END_NS, 400-850 us)
     * like Q2-Q7 instead of staying open all cycle. With it always open, a cut-through Joint frame that the
     * ETHA held back (measured: Q7 arriving at a bridge after ~700 us with CTMT=100 us) was released at the
     * cycle boundary, inside the gPTP Q0 window (0-200 us), sharing the wire with Sync/Pdelay. Now a held frame
     * waits for the next RT window instead. Three entries {CLOSE, OPEN, CLOSE} spanning exactly one cycle,
     * initial state CLOSE, same shape as g_rt_entries. Local const tables only: no static data, so .data/.bss
     * layout does not move (see the layout warning on g_q0_entries). */
    {
        R_ETHA0_Type *   p_etha = (R_ETHA0_Type *) (R_ETHA0_BASE + ((R_ETHA1_BASE - R_ETHA0_BASE) * port));
        uint32_t         entries_used = 0U;
        /* Probe: g_tas_ct_gate_probe[0..1] = open start / end in ns (a debugger writes them before "enable tas"),
         * zero = the RT window. Used to show that the cut-through gate really holds cut-through frames. */
        const uint32_t   ct_start = (0U != g_tas_ct_gate_probe[1]) ? g_tas_ct_gate_probe[0] : TAS_RT_WINDOW_START_NS;
        const uint32_t   ct_end   = (0U != g_tas_ct_gate_probe[1]) ? g_tas_ct_gate_probe[1] : TAS_RT_WINDOW_END_NS;
        const uint32_t   ct_time_ns[3] =
        {
            ct_start,
            ct_end - ct_start,
            TAS_CYCLE_TIME_NS - ct_end
        };
        const uint32_t   ct_state[3] =
        {
            (uint32_t) TAS_STATE_CLOSED,
            (uint32_t) LAYER3_SWITCH_TAS_GATE_STATE_OPEN,
            (uint32_t) TAS_STATE_CLOSED
        };

        for (uint8_t q = 0U; q < 8U; q++)
        {
            entries_used += tas_cfg.gate_cfg_list[q].tas_entry_num;
        }

        for (uint32_t e = 0U; e < 3U; e++)
        {
            p_etha->EATASGL0_b.TASGAL = (uint32_t) p_etha->EATASC_b.TASCA + entries_used + e;
            p_etha->EATASGL1          =
                ((ct_time_ns[e] << R_ETHA0_EATASGL1_TASGTL_Pos) & R_ETHA0_EATASGL1_TASGTL_Msk) |
                ((ct_state[e] << R_ETHA0_EATASGL1_TASGSL_Pos) & R_ETHA0_EATASGL1_TASGSL_Msk);
            FSP_HARDWARE_REGISTER_WAIT(p_etha->EATASGLR_b.GL, 0);
        }

        p_etha->EATASCTENC = 2U;                        /* three entries (register holds entries - 1) */
#if TAS_ALL_GATES_OPEN
        p_etha->EATASIGSC |= R_ETHA0_EATASIGSC_TASCTIGS_Msk;    /* initial state: open */
#else
        p_etha->EATASIGSC &= ~R_ETHA0_EATASIGSC_TASCTIGS_Msk;   /* initial state: closed */
#endif

        if (1U == p_etha->EATASC_b.TASE)
        {
            p_etha->EATASC |= R_ETHA0_EATASC_TASE_Msk | R_ETHA0_EATASC_TASCC_Msk;
        }
    }

    return R_LAYER3_SWITCH_EnableTAS(&g_layer3_switch0_ctrl, port);
}

#if APP_FEATURE_JOINT_HW_FORWARD_BUILD

/***********************************************************************************************************************
 * Install the switch table rule that forwards Joint frames in hardware, so a
 * bridge board does not have to relay them through its CPU.
 *
 * Deliberately NOT enabling physical MAC-table lookup: doing so diverted
 * untagged gPTP/Pdelay off its proven ESWM path. VLAN 100 is the Joint-only
 * classifier; unknown/untagged traffic, gPTP included, is not rejected and
 * keeps its existing forwarding behavior.
 *
 * FSP VLAN entries key ONLY on VLAN ID -- destination MAC is ignored by
 * r_layer3_switch_learn_vlan_entry() -- so one VID100 membership entry covers
 * both physical ports and ESWM forwards to the opposite member port.
 * Egress mode stays NO_VLAN: a C_TAG egress mode applies to EVERY frame on
 * the port and made gPTP lose Announce/Sync. Joint frames are therefore
 * de-tagged across a bridge hop, which joint_decode_frame() expects.
 **********************************************************************************************************************/
static fsp_err_t tas_configure_joint_hw_forward(void)
{
    layer3_switch_table_cfg_t   table_cfg = {0};
    layer3_switch_table_entry_t transit_entry = {0};
    fsp_err_t                   err;

    table_cfg.port_cfg_list[GTAS_CPU_PORT].mac_table_enable   = true;
    table_cfg.port_cfg_list[GTAS_CPU_PORT].mac_address_search =
        LAYER3_SWITCH_MAC_ADDRESS_SEARCH_SOURCE_AND_DESTINATION;

    table_cfg.vlan_mode = LAYER3_SWITCH_VLAN_MODE_C_TAG;
    for (uint8_t p = 0U; p <= GTAS_CPU_PORT; p++)
    {
        table_cfg.port_cfg_list[p].vlan_table_enable = true;
        table_cfg.port_cfg_list[p].vlan_ingress_mode = LAYER3_SWITCH_VLAN_INGRESS_MODE_TAG_BASED;
        table_cfg.port_cfg_list[p].vlan_egress_mode  = LAYER3_SWITCH_VLAN_EGRESS_MODE_NO_VLAN;
    }

    /* One entry: the VID100 transit rule added right below. */
    table_cfg.unsecure_entry_maximum_num = 1U;

    err = R_LAYER3_SWITCH_ConfigureTable(&g_layer3_switch0_ctrl, &table_cfg);
    if (FSP_SUCCESS != err) { return err; }

    transit_entry.target_frame.entry_type                   = LAYER3_SWITCH_TABLE_ENTRY_TYPE_VLAN;
    transit_entry.target_frame.vlan_c_tag.id                = GTAS_JOINT_VLAN_ID;
    transit_entry.entry_cfg.entry_enable                    = true;
    transit_entry.entry_cfg.security_enable                 = true;
    transit_entry.entry_cfg.internal_priority_update_enable = true;
    transit_entry.entry_cfg.internal_priority_update_value  = GTAS_JOINT_QUEUE;
    transit_entry.entry_cfg.source_ports                    = LAYER3_SWITCH_PORT_BITMASK_PORT0 |
                                                              LAYER3_SWITCH_PORT_BITMASK_PORT1;
    transit_entry.entry_cfg.destination_ports               = LAYER3_SWITCH_PORT_BITMASK_PORT0 |
                                                              LAYER3_SWITCH_PORT_BITMASK_PORT1;

    err = R_LAYER3_SWITCH_AddTableEntry(&g_layer3_switch0_ctrl,
                                        &transit_entry.target_frame,
                                        &transit_entry.entry_cfg);
    if (FSP_SUCCESS != err) { return err; }

    SEGGER_RTT_printf(0, "[TAS] HW fwd: VLAN%u Joint P0<->P1 Q%u\r\n",
                      GTAS_JOINT_VLAN_ID, GTAS_JOINT_QUEUE);
    return FSP_SUCCESS;
}

#endif /* APP_FEATURE_JOINT_HW_FORWARD_BUILD */

/* Configure TAS with the fixed schedule on every port in g_tas_ports. */
static fsp_err_t tas_configure_all_ports(uint64_t start_ns)
{
    fsp_err_t err;

    for (uint8_t i = 0U; i < (sizeof(g_tas_ports) / sizeof(g_tas_ports[0])); i++)
    {
        err = tas_configure_port(g_tas_ports[i], start_ns);
        if (FSP_SUCCESS != err) { return err; }
    }
    return FSP_SUCCESS;
}

/* SEGGER_RTT_printf has no 64-bit conversion: format value into the caller's
 * buffer and return a pointer to the first digit. Stack buffer, no static --
 * see app_ether.c's declaration block for why this project avoids new .bss. */
static const char * tas_u64_str(uint64_t value, char * p_buf, size_t len)
{
    char * p = p_buf + len - 1U;

    *p = '\0';
    do
    {
        *--p  = (char) ('0' + (value % 10U));
        value = value / 10U;
    }
    while ((0U != value) && (p > p_buf));

    return p;
}

/* One line per queue, adjacent entries with the same state merged, e.g.
 *   "  Q1: CLOSE 0-200 | OPEN 200-400 | CLOSE 400-1000 us"
 * Built in a stack buffer and printed with one call so another thread's
 * output cannot land in the middle of the line. */
static void tas_print_gate(uint8_t queue, const layer3_switch_tas_gate_cfg_t * p_gate)
{
    char     line[96];
    int      len   = snprintf(line, sizeof(line), "  Q%u:", queue);
    uint32_t start = 0U;
    uint32_t t     = 0U;

    for (uint8_t i = 0U; i < p_gate->tas_entry_num; i++)
    {
        const layer3_switch_tas_entry_t * p_entry = &p_gate->p_tas_entry_list[i];

        t += p_entry->time;

        bool last = ((i + 1U) == p_gate->tas_entry_num);
        if (last || (p_gate->p_tas_entry_list[i + 1U].state != p_entry->state))
        {
            len += snprintf(&line[len], sizeof(line) - (size_t) len, "%s %s %lu-%lu",
                            (0U == start) ? "" : " |",
                            (LAYER3_SWITCH_TAS_GATE_STATE_OPEN == p_entry->state) ? "OPEN" : "CLOSE",
                            (unsigned long) (start / 1000U), (unsigned long) (t / 1000U));
            start = t;
        }
    }

    SEGGER_RTT_printf(0, "%s us\r\n", line);
}

/* The TAS block printed once TAS is running: cycle, cycle start, and the gate
 * schedule actually programmed (same g_q*_cfg tas_configure_port() uses). */
static void tas_print_config(uint64_t now_ns, uint64_t start_ns)
{
    char num[21];

    if (dash_is_screen())       /* the status screen shows the schedule; one line is enough here */
    {
        SEGGER_RTT_printf(0, "TAS enabled on both ports, cycle %lu us\r\n", (unsigned long) (TAS_CYCLE_TIME_NS / 1000UL));
        return;
    }

    SEGGER_RTT_printf(0, LOG_BANNER "[TAS]\r\n");
    SEGGER_RTT_printf(0, "cycle_time=%lu ns  timer=%u\r\n",
                      (unsigned long) TAS_CYCLE_TIME_NS, (unsigned) TAS_GPTP_TIMER);
    SEGGER_RTT_printf(0, "Cycle start: next cycle boundary after %lu ms\r\n",
                      (unsigned long) (TAS_START_MARGIN_NS / 1000000ULL));
    SEGGER_RTT_printf(0, "  timer now            = %s ns\r\n", tas_u64_str(now_ns, num, sizeof(num)));
    SEGGER_RTT_printf(0, "  starts after         = %s ns\r\n", tas_u64_str(start_ns - now_ns, num, sizeof(num)));
    SEGGER_RTT_printf(0, "  gate cycle starts at = %s ns\r\n\r\n", tas_u64_str(start_ns, num, sizeof(num)));

    for (uint8_t i = 0U; i < (sizeof(g_tas_ports) / sizeof(g_tas_ports[0])); i++)
    {
        SEGGER_RTT_printf(0, "Port %u TAS enabled\r\n", g_tas_ports[i]);
    }

    tas_print_gate(0U, &g_q0_cfg);
    tas_print_gate(1U, &g_q1_cfg);
    for (uint8_t q = 2U; q < 8U; q++)
    {
        tas_print_gate(q, &g_rt_cfg);
    }

    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

/* ---- Public API ----------------------------------------------------------- */

/* modify 2026-10-07 (re-applied after the tree was reset again): layer3_switch_eaei_isr() (r_layer3_switch.c)
 * calls p_instance_ctrl->p_callback with NO NULL check when an ETHA gate-error event (TASGES,
 * ETHER_SWITCH_EVENT_TAS_ERROR) fires. configuration.xml leaves the callback NULL -> call to address 0 ->
 * UsageFault INVSTATE -> HardFault (stacked PC=0, LR inside layer3_switch_eaei_isr, IPSR=0x11). Seen on the
 * transit board with 1000 B frames; being mid-chain, its death drops every neighbour's link too.
 * ISR-safe on purpose: counters only (SEGGER_RTT_printf from this ISR made it worse once). In STCM, not .bss (the
 * controller project has these four in .bss): a few bytes of .bss shift is the change that stops the 2-hop slave's
 * servo converging on this project. Zero-initialized at startup like .bss. */
static volatile uint32_t s_switch_event_count BSP_PLACE_IN_SECTION(".stcm");
static volatile uint32_t s_switch_last_event  BSP_PLACE_IN_SECTION(".stcm");
static volatile uint32_t s_switch_last_ports  BSP_PLACE_IN_SECTION(".stcm");
static volatile uint32_t s_switch_last_queue  BSP_PLACE_IN_SECTION(".stcm");

static void tas_layer3_switch_callback(ether_switch_callback_args_t * p_args)
{
    s_switch_last_event = (uint32_t) p_args->event;
    s_switch_last_ports = p_args->ports;
    s_switch_last_queue = p_args->queue_index;
    s_switch_event_count++;
}

void tas_print_last_switch_event(void)
{
    if (0U == s_switch_event_count) { return; }
    SEGGER_RTT_printf(0, "[layer3_switch] events=%lu last_event=%lu ports=0x%lx queue=%lu\r\n",
                      (unsigned long) s_switch_event_count, (unsigned long) s_switch_last_event,
                      (unsigned long) s_switch_last_ports, (unsigned long) s_switch_last_queue);
}

fsp_err_t gptp_tas_open(void)
{
    fsp_err_t err;
    err = R_LAYER3_SWITCH_Open(&g_layer3_switch0_ctrl, &g_layer3_switch0_cfg);
    if ((FSP_SUCCESS != err) && (FSP_ERR_ALREADY_OPEN != err)) { return err; }

    (void) R_LAYER3_SWITCH_CallbackSet(&g_layer3_switch0_ctrl, tas_layer3_switch_callback, NULL, NULL);
    return FSP_SUCCESS;
}

fsp_err_t gptp_tas_configure_aligned(void)
{
    uint32_t sec = 0U, nsec = 0U;
    read_time_value(0, &sec, &nsec);

    uint64_t now_ns   = ((uint64_t)sec * TAS_ONE_SECOND_NS) + nsec;
    uint64_t start_ns = now_ns + TAS_START_MARGIN_NS;
    start_ns          = (start_ns / TAS_CYCLE_TIME_NS + 1ULL) * TAS_CYCLE_TIME_NS;

    fsp_err_t err = tas_configure_all_ports(start_ns);
    if (FSP_SUCCESS == err)
    {
        SEGGER_RTT_printf(0, "[TAS] re-aligned at %u.%09u s\r\n", sec, nsec);
    }
    return err;
}

/***********************************************************************************************************************
 * gptp_tas_setup — waits for gPTP sync/timer stability then arms TAS on all configured ports.
 *
 * NOTE: this build drives the gPTP state machine via the RTOS port's own background tasks
 * (rm_gptp_sys_freertos_create_ptp_task/_read_task/_message_gen_task, started by
 * gptp_service_tick() before this runs) — so the sync/timer-stability waits below only *poll*
 * shared state via vTaskDelay and never call gptp_read()/gptp_timer_check()/gptp_send()/
 * gptp_detect_count() directly. Driving those here too would double-drive the protocol state
 * machine against the background tasks.
 **********************************************************************************************************************/
fsp_err_t gptp_tas_setup(void)
{
    fsp_err_t err;
    uint8_t   active_inst = instance_using_hardware_clock;

    /* ── Wait for gPTP synchronization ─────────────────────────────────── */
    SEGGER_RTT_printf(0, "[TAS] waiting for gPTP sync...\r\n");

    uint32_t lock_stable = 0U;
    uint32_t outer_tick  = 0U;

    while (lock_stable < TAS_SYNC_LOCK_STABLE_COUNT)
    {
        vTaskDelay(pdMS_TO_TICKS(1));

        outer_tick++;
        if (outer_tick > TAS_SYNC_TIMEOUT_OUTER)
        {
            SEGGER_RTT_printf(0, "[TAS] gPTP sync timeout -- arming TAS anyway\r\n");
            break;
        }
        if (0U != (outer_tick % 32U)) { continue; }

        if (SYNC_SLAVE == g_sync_state[active_inst])
        {
            time_interval_t offset_raw = 0;
            read_offset_from_master(active_inst, &offset_raw);
            int64_t abs_off = (offset_raw < 0) ? -offset_raw : offset_raw;

            lock_stable = (abs_off < TAS_SYNC_LOCK_THRESHOLD_RAW) ? (lock_stable + 1U) : 0U;
        }
        else
        {
            lock_stable = 0U;
        }
    }

    /* ── TASSTSR (route gate states to scope pins) ──────────────────────── */
    R_ESWM->TASSTSR_b.MSS0 = GTAS_TASSTSR_MSS0;
    R_ESWM->TASSTSR_b.MSS1 = GTAS_TASSTSR_MSS1;
    R_ESWM->TASSTSR_b.MSS2 = GTAS_TASSTSR_MSS2;
    R_ESWM->TASSTSR_b.MSS3 = GTAS_TASSTSR_MSS3;

#if APP_FEATURE_JOINT_HW_FORWARD_BUILD
    err = tas_configure_joint_hw_forward();
    if (FSP_SUCCESS != err) { return err; }
#endif

    /* ── Wait for Timer 1 to stabilize ──────────────────────────────────── */
    {
        uint32_t stable_cnt = 0U;
        uint32_t prev_sec   = 0U;
        uint32_t cur_sec    = 0U;
        uint32_t cur_nsec   = 0U;

        while (stable_cnt < TIMER_STABLE_COUNT)
        {
            vTaskDelay(pdMS_TO_TICKS(1));

            read_time_value(0, &cur_sec, &cur_nsec);
            uint32_t delta = (cur_sec >= prev_sec) ? (cur_sec - prev_sec) : 0xFFFFFFFFU;

            if (delta <= TIMER_JUMP_LIMIT_S)
            {
                stable_cnt++;
            }
            else
            {
                stable_cnt = 0U;
            }
            prev_sec = cur_sec;
        }
    }

    /* Read stable global time and compute cycle start */
    uint32_t now_sec = 0U, now_nsec = 0U;
    read_time_value(0, &now_sec, &now_nsec);

    uint64_t now_ns   = ((uint64_t)now_sec * TAS_ONE_SECOND_NS) + now_nsec;
    uint64_t start_ns = now_ns + TAS_START_MARGIN_NS;
    start_ns          = (start_ns / TAS_CYCLE_TIME_NS + 1ULL) * TAS_CYCLE_TIME_NS;

    /* ── Configure and enable TAS on all ports ──────────────────────────── */
    err = tas_configure_all_ports(start_ns);
    if (FSP_SUCCESS != err) { return err; }

    /* ── Wait until timer passes start_ns (~500 ms), then print the block ─ */
    {
        uint32_t ws = 0U, wns = 0U;
        uint64_t current_ns;
        do
        {
            vTaskDelay(pdMS_TO_TICKS(1));
            read_time_value(0, &ws, &wns);
            current_ns = ((uint64_t)ws * TAS_ONE_SECOND_NS) + wns;
        }
        while (current_ns < start_ns);
    }

    tas_print_config(now_ns, start_ns);

    return FSP_SUCCESS;
}

/* Status screen lines for the TAS schedule (dashboard.h). */
void tas_dash(void)
{
    dash_line(DASH_HEAD "TAS" DASH_OFF "     %lu us cycle:  gPTP %lu-%lu  lwIP %lu-%lu  Joint %lu-%lu  closed %lu-%lu",
              (unsigned long) (TAS_CYCLE_TIME_NS / 1000UL),
              (unsigned long) (TAS_GPTP_WINDOW_START_NS / 1000UL), (unsigned long) (TAS_GPTP_WINDOW_END_NS / 1000UL),
              (unsigned long) (TAS_LWIP_WINDOW_START_NS / 1000UL), (unsigned long) (TAS_LWIP_WINDOW_END_NS / 1000UL),
              (unsigned long) (TAS_RT_WINDOW_START_NS / 1000UL), (unsigned long) (TAS_RT_WINDOW_END_NS / 1000UL),
              (unsigned long) (TAS_RT_WINDOW_END_NS / 1000UL), (unsigned long) (TAS_CYCLE_TIME_NS / 1000UL));
}
