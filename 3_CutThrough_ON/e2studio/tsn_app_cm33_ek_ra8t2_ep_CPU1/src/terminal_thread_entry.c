/***********************************************************************************************************************
 * File Name    : terminal_thread_entry.c
 * Description  : Fixed status screen (dashboard.h) + runtime command console, both over SEGGER RTT.
 *                "log raw" brings back the old scrolling gPTP/Joint/lwIP blocks.
 *
 *   Reads over SEGGER RTT (RTT Viewer's terminal input), not a real UART --
 *   every project in this repo already links SEGGER RTT for J-Link debug
 *   output, so this needs zero extra FSP stack to build and run.
 *
 *   Commands: "status", "mac", "gptp [watch|quiet|gm|auto|prio <0..255>]",
 *   "joint [demo|peers|target <end|all|N>|role <auto|controller|responder>|align <on|off>|send ...]",
 *   "enable <name> [<name> ...]", "disable <name> [<name> ...]" where <name>
 *   is one of: gptp, tas, lwip, joint (matches app_feature_id_t in
 *   app_feature_registry.h), or "all" for every registered feature except
 *   gptp (already on at boot, and everything else depends on it).
 *   "enable joint q2 q3 ..." (2026-09-27) is a special case: narrows the
 *   controller's cyclic send to exactly the listed Q2-Q7 channels instead of
 *   the default all-six, e.g. to isolate one queue for a performance test.
 *   Plain "enable joint"/"enable all" still means all six.
 **********************************************************************************************************************/
#include "terminal_thread.h"
#include "gptp_gm_ep.h"
#include "data_sets.h"
#include "app_feature_registry.h"
#include "app_ether.h"        /* app_ether_rx_slot_print(): TAS slot evidence for lwIP */
#include "lwip_bridge_relay.h" /* lwip_nrt_set_rate(): the policer on the laptop's traffic */
#include "log_format.h"
#include "ipc_test.h"
#if APP_FEATURE_JOINT_BUILD
 #include "joint_feature.h"
#endif
#if APP_FEATURE_FP_BUILD
 #include "fp_feature.h"
#endif
#include <string.h>
#include <stdlib.h>

#define CONSOLE_LINE_MAX  (64)
#define TERMINAL_TICK_MS  (50U)
#define DASH_REFRESH_MS   (1000U)       /* the status screen is redrawn this often */

static bool s_gptp_watch_enabled = true;

static const struct
{
    const char       * p_name;
    app_feature_id_t   id;
} g_feature_names[] =
{
    { "gptp", APP_FEATURE_GPTP },
    { "tas",  APP_FEATURE_TAS },
    { "lwip", APP_FEATURE_LWIP },
#if APP_FEATURE_JOINT_BUILD
    { "joint", APP_FEATURE_JOINT },
#endif
#if APP_FEATURE_FP_BUILD
    { "fp", APP_FEATURE_FP },
#endif
};

static bool find_feature_id(const char * p_name, app_feature_id_t * p_id_out)
{
    for (int i = 0; i < (int) (sizeof(g_feature_names) / sizeof(g_feature_names[0])); i++)
    {
        if (0 == strcmp(p_name, g_feature_names[i].p_name))
        {
            *p_id_out = g_feature_names[i].id;
            return true;
        }
    }

    return false;
}

static void apply_one_feature(const char * p_name, app_feature_id_t id, bool enable)
{
    if (!app_feature_enable(id, enable))
    {
        SEGGER_RTT_printf(0, "'%s' was not compiled in (see app_features_cfg.h) -- cannot %s it.\r\n",
                           p_name, enable ? "enable" : "disable");
        return;
    }

    SEGGER_RTT_printf(0, "%s '%s'\r\n", enable ? "Enabled" : "Disabled", p_name);
}

/* One name token from "enable <name> [<name> ...]" / "disable ...". "all"
 * applies to every registered feature so "enable all" doesn't need every
 * name spelled out.
 *
 * gPTP is excluded from "all" on purpose, in both directions: it is already ON
 * at boot (APP_FEATURE_GPTP_DEFAULT_ON), so "enable all" listing it is noise,
 * and every other feature depends on it -- "disable all" taking gPTP down
 * would stop TAS and the Joint clock rather than just quiescing the optional
 * features. Name it explicitly ("disable gptp") if that is really the intent. */
static void apply_feature_command(const char * p_name, bool enable)
{
    if (0 == strcmp(p_name, "all"))
    {
        for (size_t i = 0; i < (sizeof(g_feature_names) / sizeof(g_feature_names[0])); i++)
        {
            if (APP_FEATURE_GPTP == g_feature_names[i].id)
            {
                continue;
            }
#if APP_FEATURE_FP_BUILD
            if (APP_FEATURE_FP == g_feature_names[i].id)
            {
                continue;
            }
#endif
            apply_one_feature(g_feature_names[i].p_name, g_feature_names[i].id, enable);
        }
        return;
    }

    app_feature_id_t id;
    if (!find_feature_id(p_name, &id))
    {
        SEGGER_RTT_printf(0, "Unknown feature '%s'. Try: gptp | tas | lwip | joint | fp | all\r\n", p_name);
        return;
    }

    apply_one_feature(p_name, id, enable);
}

static bool parse_priority1(const char * p_text, uint8_t * p_priority1)
{
    char *        p_end = NULL;
    unsigned long value;

    if (NULL == p_text)
    {
        return false;
    }

    value = strtoul(p_text, &p_end, 10);
    if (('\0' == p_text[0]) || ('\0' != *p_end) || (value > 255U))
    {
        return false;
    }

    *p_priority1 = (uint8_t) value;
    return true;
}

#if APP_FEATURE_JOINT_BUILD

static bool parse_u32(const char * p_text, uint32_t * p_value)
{
    char *        p_end = NULL;
    unsigned long value;

    if (NULL == p_text) { return false; }
    value = strtoul(p_text, &p_end, 0);
    if (('\0' == p_text[0]) || ('\0' != *p_end) || (value > UINT32_MAX)) { return false; }
    *p_value = (uint32_t) value;
    return true;
}

static bool parse_float_value(const char * p_text, float * p_value)
{
    char * p_end = NULL;
    float  value;

    if (NULL == p_text) { return false; }
    value = strtof(p_text, &p_end);
    if (('\0' == p_text[0]) || ('\0' != *p_end)) { return false; }
    *p_value = value;
    return true;
}

/* "q2".."q7" only -- exactly 2 chars, digit in range, nothing else. Returns
 * the bit index (0..5) joint_feature_set_active_queues() expects, i.e.
 * JOINT_STREAM_Q2+bit -- matches this project's queue_index convention
 * everywhere else (joint_feature.c's JOINT_QUEUE_STREAM_ID()). */
static bool parse_queue_token(const char * p_text, uint8_t * p_bit)
{
    if ((NULL == p_text) || ('q' != p_text[0]) || ('\0' == p_text[1]) || ('\0' != p_text[2]))
    {
        return false;
    }
    if ((p_text[1] < ('0' + JOINT_STREAM_Q2)) || (p_text[1] > ('0' + JOINT_STREAM_Q7)))
    {
        return false;
    }

    *p_bit = (uint8_t) (p_text[1] - '0' - JOINT_STREAM_Q2);
    return true;
}

/* "joint [demo | role <controller|responder1|responder2> | send <id> <cycle>
 *  <pos> <vel> <torque> <enable> <watchdog>]". p_arg/p_value were already
 *  pulled off the line by handle_line(); any further tokens come from
 *  strtok(NULL, ...) here. Returns nothing -- every path prints its own
 *  result or usage line. */
static void handle_joint_command(const char * p_arg, char * p_value)
{
    /* Short RTT-friendly test command. The SEGGER RTT down buffer is only 16
     * bytes, whereas a full `joint send ...` line is longer. This creates the
     * same two API commands without changing the wire format. */
    if ((NULL != p_arg) && (0 == strcmp(p_arg, "demo")))
    {
        joint_command_t command = {0};

        command.cycle_id        = 42U;
        command.target_position = 1.25F;
        command.target_velocity = 0.50F;
        command.target_torque   = 0.10F;
        command.enable          = 1U;
        command.watchdog        = 7U;
        (void) joint_feature_submit_command(0U, JOINT_STREAM_Q2, &command);

        command.cycle_id        = 43U;
        command.target_position = -0.75F;
        command.target_velocity = 0.25F;
        command.target_torque   = 0.20F;
        command.watchdog        = 8U;
        (void) joint_feature_submit_command(1U, JOINT_STREAM_Q2, &command);

        SEGGER_RTT_printf(0, "joint demo queued: J0 cycle42, J1 cycle43\r\n");
        return;
    }

    if ((NULL != p_arg) && (0 == strcmp(p_arg, "peers")))
    {
        joint_peer_info_t peer;
        bool              any = false;

        for (uint8_t i = 0; i < JOINT_FEATURE_MAX_JOINTS; i++)
        {
            if (!joint_feature_get_peer(i, &peer)) { continue; }
            any = true;
            SEGGER_RTT_printf(0, "  j%u %02X%02X%02X%02X%02X%02X%02X%02X p%u %s %s\r\n",
                               i,
                               peer.uid[0], peer.uid[1], peer.uid[2], peer.uid[3],
                               peer.uid[4], peer.uid[5], peer.uid[6], peer.uid[7],
                               peer.port,
                               (JOINT_NODE_END == peer.node_kind) ? "end" : "transit",
                               peer.assigned ? "OK" : "pending");
        }
        if (!any)
        {
            uint8_t uid[JOINT_UID_LEN];
            joint_feature_get_own_uid(uid);
            SEGGER_RTT_printf(0, "no peers. own uid %02X%02X%02X%02X%02X%02X%02X%02X id=%u\r\n",
                               uid[0], uid[1], uid[2], uid[3], uid[4], uid[5], uid[6], uid[7],
                               joint_feature_get_own_id());
        }
        return;
    }

    if ((NULL != p_arg) && (0 == strcmp(p_arg, "target")))
    {
        uint32_t slot;

        if (NULL == p_value)
        {
            uint8_t current = joint_feature_get_default_target();
            if (JOINT_TARGET_END == current)      { SEGGER_RTT_printf(0, "joint target: end\r\n"); }
            else if (JOINT_TARGET_ALL == current) { SEGGER_RTT_printf(0, "joint target: all\r\n"); }
            else                                  { SEGGER_RTT_printf(0, "joint target: j%u\r\n", current); }
            return;
        }

        if (0 == strcmp(p_value, "end"))
        {
            joint_feature_set_default_target(JOINT_TARGET_END);
            SEGGER_RTT_printf(0, "joint target: end of chain\r\n");
        }
        else if (0 == strcmp(p_value, "all"))
        {
            joint_feature_set_default_target(JOINT_TARGET_ALL);
            SEGGER_RTT_printf(0, "joint target: all slots\r\n");
        }
        else if (parse_u32(p_value, &slot) && (slot < JOINT_FEATURE_MAX_JOINTS))
        {
            joint_feature_set_default_target((uint8_t) slot);
            SEGGER_RTT_printf(0, "joint target: j%lu\r\n", (unsigned long) slot);
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint target <end|all|0..%u>\r\n", JOINT_FEATURE_MAX_JOINTS - 1U);
        }
        return;
    }

    /* "joint pace|apply [on|off]", "joint safe [ms]" -- the real-time services, see joint_feature.h. */
    if ((NULL != p_arg) && ((0 == strcmp(p_arg, "pace")) || (0 == strcmp(p_arg, "apply"))))
    {
        bool is_pace = (0 == strcmp(p_arg, "pace"));

        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint %s: %s\r\n", p_arg,
                              (is_pace ? joint_feature_get_pace() : joint_feature_get_apply()) ? "on" : "off");
        }
        else if ((0 == strcmp(p_value, "on")) || (0 == strcmp(p_value, "off")))
        {
            bool on = (0 == strcmp(p_value, "on"));

            if (is_pace) { joint_feature_set_pace(on); } else { joint_feature_set_apply(on); }
            SEGGER_RTT_printf(0, "joint %s: %s\r\n", p_arg, p_value);
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint %s <on|off>\r\n", p_arg);
        }
        return;
    }

    if ((NULL != p_arg) && (0 == strcmp(p_arg, "safe")))
    {
        uint32_t ms;

        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint safe: %lu ms (0 = off)\r\n", (unsigned long) joint_feature_get_safe_timeout_ms());
        }
        else if (parse_u32(p_value, &ms))
        {
            joint_feature_set_safe_timeout_ms(ms);
            SEGGER_RTT_printf(0, "joint safe: %lu ms\r\n", (unsigned long) ms);
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint safe <ms>\r\n");
        }
        return;
    }

    /* "joint phase [<us>|0]" -- test knob: start sending at <us> into the cycle (0 = default 405). */
    if ((NULL != p_arg) && (0 == strcmp(p_arg, "phase")))
    {
        uint32_t us;

        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint phase: %lu us\r\n", (unsigned long) joint_feature_get_pace_phase_us());
        }
        else if (parse_u32(p_value, &us))
        {
            joint_feature_set_pace_phase_us(us);
            SEGGER_RTT_printf(0, "joint phase: %lu us\r\n", (unsigned long) joint_feature_get_pace_phase_us());
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint phase <us 0..999>\r\n");
        }
        return;
    }

    /* "joint align [on|off]" -- park the cyclic COMMAND on the TAS RT window's
     * opening edge, or transmit whenever the task happens to run. Both halves of
     * that comparison on one binary; see joint_feature_set_tx_align(). */
    if ((NULL != p_arg) && (0 == strcmp(p_arg, "align")))
    {
        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint align: %s\r\n",
                              joint_feature_get_tx_align() ? "on" : "off");
        }
        else if (0 == strcmp(p_value, "on"))
        {
            joint_feature_set_tx_align(true);
            SEGGER_RTT_printf(0, "joint align: on (TX parked on the RT gate edge)\r\n");
        }
        else if (0 == strcmp(p_value, "off"))
        {
            joint_feature_set_tx_align(false);
            SEGGER_RTT_printf(0, "joint align: off (TX wherever the task runs)\r\n");
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint align <on|off>\r\n");
        }
        return;
    }

    /* "joint batch [on|off]" -- one broadcast COMMAND frame for all joints, or one frame per joint. */
    if ((NULL != p_arg) && (0 == strcmp(p_arg, "batch")))
    {
        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint batch: %s\r\n", joint_feature_get_batch() ? "on" : "off");
        }
        else if (0 == strcmp(p_value, "on"))
        {
            joint_feature_set_batch(true);
            SEGGER_RTT_printf(0, "joint batch: on (one COMMAND frame for all joints)\r\n");
        }
        else if (0 == strcmp(p_value, "off"))
        {
            joint_feature_set_batch(false);
            SEGGER_RTT_printf(0, "joint batch: off (one COMMAND frame per joint)\r\n");
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint batch <on|off>\r\n");
        }
        return;
    }

    /* "joint ct [on|off]" -- MFWD hardware cut-through for the JOINT_CT_STREAM (Q7) relay traffic on a
     * responder/transit board, ported from the 29_09 sibling project. See joint_feature_set_cutthrough()'s
     * header comment: the other streams keep the CPU relay and their own queue. */
    if ((NULL != p_arg) && (0 == strcmp(p_arg, "ct")))
    {
        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "joint ct: %s%s mode=%s\r\n",
                              joint_feature_get_cutthrough_enabled() ? "on" : "off",
                              joint_feature_get_cutthrough_active() ? " (armed)" : "",
                              joint_feature_get_ct_store_and_forward() ? "sf(CTDFM=1)" : "cut(CTDFM=0)");
        }
        else if (0 == strcmp(p_value, "regs"))
        {
            joint_feature_ct_dump_regs();
        }
        else if ((0 == strcmp(p_value, "mt")) || (0 == strcmp(p_value, "opt")) || (0 == strcmp(p_value, "len")))
        {
            char *   p_num = strtok(NULL, " \t\r\n");
            uint32_t num   = 0U;
            if ((NULL != p_num) && parse_u32(p_num, &num) && joint_feature_ct_tune(p_value, num))
            {
                SEGGER_RTT_printf(0, "joint ct: %s=%lu (rules cleared for mt/opt, re-learning)\r\n", p_value,
                                  (unsigned long) num);
            }
            else
            {
                SEGGER_RTT_printf(0, "Usage: joint ct <mt ns|opt mask|len 60..max>\r\n");
            }
        }
        else if (0 == strcmp(p_value, "ctq"))
        {
            char *   p_qd  = strtok(NULL, " \t\r\n");
            char *   p_dqd = strtok(NULL, " \t\r\n");
            uint32_t qd    = 0U;
            uint32_t dqd   = 0U;
            if ((NULL != p_qd) && (NULL != p_dqd) && parse_u32(p_qd, &qd) && parse_u32(p_dqd, &dqd))
            {
                joint_feature_ct_queue_cfg(qd, dqd);
                SEGGER_RTT_printf(0, "joint ct: ETHA CT queue EACTQC=%lu EACTDQDC=%lu written\r\n",
                                  (unsigned long) qd, (unsigned long) dqd);
                joint_feature_ct_dump_regs();
            }
            else
            {
                SEGGER_RTT_printf(0, "Usage: joint ct ctq <EACTQC 0..65535> <EACTDQDC 0..15>\r\n");
            }
        }
        else if (0 == strcmp(p_value, "streams"))
        {
            char *   p_m = strtok(NULL, " \t\r\n");
            uint32_t m   = 0U;

            if ((NULL != p_m) && (0 == strcmp(p_m, "all")))      { joint_feature_set_ct_streams(0x7CU); }
            else if ((NULL != p_m) && (0 == strcmp(p_m, "q7")))  { joint_feature_set_ct_streams(0U); }
            else if ((NULL != p_m) && parse_u32(p_m, &m))         { joint_feature_set_ct_streams((uint8_t) m); }

            SEGGER_RTT_printf(0, "joint ct streams: Q7 + extra mask 0x%02x (Q2-Q6 = 0x7C)\r\n",
                              (unsigned) joint_feature_get_ct_streams());
        }
        else if (0 == strcmp(p_value, "sf"))
        {
            joint_feature_set_ct_store_and_forward(true);
            SEGGER_RTT_printf(0, "joint ct: mode=sf (CTDFM=1), rules cleared, re-learning\r\n");
        }
        else if (0 == strcmp(p_value, "cut"))
        {
            joint_feature_set_ct_store_and_forward(false);
            SEGGER_RTT_printf(0, "joint ct: mode=cut (CTDFM=0), rules cleared, re-learning\r\n");
        }
        else if (0 == strcmp(p_value, "on"))
        {
            joint_feature_set_cutthrough(true);
            SEGGER_RTT_printf(0, "joint ct: on (waiting for next unicast cut-through-stream relay frame)\r\n");
        }
        else if (0 == strcmp(p_value, "off"))
        {
            joint_feature_set_cutthrough(false);
            SEGGER_RTT_printf(0, "joint ct: off (CPU relay restored)\r\n");
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint ct <on|off>\r\n");
        }
        return;
    }

    if ((NULL != p_arg) && (0 == strcmp(p_arg, "role")))
    {
        joint_role_t role;

        if (NULL == p_value)
        {
            SEGGER_RTT_printf(0, "Usage: joint role <auto|controller|responder>\r\n");
            return;
        }

        if (0 == strcmp(p_value, "auto"))
        {
            role = JOINT_ROLE_AUTO;
        }
        else if (0 == strcmp(p_value, "controller"))
        {
            role = JOINT_ROLE_CONTROLLER;
        }
        else if (0 == strcmp(p_value, "responder"))
        {
            role = JOINT_ROLE_RESPONDER;
        }
        else
        {
            SEGGER_RTT_printf(0, "Usage: joint role <auto|controller|responder>\r\n");
            return;
        }

        joint_feature_set_role(role);
        /* Two short printfs, not one long one -- SEGGER_RTT_printf's internal
         * format buffer is a fixed 64 bytes (SEGGER_RTT_Conf.h), and role name
         * plus the longer hint string combined can exceed that. */
        SEGGER_RTT_printf(0, "joint role set to '%s'\r\n", p_value);
        if (app_feature_is_running(APP_FEATURE_JOINT))
        {
            SEGGER_RTT_printf(0, "(disable joint, enable joint to apply)\r\n");
        }
        return;
    }

    if ((NULL != p_arg) && (0 == strcmp(p_arg, "send")))
    {
        char *   p_joint    = p_value;
        char *   p_cycle    = strtok(NULL, " \t\r\n");
        char *   p_position = strtok(NULL, " \t\r\n");
        char *   p_velocity = strtok(NULL, " \t\r\n");
        char *   p_torque   = strtok(NULL, " \t\r\n");
        char *   p_enable   = strtok(NULL, " \t\r\n");
        char *   p_watchdog = strtok(NULL, " \t\r\n");
        /* Optional trailing token: which of Q2-Q7 to submit on. Trailing, not
         * inserted between existing positional args, so every script written
         * against the old 7-token form still works unchanged and defaults to
         * Q2 -- the channel this command used to be hardcoded to. */
        char *   p_stream   = strtok(NULL, " \t\r\n");
        uint32_t joint_id, cycle_id, enable, watchdog, stream_id = JOINT_STREAM_Q2;
        float    target_position, target_velocity, target_torque;
        joint_command_t command = {0};

        if ((!parse_u32(p_joint, &joint_id)) ||
            (!parse_u32(p_cycle, &cycle_id)) ||
            (!parse_float_value(p_position, &target_position)) ||
            (!parse_float_value(p_velocity, &target_velocity)) ||
            (!parse_float_value(p_torque, &target_torque)) ||
            (!parse_u32(p_enable, &enable)) || (enable > 1U) ||
            (!parse_u32(p_watchdog, &watchdog)) || (watchdog > UINT8_MAX) ||
            ((NULL != p_stream) &&
             ((!parse_u32(p_stream, &stream_id)) ||
              (stream_id < JOINT_STREAM_Q2) || (stream_id > JOINT_STREAM_Q7))) ||
            (NULL != strtok(NULL, " \t\r\n")))
        {
            SEGGER_RTT_printf(0,
                              "Usage: joint send <id> <cycle> <pos> <vel> <torque> <enable:0|1> <watchdog> [stream:2..7]\r\n");
            return;
        }

        command.cycle_id        = cycle_id;
        command.target_position = target_position;
        command.target_velocity = target_velocity;
        command.target_torque   = target_torque;
        command.enable          = (uint8_t) enable;
        command.watchdog        = (uint8_t) watchdog;
        if (!joint_feature_submit_command((uint8_t) joint_id, (uint8_t) stream_id, &command))
        {
            SEGGER_RTT_printf(0, "joint send rejected (id must be 0..%u)\r\n", JOINT_FEATURE_MAX_JOINTS - 1U);
            return;
        }

        SEGGER_RTT_printf(0, "joint%lu q=%lu command queued: cycle=%lu en=%lu wd=%lu\r\n",
                          (unsigned long) joint_id, (unsigned long) stream_id, (unsigned long) cycle_id,
                          (unsigned long) enable, (unsigned long) watchdog);
        return;
    }

    SEGGER_RTT_printf(0, "Usage: joint demo | peers | target <end|all|N> | role <r> | send ...\r\n");
}

#endif /* APP_FEATURE_JOINT_BUILD */

static void handle_line(char * p_line)
{
    char * p_cmd   = strtok(p_line, " \t");
    char * p_arg   = strtok(NULL, " \t\r\n");
    char * p_value = strtok(NULL, " \t\r\n");

    if (NULL == p_cmd)
    {
        return;
    }

    if (0 == strcmp(p_cmd, "status"))
    {
        SEGGER_RTT_printf(0, LOG_BANNER "Feature status:\r\n");
        app_feature_print_status();
        extern void tas_print_last_switch_event(void);
        tas_print_last_switch_event();
        return;
    }

    if (0 == strcmp(p_cmd, "mac"))
    {
        /* ra_gen/gptp_thread.c, see board_mac.c. Both ports are printed: which
         * port a neighbour's frames actually land on decides the destination
         * MAC the Joint demo has to use, and the two differ only in byte 1. */
        extern uint8_t g_ether0_mac_address[6];
        extern uint8_t g_ether1_mac_address[6];
        SEGGER_RTT_printf(0, "MAC p0: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                           g_ether0_mac_address[0], g_ether0_mac_address[1], g_ether0_mac_address[2],
                           g_ether0_mac_address[3], g_ether0_mac_address[4], g_ether0_mac_address[5]);
        SEGGER_RTT_printf(0, "MAC p1: %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                           g_ether1_mac_address[0], g_ether1_mac_address[1], g_ether1_mac_address[2],
                           g_ether1_mac_address[3], g_ether1_mac_address[4], g_ether1_mac_address[5]);
        return;
    }

    if (0 == strcmp(p_cmd, "gptp"))
    {
        if (NULL != p_arg)
        {
            if (0 == strcmp(p_arg, "watch"))
            {
                s_gptp_watch_enabled = true;
            }
            else if (0 == strcmp(p_arg, "quiet"))
            {
                s_gptp_watch_enabled = false;
            }
            else if (0 == strcmp(p_arg, "gm"))
            {
                if (!gptp_set_local_priority(1U))
                {
                    SEGGER_RTT_printf(0, "gPTP is not ready; priority was not changed.\r\n");
                    return;
                }
                SEGGER_RTT_printf(0, "gPTP priority1=1 applied; BMCA is selecting this board as GM.\r\n");
            }
            else if (0 == strcmp(p_arg, "auto"))
            {
                if (!gptp_set_local_priority(255U))
                {
                    SEGGER_RTT_printf(0, "gPTP is not ready; priority was not changed.\r\n");
                    return;
                }
                SEGGER_RTT_printf(0, "gPTP priority1=255 applied; this board withdraws as GM candidate.\r\n");
            }
            else if (0 == strcmp(p_arg, "prio"))
            {
                uint8_t priority1;

                if ((!parse_priority1(p_value, &priority1)) || (NULL != strtok(NULL, " \t\r\n")))
                {
                    SEGGER_RTT_printf(0, "Usage: gptp prio <0..255> (0..254 GM candidate; smaller value wins)\r\n");
                    return;
                }

                if (!gptp_set_local_priority(priority1))
                {
                    SEGGER_RTT_printf(0, "gPTP is not ready; priority was not changed.\r\n");
                    return;
                }

                SEGGER_RTT_printf(0, "gPTP priority1=%u applied; BMCA re-election started.\r\n", priority1);
#if APP_FEATURE_JOINT_BUILD
                joint_feature_stats_rewarm();
#endif
            }
            else
            {
                SEGGER_RTT_printf(0, "Usage: gptp | gptp watch | gptp quiet | gptp gm | gptp auto | gptp prio <0..255>\r\n");
                return;
            }
        }

        if (!dash_is_screen())      /* the status screen already shows it */
        {
            print_gptp_status();
        }
        return;
    }

#if APP_FEATURE_JOINT_BUILD
    if (0 == strcmp(p_cmd, "joint"))
    {
        handle_joint_command(p_arg, p_value);
        return;
    }
#endif

    /* "ipc" / "ipc test [count] [window]" -- step 4 inter-core channel, see ipc_test.c. */
    if (0 == strcmp(p_cmd, "ipc"))
    {
        if ((NULL != p_arg) && (0 == strcmp(p_arg, "test")))
        {
            char *        p_window = strtok(NULL, " \t\r\n");
            unsigned long count    = (NULL != p_value) ? strtoul(p_value, NULL, 0) : 0UL;
            unsigned long window   = (NULL != p_window) ? strtoul(p_window, NULL, 0) : 0UL;

            ipc_test_run((uint32_t) count, (uint32_t) window);
            return;
        }

        ipc_test_print_status();
        return;
    }

#if APP_FEATURE_FP_BUILD
    /* "fp" -- frame-preemption status block (read-only, see fp_feature.c). "enable fp" / "disable fp" switch the
     * Joint full-size-frame stimulus. */
    if (0 == strcmp(p_cmd, "fp"))
    {
        fp_feature_print_status();
        return;
    }
#endif

#if APP_FEATURE_LWIP_BUILD
    /* "nrt [<frames per second>]" -- the policer on the laptop's traffic (lwip_bridge_relay.c); 0 = no limit. */
    if (0 == strcmp(p_cmd, "nrt"))
    {
        uint32_t pps;

        if ((NULL != p_arg) && parse_u32(p_arg, &pps)) { lwip_nrt_set_rate(pps); }
        SEGGER_RTT_printf(0, "nrt limit: %lu frames/s (over limit so far %lu)\r\n", (unsigned long) lwip_nrt_get_rate(),
                          (unsigned long) lwip_nrt_policed());
        return;
    }
#endif

    if (0 == strcmp(p_cmd, "ptp"))
    {
        if ((NULL != p_arg) && (0 == strcmp(p_arg, "reset")))
        {
            app_ether_ptp_check_reset();
            SEGGER_RTT_printf(0, "ptp check cleared\r\n");

            return;
        }

        app_ether_ptp_check_print();

        return;
    }

    /* "lwiplimit [on|off]" -- the Q1 rate limit of app_ether_tx(); "lwipflood <n>" -- test: n back-to-back 1000-byte
     * lwIP-class frames on port 1 (or 0 if port 1 has no link), to see whether a full Q1 hurts the other classes. */
    if (0 == strcmp(p_cmd, "lwiplimit"))
    {
        if ((NULL != p_arg) && ((0 == strcmp(p_arg, "on")) || (0 == strcmp(p_arg, "off"))))
        {
            app_ether_lwip_limit(0 == strcmp(p_arg, "on"));
        }
        SEGGER_RTT_printf(0, "lwiplimit: %s, dropped=%lu\r\n", app_ether_lwip_limit_get() ? "on" : "off",
                          (unsigned long) app_ether_lwip_dropped());
        return;
    }

    if (0 == strcmp(p_cmd, "lwipflood"))
    {
        extern uint8_t g_ether1_mac_address[6];

        /* The driver is zero-copy: the buffer must stay valid until the frame has left, and must be in ordinary RAM
         * (not DTCM) for the switch's DMA. Taken once from the heap and kept; the pointer sits in DTCM. */
        static uint8_t * s_flood_frame BSP_PLACE_IN_SECTION(".stcm");
        uint32_t         n    = 0U;
        uint32_t         sent = 0U;

        if ((NULL == p_arg) || (!parse_u32(p_arg, &n)))
        {
            SEGGER_RTT_printf(0, "Usage: lwipflood <frames>\r\n");
            return;
        }

        if (NULL == s_flood_frame) { s_flood_frame = (uint8_t *) pvPortMalloc(1000U); }
        if (NULL == s_flood_frame)
        {
            SEGGER_RTT_printf(0, "lwipflood: no memory\r\n");
            return;
        }

        memset(s_flood_frame, 0, 1000U);
        memset(s_flood_frame, 0xFF, 6U);                 /* broadcast */
        memcpy(&s_flood_frame[6], g_ether1_mac_address, 6U);
        s_flood_frame[12] = 0x08U;                       /* EtherType 0x0800, payload zeros */
        s_flood_frame[13] = 0x00U;

        /* "lwipflood <n> raw": the same without the rate limit (put back afterwards) -- what the limit is for. */
        bool limit_was_on = app_ether_lwip_limit_get();

        if ((NULL != p_value) && (0 == strcmp(p_value, "raw"))) { app_ether_lwip_limit(false); }

        for (uint32_t i = 0U; i < n; i++)
        {
            if (FSP_SUCCESS == app_ether_tx(1U, s_flood_frame, 1000U, APP_ETHER_CLASS_LWIP))
            {
                sent++;
            }
        }

        app_ether_lwip_limit(limit_was_on);
        SEGGER_RTT_printf(0, "lwipflood: %lu of %lu frames handed to the driver (limit %s, dropped=%lu)\r\n",
                          (unsigned long) sent, (unsigned long) n, app_ether_lwip_limit_get() ? "on" : "off",
                          (unsigned long) app_ether_lwip_dropped());
        return;
    }

    if (0 == strcmp(p_cmd, "slot"))
    {
        if ((NULL != p_arg) && (0 == strcmp(p_arg, "reset")))
        {
            app_ether_rx_slot_reset();
            SEGGER_RTT_printf(0, "slot histogram cleared\r\n");

            return;
        }

        app_ether_rx_slot_print();

        return;
    }

    /* "log [screen|raw]" -- the fixed status screen (default) or the old scrolling log. */
    if (0 == strcmp(p_cmd, "log"))
    {
        if ((NULL != p_arg) && (0 == strcmp(p_arg, "raw")))
        {
            dash_set_mode(DASH_MODE_RAW);
            SEGGER_RTT_printf(0, "log: raw (scrolling blocks every few seconds)\r\n");
        }
        else if ((NULL != p_arg) && ((0 == strcmp(p_arg, "screen")) || (0 == strcmp(p_arg, "short"))))
        {
            dash_set_mode(DASH_MODE_SCREEN);
            dash_set_detail(false);
            SEGGER_RTT_printf(0, "log: short screen\r\n");
        }
        else if ((NULL != p_arg) && (0 == strcmp(p_arg, "detail")))
        {
            dash_set_mode(DASH_MODE_SCREEN);
            dash_set_detail(true);
            SEGGER_RTT_printf(0, "log: detailed screen\r\n");
        }
        else
        {
            SEGGER_RTT_printf(0, "log is %s. Usage: log short | log detail | log raw\r\n",
                              dash_is_screen() ? (dash_detail() ? "detail" : "short") : "raw");
        }
        return;
    }

    bool enable;
    if (0 == strcmp(p_cmd, "enable"))
    {
        enable = true;
    }
    else if (0 == strcmp(p_cmd, "disable"))
    {
        enable = false;
    }
    else
    {
        SEGGER_RTT_printf(0,
                           "Unknown command '%s'. Try: status | mac | gptp | ipc [test] | joint | fp | slot [reset] | log screen|raw | enable <name> ... | disable <name> ...\r\n",
                           p_cmd);
        return;
    }

    if (NULL == p_arg)
    {
        SEGGER_RTT_printf(0, "Usage: %s <name> [<name> ...]. Try: gptp | tas | lwip | joint | all\r\n", p_cmd);
        return;
    }

#if APP_FEATURE_JOINT_BUILD
    uint8_t queue_mask       = 0U;
    bool    queue_mask_given = false;
#endif

    /* p_arg/p_value were already pulled off the line by handle_line()'s own
     * strtok() calls above -- feed those back in before pulling any further
     * names, so "enable tas lwip" (3 tokens) applies to both, in ANY order --
     * "enable tas joint q2" and "enable joint q2 tas" both work, a queue
     * token ("q2".."q7") is recognised wherever it falls in the line, not
     * only right after "joint". Collected into queue_mask instead of going
     * through apply_feature_command() (which would otherwise print "Unknown
     * feature 'q2'"); applied once, after every token on the line has been
     * looked at, via joint_feature_set_active_queues(). Only on enable --
     * "disable ... q2 ..." recognises and silently skips the token instead of
     * erroring, since "disable joint" already means "stop the whole
     * feature" and a per-queue re-narrowing is what a later "enable joint
     * qN" is for. */
    char * p_tok = p_arg;
    while (NULL != p_tok)
    {
#if APP_FEATURE_JOINT_BUILD
        uint8_t bit;
        if (parse_queue_token(p_tok, &bit))
        {
            queue_mask |= (uint8_t) (1U << bit);
            queue_mask_given = true;
        }
        else
#endif
        {
            apply_feature_command(p_tok, enable);
        }

        p_tok = (p_arg == p_tok) ? p_value : strtok(NULL, " \t\r\n");
    }

#if APP_FEATURE_JOINT_BUILD
    if (enable && queue_mask_given)
    {
        joint_feature_set_active_queues(queue_mask);
        SEGGER_RTT_printf(0, "joint queues: mask=0x%02X\r\n", queue_mask);
    }
#endif
}

/* TERMINAL THREAD entry function */
/* pvParameters contains TaskHandle_t */
void terminal_thread_entry(void *pvParameters)
{
    FSP_PARAMETER_NOT_USED (pvParameters);

    static char line_buf[CONSOLE_LINE_MAX];
    int         line_len   = 0;
    uint32_t    elapsed_ms = 0U;

    /* Status screen buffers first, so the messages the start-up below prints already land in it. */
    dash_init();

    /* Registers every feature's start/stop hooks and starts whichever ones
     * default ON in app_features_cfg.h (gPTP, by default). */
    app_feature_registry_init();

    SEGGER_RTT_printf(0, "\r\n[console] ready -- type: status | gptp prio <0..255> | enable tas joint lwip | log detail\r\n");
    if (!dash_is_screen())
    {
        SEGGER_RTT_printf(0, "> ");
    }

    while (1)
    {
        vTaskDelay(pdMS_TO_TICKS(TERMINAL_TICK_MS));

        bool redraw = false;

        app_feature_autostart_poll();
        gptp_link_watch_poll();

        elapsed_ms += TERMINAL_TICK_MS;
        if (s_gptp_watch_enabled)
        {
            if (dash_is_screen())
            {
                if (elapsed_ms >= DASH_REFRESH_MS) { redraw = true; elapsed_ms = 0U; }
            }
            else if (elapsed_ms >= STATUS_INTERVAL)
            {
                print_gptp_status();
                elapsed_ms = 0U;
            }
        }

        while (SEGGER_RTT_HasKey())
        {
            char c = (char) SEGGER_RTT_GetKey();

            if (('\r' == c) || ('\n' == c))
            {
                line_buf[line_len] = '\0';
                if (line_len > 0)
                {
                    if (!dash_is_screen()) { SEGGER_RTT_printf(0, "\r\n"); }
                    handle_line(line_buf);
                }
                line_len = 0;
                line_buf[0] = '\0';
                if (dash_is_screen()) { redraw = true; }      /* show the answer at once */
                else                  { SEGGER_RTT_printf(0, "> "); }
            }
            else if (line_len < (CONSOLE_LINE_MAX - 1))
            {
                line_buf[line_len++] = c;
            }
        }

        if (redraw && dash_is_screen())
        {
            line_buf[line_len] = '\0';
            dash_render(line_buf);
        }
    }
}
