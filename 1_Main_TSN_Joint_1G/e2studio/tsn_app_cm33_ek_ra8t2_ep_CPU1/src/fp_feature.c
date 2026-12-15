/***********************************************************************************************************************
 * File Name    : fp_feature.c
 * Description  : Frame preemption status report and Joint test stimulus -- see fp_feature.h for why this does not
 *                switch the hardware.
 *
 *   Reads only: the const generated configuration (g_rmac_phy*_cfg / g_layer3_switch0_cfg .p_extend) and the
 *   verification flag the layer3_switch driver keeps in g_layer3_switch0_ctrl. Nothing here writes a register.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "app_features_cfg.h"

#if APP_FEATURE_FP_BUILD

#include "fp_feature.h"
#include "hal_data.h"
#include "r_layer3_switch.h"
#include "r_rmac_phy.h"
#include "log_format.h"
#include "SEGGER_RTT/SEGGER_RTT.h"

#if APP_FEATURE_JOINT_BUILD
 #include "joint_feature.h"
#endif

#define FP_PORT_COUNT   (2U)

/* In STCM (the CM33's core-local RAM) so this file adds nothing to .bss; zero (= false) after reset. */
static volatile bool s_fp_active BSP_PLACE_IN_SECTION(".stcm");

static void fp_set_stimulus(bool full_size)
{
#if APP_FEATURE_JOINT_BUILD
    joint_feature_set_fp_stimulus(full_size);
#else
    (void) full_size;
#endif
}

void fp_feature_start(void)
{
    s_fp_active = true;
    fp_set_stimulus(true);
    fp_feature_print_status();
}

void fp_feature_stop(void)
{
    s_fp_active = false;
    fp_set_stimulus(false);
}

bool fp_feature_is_active(void)
{
    return s_fp_active;
}

void fp_feature_print_status(void)
{
    rmac_phy_extended_cfg_t const * const    p_phy_ext[FP_PORT_COUNT] =
    {
        (rmac_phy_extended_cfg_t const *) g_rmac_phy0_cfg.p_extend,
        (rmac_phy_extended_cfg_t const *) g_rmac_phy1_cfg.p_extend,
    };
    layer3_switch_extended_cfg_t const * const p_sw_ext =
        (layer3_switch_extended_cfg_t const *) g_layer3_switch0_cfg.p_extend;

    SEGGER_RTT_printf(0, LOG_BANNER "[FP]\r\n");

    for (uint32_t port = 0U; port < FP_PORT_COUNT; port++)
    {
        bool const cfg_enabled = (NULL != p_phy_ext[port]) && p_phy_ext[port]->frame_preemption_enable;

        SEGGER_RTT_printf(0, "port%u: config verify=%s  link verified=%s  preemptable queues=0x%02x  fragment=%u\r\n",
                          (unsigned) port,
                          cfg_enabled ? "on" : "OFF",
                          g_layer3_switch0_ctrl.frame_preemption_available[port] ? "yes" : "no",
                          (unsigned) p_sw_ext->ipv_queue_preemptable_bitmask[port],
                          (unsigned) p_sw_ext->frame_preemption_fragment_size[port]);
    }

    SEGGER_RTT_printf(0, "Joint stimulus: %s frames\r\n", s_fp_active ? "full-size" : "normal");
    SEGGER_RTT_printf(0, "hardware preemption needs verify=on and a non-zero queue mask in the configuration "
                         "(Configurator), see app_features_cfg.h\r\n");
    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

#endif /* APP_FEATURE_FP_BUILD */
