/***********************************************************************************************************************
 * File Name    : gptp_thread_entry.c
 * Description  : Entry function for the RA-Configurator-generated "gPTP Thread".
 *
 *   This thread's job is small: wait until the gptp feature is enabled, run
 *   the one-time GM role setup, then idle, watching for a TAS-setup request --
 *   it does NOT run a manual gPTP pump loop (the FreeRTOS gptp_sys_port variant
 *   drives Sync/Announce/Pdelay from its own background worker tasks, created
 *   inside gptp_gm_init()/gptp_service_tick()), and it does NOT re-align the TAS
 *   cycle periodically. See the re-alignment note below for why not.
 *
 *   TAS lives here rather than in main_thread_entry.c's loop because that loop
 *   blocks until lwIP is enabled and then only reaches its periodic block for
 *   the Slave and Bridge roles -- re-alignment would silently depend on another
 *   feature and would never run on the GM, which is the board that sources the
 *   traffic. This thread already owns gptp_tas_open()/gptp_tas_setup(), already
 *   has an idle loop, and only runs once gPTP is up, which is exactly the
 *   precondition gptp_tas_configure_aligned() would need.
 **********************************************************************************************************************/
#include "gptp_thread.h"
#include "gptp_gm_ep.h"
#include "gptp_feature.h"
#include "tas.h"
#include "log_format.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "app_features_cfg.h"
#include "joint_feature.h"
#include <stdbool.h>

/* Non-static, matches ra_gen/gptp_thread.c's `TaskHandle_t gptp_thread;`
 * (external linkage, just not declared in gptp_thread.h -- "do not edit"
 * generated file, so declare our own extern instead of adding to it). */
extern TaskHandle_t gptp_thread;

/* ---- TAS cycle re-alignment: why there is none, and why that may be correct --
 * gptp_tas_setup() programs the cycle start ONCE and the gate hardware free-runs
 * its 1 ms cycle from there. That looked like an unbounded drift against PTP
 * time, because a stream the gate provably holds inside the 200-400 us window
 * arrived with a phase walking steadily upward -- about 0.7 ppm measured on the
 * 1-hop bridge, 9.4 ppm on the 2-hop slave -- and a phase sweeping linearly
 * across the cycle lands inside a 20%-duty window 20% of the time, which is the
 * flat "ungated" histogram that dominated that session.
 *
 * THAT READING WAS PROBABLY THE MEASUREMENT, NOT THE SCHEDULE. The gate and the
 * RX timestamp ran on two different gPTP timers: EATASC.TASTS = 1 (synchronized,
 * set from tas_cfg.gptp_timer_number) against MTRC.DTN = 0 (local free-running,
 * set from gptp_timer_numbers[] in ra_gen/common_data.c). The apparent drift rate
 * is then just how hard each board's own servo is pulling -- which is exactly why
 * the 2-hop slave showed ~13x the 1-hop bridge. app_ether.c now converts between
 * the two domains per frame; its header carries the full note.
 *
 * The AVTP timer the scheduler runs on is derived from the gPTP timer, so a rate
 * correction is followed, not accumulated as error. For a step correction the HUM
 * gives hardware recovery outright (32.6.1.6.1 item 4, "gPTP offset correction
 * recovery"): TAS resynchronizes at {EATASCSTM1,EATASCSTM0} + I x EATASCTM.TASOCT.
 * So re-alignment may simply not be needed. Re-measure with the converted phase
 * before building one.
 *
 * ---- If it IS still needed: ConfigureTAS must not be the call ----------------
 * Calling gptp_tas_configure_aligned() on a 5 s period HANGS ALL THREE BOARDS at
 * the first period. The cause is a register deadlock in the driver, and it is
 * NOT that the hardware refuses a live reprogram -- HUM 32.6.1.6.1 item 2 is
 * "TAS configuration change ... when TAS is set while being enabled", EATASC.TASCA
 * hands out a fresh TAS RAM address for the next configuration, and
 * R_LAYER3_SWITCH_ConfigureTAS() even ends with the matching commit:
 *
 *     if (p_etha_reg->EATASC_b.TASE == 1) { EATASC |= TASE_Msk | TASCC_Msk; }
 *
 * The deadlock is what it does FIRST (r_layer3_switch.c:1315-1320):
 *
 *     p_etha_reg->EATASRIRM_b.TASRIOG = 1U;                        // re-init TAS RAM
 *     FSP_HARDWARE_REGISTER_WAIT(p_etha_reg->EATASRIRM_b.TASRR, 1);
 *     FSP_HARDWARE_REGISTER_WAIT(p_etha_reg->EATASC_b.TASCI, 0);
 *
 * TASCI is defined as (EATASC.TASE & ~EATASSM.TASSO) | EATASC.TASCC. While TAS
 * runs steadily, TASE=1 and TASSO=1 give TASCI=0 and configuration is possible.
 * Re-initializing the RAM wipes the schedule the scheduler is executing, so TASSO
 * drops to 0, TASCI becomes (1 & ~0) | 0 = 1, and the second wait spins forever
 * -- TASCC, the only bit that could clear it, is set forty lines further down.
 * The RAM init is an enable-time step; the HUM's configuration-change flow has no
 * such step.
 *
 * A live re-align therefore belongs in tas.c as a local sequence that is
 * ConfigureTAS minus lines 1315-1317: check TASCI==0, take the learning base from
 * EATASC.TASCA, write EATASENC0..7 / EATASIGSC / EATASCSTC0,1 / EATASCTC, learn
 * the entries through EATASGL0,1 polling EATASGLR.GL, set TASTS, then commit
 * EATASC |= TASE | TASCC. The one hardware deadline is that TASCC must be set
 * before the AVTP timer reaches {EATASCSTC1,EATASCSTC0} - 2 x EATASCTC.TASACT;
 * TAS_START_MARGIN_NS is 500 ms against a 1 ms cycle, so that is not tight.
 * No FSP edit is needed, and clearing EATASC.TASE is not needed either. */

static volatile bool s_start_requested     = false;
static volatile bool s_gm_role_ready       = false;
static volatile bool s_tas_setup_requested = false;

/* Bring-up diagnostic, read by print_gptp_status() so it can be seen whenever "gptp watch" runs, not only at boot.
 * [0] stage: 1 waiting for start, 2 inside gptp_gm_init(), 3 init returned, 4 PHY dump done
 * [1] gptp_gm_init() result, [2 + 5 * port .. +4] = MDIO read error, BMCR, BMSR, ID1, ID2.
 * In STCM (core-local RAM) so .bss does not move. */
volatile uint32_t g_cpu1_diag[12] BSP_PLACE_IN_SECTION(".stcm");

/* Bring-up diagnostic: raw MDIO reads of each port's PHY (BMCR, BMSR, ID1, ID2). 0xFFFF / 0x0000 / a read error
 * means nothing answers at the configured PHY address. Locals only, so .bss does not move. */
static void gptp_phy_dump(void)
{
    ether_phy_instance_t const * const p_phy[2] = { &g_rmac_phy0, &g_rmac_phy1 };

    for (uint8_t port = 0; port < 2; port++)
    {
        uint32_t reg[4] = { 0, 0, 0, 0 };
        uint32_t const addr[4] = { 0, 1, 2, 3 };
        fsp_err_t err = R_RMAC_PHY_ChipSelect(p_phy[port]->p_ctrl, port);

        for (uint8_t i = 0; (FSP_SUCCESS == err) && (i < 4); i++)
        {
            err = R_RMAC_PHY_Read(p_phy[port]->p_ctrl, addr[i], &reg[i]);
        }
        g_cpu1_diag[2 + (5 * port)] = (uint32_t) err;
        for (uint8_t i = 0; i < 4; i++)
        {
            g_cpu1_diag[3 + (5 * port) + i] = reg[i];
        }
        SEGGER_RTT_printf(0, "[cpu1] phy%d err=0x%x BMCR=0x%04x BMSR=0x%04x ID=%04x:%04x\r\n",
                          port, (unsigned int) err, (unsigned int) reg[0], (unsigned int) reg[1],
                          (unsigned int) reg[2], (unsigned int) reg[3]);
    }
}

void gptp_thread_entry(void *pvParameters)
{
    FSP_PARAMETER_NOT_USED (pvParameters);

    /* If per-task state is ever needed here, declare it local like this rather
     * than as a file static. This task entry never returns, so a local lives for
     * the life of the firmware exactly as a static would, but it sits on the task
     * stack and adds nothing to BSS. That distinction is not cosmetic: twice in
     * one session, adding a handful of bytes of static to a source file in this
     * project cost the 2-hop slave its gPTP servo outright (offsets to +/-2 ms,
     * random sign, no convergence) while the 1-hop bridge stayed at +/-1 ns.
     * Neither addition was on any executing code path. The mechanism is placement
     * or layout, not size, and the predecessor handoff's ~1 KB figure is the
     * wrong mental model. */

    /* NOT vTaskSuspend(NULL) here -- that races against gptp_feature_start()'s
     * vTaskResume(gptp_thread): this thread and the one calling
     * app_feature_registry_init() both start at boot with no ordering
     * guarantee between them. A polling flag has no such race: it doesn't
     * matter whether gptp_feature_start() sets it before or after this loop
     * starts checking it. */
    g_cpu1_diag[0] = 1U;

    while (!s_start_requested)
    {
        vTaskDelay(pdMS_TO_TICKS(50));
    }

    g_cpu1_diag[0] = 2U;
    fsp_err_t const init_err = gptp_gm_init();
    g_cpu1_diag[1] = (uint32_t) init_err;
    g_cpu1_diag[0] = 3U;
    SEGGER_RTT_printf(0, LOG_BANNER "[cpu1] gptp_gm_init -> 0x%x\r\n", (unsigned int) init_err);

    if (FSP_SUCCESS == init_err)
    {
        /* ETHA cut-through descriptor queue depth (EACTDQDC) is only writable in CONFIG mode and the FSP
         * driver never sets it. Program it now, once the ports are open and before gPTP and TAS run, so
         * enabling the Joint feature later does not have to take the ports out of OPERATION on a live
         * network. */
#if !APP_FEATURE_JOINT_HW_FORWARD_BUILD
        joint_feature_ct_queue_cfg(0U, 8U);
#endif
        gptp_service_tick();
        s_gm_role_ready = true;
        vTaskDelay(pdMS_TO_TICKS(2000));
        gptp_phy_dump();
        g_cpu1_diag[0] = 4U;
    }

    while (1)
    {
        if (s_gm_role_ready && s_tas_setup_requested)
        {
            s_tas_setup_requested = false;

            /* Blocking: gptp_tas_setup() waits for sync + timer stability
             * (yielding via vTaskDelay) before enabling the gate control
             * lists. */
            (void) gptp_tas_open();
            (void) gptp_tas_setup();
        }

        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void gptp_feature_start(void)
{
    s_start_requested = true;   /* races safely with the polling loop above */
    vTaskResume(gptp_thread);   /* also un-suspends after a prior gptp_feature_stop() */
}

void gptp_feature_stop(void)
{
    vTaskSuspend(gptp_thread);
}

void gptp_feature_request_tas_setup(void)
{
    s_tas_setup_requested = true;
}
