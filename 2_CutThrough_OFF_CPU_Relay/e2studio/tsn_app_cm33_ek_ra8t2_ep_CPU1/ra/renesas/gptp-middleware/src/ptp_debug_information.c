/***********************************************************************************************************************
 * Copyright [2023] Renesas Electronics Corporation and/or its affiliates.  All Rights Reserved.
 *
 * This software and documentation are supplied by Renesas Electronics Corporation and/or its affiliates and may only
 * be used with products of Renesas Electronics Corp. and its affiliates ("Renesas").  No other uses are authorized.
 * Renesas products are sold pursuant to Renesas terms and conditions of sale.  Purchasers are solely responsible for
 * the selection and use of Renesas products and Renesas assumes no liability.  No license, express or implied, to any
 * intellectual property right is granted by Renesas.  This software is protected under all applicable laws, including
 * copyright laws. Renesas reserves the right to change or discontinue this software and/or this documentation.
 * THE SOFTWARE AND DOCUMENTATION IS DELIVERED TO YOU "AS IS," AND RENESAS MAKES NO REPRESENTATIONS OR WARRANTIES, AND
 * TO THE FULLEST EXTENT PERMISSIBLE UNDER APPLICABLE LAW, DISCLAIMS ALL WARRANTIES, WHETHER EXPLICITLY OR IMPLICITLY,
 * INCLUDING WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE, AND NONINFRINGEMENT, WITH RESPECT TO THE
 * SOFTWARE OR DOCUMENTATION.  RENESAS SHALL HAVE NO LIABILITY ARISING OUT OF ANY SECURITY VULNERABILITY OR BREACH.
 * TO THE MAXIMUM EXTENT PERMITTED BY LAW, IN NO EVENT WILL RENESAS BE LIABLE TO YOU IN CONNECTION WITH THE SOFTWARE OR
 * DOCUMENTATION (OR ANY PERSON OR ENTITY CLAIMING RIGHTS DERIVED FROM YOU) FOR ANY LOSS, DAMAGES, OR CLAIMS WHATSOEVER,
 * INCLUDING, WITHOUT LIMITATION, ANY DIRECT, CONSEQUENTIAL, SPECIAL, INDIRECT, PUNITIVE, OR INCIDENTAL DAMAGES; ANY
 * LOST PROFITS, OTHER ECONOMIC DAMAGE, PROPERTY DAMAGE, OR PERSONAL INJURY; AND EVEN IF RENESAS HAS BEEN ADVISED OF THE
 * POSSIBILITY OF SUCH LOSS, DAMAGES, CLAIMS OR COSTS.
 **********************************************************************************************************************/

/**********************************************************************************************************************
 * File Name    : ptp_debug_information.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <math.h>
#include "ptp_debug_information.h"
#include "bmca.h"
#include "sync_8021_as.h"
#include "data_sets.h"

#include "rm_gptp_sys_port_internal.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define INFORMATION_OUTPUT_INTERVAL_MS     (5000)
/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern uint8_t                              g_sync_state[NUMBER_OF_INSTANCES];
extern st_domain_information_t              g_domains[NUMBER_OF_DOMAINS];
extern st_master_selection_information_t    g_master_selection[NUMBER_OF_INSTANCES];
extern uint8_t instance_using_hardware_clock;
/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
static TimerHandle_t    s_sync_information;

static void print_sync_information ();
/**********************************************************************************************************************
 * Function Name: init_sync_information_timer
 * Description  : Initialize the sync information timer to print synchronization information periodically.
 *                These function is only for debugging purposes and will be deleted in future versions
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void init_sync_information_timer(void)
{
    uint8_t sync_info = 0;

    /*cast is okay. Function declaration uses void * */
    s_sync_information = (TimerHandle_t) xTimerCreate(    "syncTxTimer",
                                    (INFORMATION_OUTPUT_INTERVAL_MS / portTICK_PERIOD_MS),
                                    pdTRUE,
                                    (void *) sync_info,
                                    print_sync_information);

    if (NULL == s_sync_information)
    {
        USR_LOG_INFO("Failed to create sync information timer");
    }
    else
    {
        if (xTimerStart(s_sync_information, 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to start sync information timer");
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function init_sync_information_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: print_sync_information
 * Description  : Print synchronization information.
 *                These function is only for debugging purposes and will be deleted in future versions
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static void print_sync_information()
{
    time_interval_t offset_from_master  = 0;
    uint32_t        seconds             = 0;
    uint32_t        nanoseconds         = 0;
    uint8_t         instance_cnt        = 0;
    uint8_t         domain_number       = 0;

    read_time_value(0,&seconds, &nanoseconds);

    for (instance_cnt = 0; instance_cnt < NUMBER_OF_INSTANCES; instance_cnt++)
    {
        if ((instance_using_hardware_clock != instance_cnt)&&(SHOW_ONLY_HW_CLOCK_INSTANCE))
        {
            break;
        }
        read_domain_number(instance_cnt, &domain_number);
        switch(g_sync_state[instance_cnt])
        {
            case SYNC_INIT:
            {
                USR_LOG_INFO("------------------------NO SYNC ROLE-----------------------");
                break;
            }
            case SYNC_SLAVE:
            {
                USR_LOG_INFO("----------------------------SLAVE---------------------------");
                USR_LOG_INFO("GM_CLOCK_IDENTITY 0x ");
                for (uint8_t i = 0; i < CLOCK_IDENTITY_LEN; i++)
                {
                    USR_LOG_PRINT("%02x ",g_master_selection[instance_cnt].gm_priority.system_identity.clock_identity.element[i]);
                }
                USR_LOG_INFO("STEPS_REMOVED %d", g_master_selection[instance_cnt].master_steps_removed);
                read_offset_from_master(instance_cnt, &offset_from_master);
                USR_LOG_INFO("OFFSET_FROM_MASTER %lld", (time_interval_t)(offset_from_master * pow(2,-16)));
                break;
            }
            case SYNC_MASTER:
            {
                USR_LOG_INFO("---------------------------MASTER---------------------------");
                break;
            }
        }

        USR_LOG_INFO("instance number %i with domain number 0x%x", instance_cnt, domain_number);
        USR_LOG_INFO("CLOCK_IDENTITY 0x ");
        for (uint8_t i = 0; i < CLOCK_IDENTITY_LEN; i++)
        {
            USR_LOG_PRINT("%02x ", g_domains[instance_cnt].this_clock.element[i]);
        }
        USR_LOG_INFO("AS_CAPABLE P1 %d | P2 %d |", g_domains[instance_cnt].\
                per_port[0].as_capable, g_domains[instance_cnt].per_port[1].as_capable);
        USR_LOG_INFO("PORT_STATE P1 %d | P2 %d |", g_domains[instance_cnt].selected_state[0], \
                    g_domains[instance_cnt].selected_state[1]);
        USR_LOG_INFO("------------------------------------------------------------");
}
    USR_LOG_INFO("MEAN_LINK_DELAY P1 %lld | P2 %lld |", g_domains[0]\
        .per_port[0].global_port_parameters->mean_link_delay, g_domains[0].per_port[1]\
        .global_port_parameters->mean_link_delay);
    USR_LOG_INFO("time %u %u", seconds, nanoseconds);
    if (SHOW_ONLY_HW_CLOCK_INSTANCE)
    {
        USR_LOG_INFO("Active instances: %u", NUMBER_OF_CLOCKS);
    }
    USR_LOG_INFO("============================================================");
    return;
}
/**********************************************************************************************************************
 * End of function print_sync_information
 *********************************************************************************************************************/
