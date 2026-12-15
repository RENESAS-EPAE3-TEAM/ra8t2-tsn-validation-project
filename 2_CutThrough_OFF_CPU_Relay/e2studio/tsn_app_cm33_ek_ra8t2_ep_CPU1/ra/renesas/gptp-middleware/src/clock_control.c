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
 * File Name    : clock_control.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <stdlib.h>
#include <string.h>
#include "clock_control.h"
#include "hw_adapt.h"
#include "utils.h"
#include "gptp_api.h"
#include "data_sets.h"
#include "ptp_clock_timer.h"
#include "servo_dbg.h"

/* DEBUG servo counters; .dtcm like the other debug statics of this project (cleared in initialize_ptp_hardware_functionality()) */
servo_dbg_t g_servo_dbg BSP_PLACE_IN_SECTION(".dtcm");

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#if (5 == ETHSW_CLOCK_PERIOD)

#define SET_THRESHOLD (10000000)

#elif (4 == ETHSW_CLOCK_PERIOD)

#define SET_THRESHOLD (50000000)

#endif
#define LOCAL_TIME 0
/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern uint8_t instance_using_hardware_clock;
extern st_ptp_clock_timer_t g_ptp_clock_timer[NUMBER_OF_CLOCKS];

/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: processing_master_time
 * Description  : process the current master time and decide if time needs to be set or adjusted
 * Arguments    : instance          - The instance owning the clock that should be controlled
 *                origin_timestamp  - The origin timestamp received by the master
 *                working_time      - The ingress timestamp of the associated sync frame based on the synchronized clock
 *                local_rx_time     - The ingress timestamp of the associated sync frame based on the local clock
 *                correction_field  - The associated scaled correction field value
 *                mean_link_delay   - The mean link delay of the slave port
 *                rx_timestamp      - The local time when sync frame was received
 * Return Value : None
 *********************************************************************************************************************/
void processing_master_time(uint8_t instance, st_timestamp_t *origin_timestamp, st_timestamp_t *working_time, \
        st_timestamp_t *local_rx_time, int64_t correction_field, uint64_t mean_link_delay)
{
    uint64_t        master_time                 = 0;
    uint64_t        recv_timestamp              = 0;
    uint64_t        abs_offset_from_master      = 0;
    uint64_t        compensated_origin_timestamp_ns = 0;
    int64_t         offset_from_master          = 0;
    int64_t         correction_field_value_ns   = 0;
    st_timestamp_t  compensated_origin_timestamp ={0};


    correction_field_value_ns = (correction_field>>16); // compute the integer nanosecond value
    prepare_timestamps(origin_timestamp, &master_time);
    compensated_origin_timestamp_ns = master_time + correction_field_value_ns + mean_link_delay;
    if (instance == instance_using_hardware_clock)
    {
        prepare_timestamps(working_time, &recv_timestamp);
        offset_from_master = compensated_origin_timestamp_ns - recv_timestamp;
        abs_offset_from_master = abs(offset_from_master);

        /* DEBUG servo counters (see servo_dbg.h) */
        {
            servo_dbg_t * d = &g_servo_dbg;
            int64_t       us64 = offset_from_master / 1000;
            int32_t       us = (us64 > 2000000000LL) ? 2000000000 : ((us64 < -2000000000LL) ? -2000000000 : (int32_t) us64);

            d->n_calls++;
            d->last_off_us = us;
            if ((1U == d->n_calls) || (us < d->min_off_us)) { d->min_off_us = us; }
            if ((1U == d->n_calls) || (us > d->max_off_us)) { d->max_off_us = us; }
            if (d->after_set_pending) { d->after_set_off_us = us; d->after_set_pending = 0U; }
            if ((us > -1) && (us < 1))                      /* |offset| < 1 us */
            {
                if (!d->locked) { d->locked = 1U; if (0U == d->first_lock_call) { d->first_lock_call = d->n_calls; } }
            }
            else if (d->locked)
            {
                d->locked = 0U;
                d->unlock_events++;
            }
        }

        if (SET_THRESHOLD < abs_offset_from_master)
        {
            /* set */
            USR_LOG_INFO("set");
            g_servo_dbg.n_set++;
            g_servo_dbg.last_set_off_us = g_servo_dbg.last_off_us;
            g_servo_dbg.after_set_pending = 1U;
            set_clock_value(SYNCRHONIZED_CLOCK_TIMER, origin_timestamp);
        }
        else
        {
            /* set adjust */
            g_servo_dbg.n_adj++;
            set_and_adjust(SYNCRHONIZED_CLOCK_TIMER, offset_from_master);
        }
    }
    else
    {
        g_servo_dbg.n_virtual++;

        g_ptp_clock_timer[instance].get_virtual_clock_time(instance, working_time, local_rx_time);
        prepare_timestamps(working_time, &recv_timestamp);
        offset_from_master = compensated_origin_timestamp_ns - recv_timestamp;
        abs_offset_from_master = abs(offset_from_master);

        convert_nanoseconds_to_timestamp(&compensated_origin_timestamp_ns, &compensated_origin_timestamp);
        update_ptp_domain_clock(instance, &compensated_origin_timestamp, local_rx_time);
    }

    update_offset_from_master(instance, offset_from_master);

    return;
}
/**********************************************************************************************************************
 * End of function processing_master_time
 *********************************************************************************************************************/
