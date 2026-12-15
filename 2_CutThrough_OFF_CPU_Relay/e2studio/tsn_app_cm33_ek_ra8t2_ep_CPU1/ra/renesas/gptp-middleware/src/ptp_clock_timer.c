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
 * File Name    : g_ptp_clock_timer.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <string.h>
#include "ptp_clock_timer.h"
#include "utils.h"
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern st_ptp_clock_timer_t     g_ptp_clock_timer[NUMBER_OF_CLOCKS];
extern uint8_t                 g_mac_address[6];
extern st_domain_information_t  g_domains[NUMBER_OF_DOMAINS];
/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
void generate_clock_identity (uint8_t timer_id);
/**********************************************************************************************************************
* Function Name:  initialize_ptp_clock_timers
 * Description  : Initialize the ptp clock timer
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_ptp_clock_timers()
{
    uint8_t timer_cnt = 0;

    for (timer_cnt = 0; timer_cnt < NUMBER_OF_CLOCKS; timer_cnt++)
    {
        generate_clock_identity(timer_cnt);

        g_ptp_clock_timer[timer_cnt].is_active = true;
        g_ptp_clock_timer[timer_cnt].get_virtual_clock_time = read_ptp_domain_clock_time;
        g_ptp_clock_timer[timer_cnt].last_rx_sync_local_time_timestamp.seconds_msb = 0;
        g_ptp_clock_timer[timer_cnt].last_rx_sync_local_time_timestamp.seconds_lsb = 0;
        g_ptp_clock_timer[timer_cnt].last_rx_sync_local_time_timestamp.nanoseconds = 0;

    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_ptp_clock_timers
 *********************************************************************************************************************/



/* int8_t read_domain_number_ptp_timer(uint8_t domain_number)
{
    uint8_t instance            = 0;
    uint8_t instance_configured = 0;
    uint8_t ptp_timer           = 0;

    for (instance = 0; instance < NUMBER_OF_INSTANCES; instance++)
    {
        if (domain_number == g_ptp_clock_timer[instance].domain_number)
        {
            ptp_timer = instance;
            instance_configured = 1;
            break;
        }
    }
    if (0 == instance_configured)
    {
        ptp_timer = -1;
    }
    return ptp_timer;
} */

/**********************************************************************************************************************
* Function Name:  is_instance_active
 * Description  : check if a timer for a ptp instance is active
 * Arguments    : timer_id          - The timer_id of the ptp timer
 *                p_clock_identity  - Return value for the clock identity
 * Return Value : status            - true means that the timer is active
 *                                    false means that the timer is inactive
 *********************************************************************************************************************/
bool is_instance_active(uint8_t timer_id)
{
    return g_ptp_clock_timer[timer_id].is_active;
}
/**********************************************************************************************************************
 * End of function is_instance_active
 *********************************************************************************************************************/

/**********************************************************************************************************************
* Function Name:  generate_clock_identity
 * Description  : Generate the clock identity for a ptp clock timer
 * Arguments    : timer_id      - The timer identifier of the ptp clock timer
 * Return Value : None
 *********************************************************************************************************************/
void generate_clock_identity(uint8_t timer_id)
{
    g_ptp_clock_timer[timer_id].clock_identity.element[0] = g_mac_address[0];
    g_ptp_clock_timer[timer_id].clock_identity.element[1] = g_mac_address[1];
    g_ptp_clock_timer[timer_id].clock_identity.element[2] = g_mac_address[2];
    g_ptp_clock_timer[timer_id].clock_identity.element[3] = g_mac_address[3];
    g_ptp_clock_timer[timer_id].clock_identity.element[4] = g_mac_address[4];
    g_ptp_clock_timer[timer_id].clock_identity.element[5] = g_mac_address[5];
    g_ptp_clock_timer[timer_id].clock_identity.element[6] = 0x00;
    g_ptp_clock_timer[timer_id].clock_identity.element[7] = timer_id;

    return;
}
/**********************************************************************************************************************
 * End of function generate_clock_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
* Function Name:  get_clock_identity
 * Description  : get the clock identity for a specific domain number
 * Arguments    : instance     - The intance number of the ptp instance
 *                p_clock_identity  - Return value for the clock identity
 * Return Value : None
 *********************************************************************************************************************/
void get_clock_identity(uint8_t instance, st_clock_identity_t * p_clock_identity)
{
    memcpy(p_clock_identity, &g_ptp_clock_timer[instance].clock_identity, sizeof(st_clock_identity_t));

    return;
}
/**********************************************************************************************************************
 * End of function get_clock_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
* Function Name:  update_ptp_domain_clock
 * Description  : update the virtual clock activity according to hardware clock usage
 * Arguments    : instance        - The instance number of the ptp instance to be updated
 *                current_domain_clock_time - The corrected precise origin time information
 *                rx_timestamp - The local clock sync receipt timestamp
 * Return Value : None
 *********************************************************************************************************************/
void update_ptp_domain_clock (uint8_t instance, st_timestamp_t* current_domain_clock_time,\
                                st_timestamp_t* rx_timestamp )
{
    g_ptp_clock_timer[instance].last_rx_sync_local_time_timestamp   = *rx_timestamp;
    g_domains[instance].sync_receipt_time                           = *current_domain_clock_time;

    return;
}
/**********************************************************************************************************************
 * End of function update_ptp_domain_clock
 *********************************************************************************************************************/

 /**********************************************************************************************************************
* Function Name:  read_ptp_domain_clock_time
 * Description  : Calculate and read the time approximation for a given instance clock
 * Arguments    : ptp_clock_time            - Return value for the ptp instance clock time approximation
 *                current_domain_clock_time - The best estimate of the current time based on the local clock timestamp
 *                local_clock_timestamp     - Local clock timestamp provided by the user
 * Return Value : None
 *********************************************************************************************************************/
void read_ptp_domain_clock_time (uint8_t instance, st_timestamp_t* current_domain_clock_time,\
                                    st_timestamp_t* local_clock_timestamp)
{
    uint64_t current_domain_clock_time_nanoseconds  = 0;
    uint64_t local_clock_nanoseconds               = 0;
    uint64_t last_rx_timestamp_nanoseconds          = 0;
    uint64_t local_time_difference_nanoseconds      = 0;

    prepare_timestamps(&g_domains[instance].sync_receipt_time, &current_domain_clock_time_nanoseconds);
    prepare_timestamps(&g_ptp_clock_timer[instance].last_rx_sync_local_time_timestamp, &last_rx_timestamp_nanoseconds);
    prepare_timestamps(local_clock_timestamp, &local_clock_nanoseconds);

    //printf("Nanos instance %i - last sync %llu, last local %llu, local %llu\n\r", instance, current_domain_clock_time_nanoseconds,\
                                                        last_rx_timestamp_nanoseconds,\
                                                        rx_timestamp_nanoseconds);

    local_time_difference_nanoseconds = local_clock_nanoseconds - last_rx_timestamp_nanoseconds;
    current_domain_clock_time_nanoseconds = current_domain_clock_time_nanoseconds + ((uint64_t)(local_time_difference_nanoseconds * g_domains[instance].gm_rate_ratio));

    convert_nanoseconds_to_timestamp(&current_domain_clock_time_nanoseconds, current_domain_clock_time);

    return;
}
/**********************************************************************************************************************
 * End of function read_ptp_domain_clock_time
 *********************************************************************************************************************/
