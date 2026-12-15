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
 * File Name    : ptp_clock_timer.h
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "frame_format.h"
#include "types.h"
#include "sync_8021_as.h"
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef PTP_CLOCK_TIMER_H_
#define PTP_CLOCK_TIMER_H_

#define INSTANCE_ACTIVE     (true)
#define INSTANCE_INACTIVE   (false)
/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/
typedef void (*get_clock_timer_timestamp)(uint8_t instance, st_timestamp_t* current_domain_clock_time,\
                                            st_timestamp_t* rx_timestamp);

 typedef struct st_ptp_clock_timer
{
    bool                        is_active;
    bool                        in_operation;
    //uint8_t                   timer_id;
    //uint8_t                   domain_number;
    st_clock_identity_t         clock_identity;
    get_clock_timer_timestamp   get_virtual_clock_time;
    st_timestamp_t              last_rx_sync_local_time_timestamp;
} st_ptp_clock_timer_t;
/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
* Function Name:  initialize_ptp_clock_timers
 * Description  : Initialize the ptp clock timer
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_ptp_clock_timers();

/**********************************************************************************************************************
* Function Name:  initialize_ptp_clock_timers
 * Description  : Initialize the ptp clock timer
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
//uint8_t read_ptp_timer_domain_number(uint8_t timer_id);

//int8_t read_domain_number_ptp_timer(uint8_t domain_number);

/**********************************************************************************************************************
* Function Name:  is_instance_active
 * Description  : check if a timer for a ptp instance is active
 * Arguments    : timer_id          - The timer_id of the ptp timer
 *                p_clock_identity  - Return value for the clock identity
 * Return Value : status            - true means that the timer is active
 *                                    false means that the timer is inactive
 *********************************************************************************************************************/
bool is_instance_active(uint8_t timer_id);

/**********************************************************************************************************************
* Function Name:  get_clock_identity
 * Description  : get the clock identity for a specific domain number
 * Arguments    : instance          - The instance number of the ptp instance
 *                p_clock_identity  - Return value for the clock identity
 * Return Value : None
 *********************************************************************************************************************/
void get_clock_identity (uint8_t instance, st_clock_identity_t * p_clock_identity);

/**********************************************************************************************************************
* Function Name:  update_ptp_domain_clock
 * Description  : update the virtual clock activity according to hardware clock usage
 * Arguments    : instance        - The instance number of the ptp instance to be updated
 * Return Value : None
 *********************************************************************************************************************/
void update_ptp_domain_clock (uint8_t instance, st_timestamp_t* current_domain_clock_time,\
    st_timestamp_t* rx_timestamp );

/**********************************************************************************************************************
* Function Name:  read_ptp_domain_clock_time
 * Description  : Calculate and read the time approximation for a given instance clock
 * Arguments    : ptp_clock_time            - Return value for the ptp instance clock time approximation
 * Return Value : None
 *********************************************************************************************************************/
void read_ptp_domain_clock_time (uint8_t instance, st_timestamp_t* current_domain_clock_time,\
                                    st_timestamp_t* rx_timestamp);


#endif /*PTP_CLOCK_TIMER_H_*/
