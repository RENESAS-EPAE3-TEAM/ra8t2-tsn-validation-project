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
 * File Name    : delay_measurement.h
 * Version      : 0.1
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "frame_format.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef DELAY_MEASUREMENT_H_
#define DELAY_MEASUREMENT_H_

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/**
 * @brief Create and initialize the transmission timers for pDelay request for all available ethernet ports
 *
 * @return void
 */
/**********************************************************************************************************************
* Function Name:  initialize_pdelay_req_tx_timers
 * Description  : Create and initialize the transmission timers for pDelay request for all available ethernet ports
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_req_tx_timers (void);

/**********************************************************************************************************************
 * Function Name: initialize_pdelay_response_rx_timer
 * Description  : Initialize the timer to check if a pdelay response arrives within the pdelay interval
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_response_rx_timer (void);

/**********************************************************************************************************************
 * Function Name: initialize_pdelay_response_fu_rx_timer
 * Description  : Initialize the timer to check if a pdelay response follow up arrives within the pdelay interval
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_response_fu_rx_timer (void);

/**********************************************************************************************************************
 * Function Name: generate_pdelay_request_message
 * Description  : Gernerate an ingress peer delay request message
 * Arguments    : tx_port   - The egress port number of the egress ethernet port
 * Return Value : None
 *********************************************************************************************************************/
void generate_pdelay_request_message(uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: handle_pdelay_request_message
 * Description  : Handle an ingress peer delay request message
 * Arguments    : port_number   - The ethernet port number of the ingress port
 *                frame_buffer  - Pointer of the associated frame buffer
 *                rx_timestamp  - The associated ingress timestamp
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_request_message (uint16_t port_number, uint8_t * frame_buffer, st_timestamp_t * rx_timestamp);

/**********************************************************************************************************************
 * Function Name: handle_pdelay_response_message
 * Description  : Handle an ingress peer delay response message
 * Arguments    : port_number   - The ethernet port number of the ingress port
 *                frame_buffer  - Pointer to the associated frame buffer
 *                rx_timestamp  - The associated ingress timestamp
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_response_message (uint16_t port_number, uint8_t * frame_buffer, st_timestamp_t * rx_timestamp);

/**********************************************************************************************************************
 * Function Name: handle_pdelay_response_follow_up_message
 * Description  : Handle an ingress peer delay response follow up message
 * Arguments    :   instance        - The associated instance
 *                  port_number     - The ethernet port number of the ingress port
 *                  frame_buffer    - Pointer to the associated frame_buffer
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_response_follow_up_message (uint8_t instance, uint16_t port_number, uint8_t * frame_buffer);
/**********************************************************************************************************************
 * Function Name: start_pdelay_req_tx_timer
 * Description  : Start the pdelay request tx timer for a specific ethernet port
 * Arguments    : port_number           - The port number for which the timer should be started
 * Return Value : none
 *********************************************************************************************************************/

void start_pdelay_req_tx_timer (uint16_t port_number);
/**********************************************************************************************************************
 * Function Name: change_pdelay_req_tx_timer_interval
 * Description  : Change the timer period to send pdelay request frames
 * Arguments    : port_number           -   The port number for which the timer interval should be changed
 *                new_log_send_interval -   The new log send interval
 * Return Value : none
 *********************************************************************************************************************/
int8_t change_pdelay_req_tx_timer_interval (uint16_t port_number, int8_t new_log_send_interval);

/**********************************************************************************************************************
 * Function Name: stop_pdelay_req_tx_timer
 * Description  : Stop the pdelay req tx timer
 * Arguments    : port_number   -   The port number for which the timer should stopped
 * Return Value : none
 *********************************************************************************************************************/
void stop_pdelay_req_tx_timer (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_pdelay_req_tx_timer
 * Description  : Delete the pdelay req tx timer
 * Arguments    : port_number   -   The port number for which the timer should deleted
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_req_tx_timer (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_pdelay_resp_rx_timer
 * Description  : Delete the pdelay response rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_resp_rx_timer (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_pdelay_resp_fu_rx_timer
 * Description  : Delete the pdelay response follow up rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_resp_fu_rx_timer (uint16_t port_number);

void check_as_capable(uint16_t port_number);

void process_message_interval_request_pdelay (uint16_t port_number, int8_t rcv_log_pdelay_value);
#endif /*DELAY_MEASUREMENT_H_*/
