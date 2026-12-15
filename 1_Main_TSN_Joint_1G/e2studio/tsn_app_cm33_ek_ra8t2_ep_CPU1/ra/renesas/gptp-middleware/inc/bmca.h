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
 * File Name    : bmca.h
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "frame_format.h"
#include "device_properties.h"

#ifndef BMCA_H_
#define BMCA_H_
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define NUMBER_OF_HOPS      (64)

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/
/* Structure of the system identity */
typedef struct st_system_identity_t
{
    uint8_t             priority1;
    st_clock_quality_t  clock_quality;
    uint8_t             priority2;
    st_clock_identity_t clock_identity;
}st_system_identity_t;

/* Structure of the priority vector */
typedef struct st_priority_vector_t
{
    st_system_identity_t    system_identity;
    uint16_t                steps_removed;
    st_port_identity_t      source_port_identity;
    uint16_t                receive_port;
}st_priority_vector_t;

/* Strucutre for the master selection port information */
typedef struct st_master_selection_port_information_t
{
    uint64_t                announce_receipt_timeout_time_interval;
    bool                    announce_slowdown;
    uint8_t                 number_announce_transmissions;
    uint64_t                old_announce_interval;
    e_info_is_t             info_is;
    st_priority_vector_t    master_priority;
    int8_t                  current_log_announce_interval;
    int8_t                  initial_log_announce_interval;
    uint64_t                announce_interval;
    uint16_t                message_steps_removed;
    bool                    new_info;
    st_priority_vector_t    port_priority;
    uint16_t                port_steps_removed;
    bool                    rcvd_msg;
    bool                    updt_info;
    bool                    ann_leap61;
    bool                    ann_leap59;
    bool                    ann_current_utc_offset_valid;
    bool                    ann_ptp_timescale;
    bool                    ann_time_traceable;
    bool                    ann_frequence_traceable;
    int16_t                 ann_current_utc_offset;
    e_time_source_t         ann_time_source;
    st_clock_identity_t    received_path_trace[NUMBER_OF_HOPS];
}st_master_selection_port_information_t;

/* Structure for the master selection information */
typedef struct st_master_selection_information_t
{
    bool                                reselect[NUMBER_OF_ETHERNET_PORTS];
    bool                                selected[NUMBER_OF_ETHERNET_PORTS];
    uint16_t                             master_steps_removed;
    bool                                leap61;
    bool                                leap59;
    bool                                current_utc_offset_valid;
    bool                                ptp_timescale;
    bool                                time_traceable;
    bool                                frequncy_traceable;
    int16_t                             current_utc_offset;
    bool                                sys_leap61;
    bool                                sys_leap59;
    bool                                sys_current_utc_offset_valid;
    bool                                sys_ptp_timescale;
    bool                                sys_time_traceable;
    bool                                sys_frequency_traceable;
    int16_t                             sys_current_utc_offset;
    st_priority_vector_t                system_priority;
    st_priority_vector_t                gm_priority;
    st_priority_vector_t                last_gm_priority;
    st_clock_identity_t                 path_trace[NUMBER_OF_HOPS];
    bool                                external_port_configuration_enabled;
    uint16_t                            last_announce_port; /*only used by external port configuration*/
    st_master_selection_port_information_t port_specific[NUMBER_OF_ETHERNET_PORTS];
}st_master_selection_information_t;
/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
* Function Name:  initialize_announce_tx_timers
 * Description  : Initialize the transmission timers for announce messages
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_announce_tx_timers (uint8_t instance);

/**********************************************************************************************************************
 * Function Name: initialize_announce_rx_timeout_timer
 * Description  : Initialize the rx timeoput timers that detects announce timeouts
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_announce_rx_timeout_timer (uint8_t instance);

/**********************************************************************************************************************
* Function Name:  initialize_master_selection
 * Description  : Initialize the master selection consisting of BMCA, external port configuration and announce
 *                message settings
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_master_selection (uint8_t instance);

/**********************************************************************************************************************
* Function Name:  port_state_selection
 * Description  : Select all port states of the instance
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void port_state_selection (uint8_t instance);


 /**********************************************************************************************************************
* Function Name:  announce_information_aged
 * Description  : Handle aged announce information
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void announce_information_aged(uint8_t instance, uint16_t port_number);

 /**********************************************************************************************************************
* Function Name:  announce_information_aged
 * Description  : Update aged announce information
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void announce_information_update(uint8_t instance, uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: handle_announce_message
 * Description  : Handle an ingress announce frame
 * Arguments    : instance      - The associated instance
 *                port_number   - The number of the ingress ethernet port
 *                frame buffer  - Pointer to the frame buffer
 * Return Value : None
 *********************************************************************************************************************/
void handle_announce_message (uint8_t instance, uint16_t port_number, uint8_t * frame_buffer);

/**********************************************************************************************************************
 * Function Name: generate_device_system_identity
 * Description  : Generate the device system identity
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void generate_device_system_identity (void);

/**********************************************************************************************************************
 * Function Name: generate_announce_message
 * Description  : Trigger the generation of an announce message
 * Arguments    : instance   - The instance number
 *                tx_port    - The egress port number
 * Return Value : None
 *********************************************************************************************************************/
void generate_announce_message(uint8_t instance, uint16_t tx_port);

/**********************************************************************************************************************
 * Function Name: start_tx_announce_timer
 * Description  : Start the tx announce timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void start_tx_announce_timer (const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: stop_tx_announce_timer
 * Description  : Stop the tx announce timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void stop_tx_announce_timer (const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_tx_announce_timer
 * Description  : Delete the tx announce timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void delete_tx_announce_timer (const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: change_tx_announce_timer_interval
 * Description  : Change the send interval for announce frames
 * Arguments    : instance              - The number of the instance (domain number)
 *                port_number           - The port number
 *                new_log_send_interval - The new log send interval
 * Return Value : error code            - 1, if timer can not be changed
 *                                        0, timer changed to new interval
 *********************************************************************************************************************/
uint8_t change_tx_announce_timer_interval (const uint8_t instance, const uint16_t port_number, \
    const int8_t new_log_send_interval);

/**********************************************************************************************************************
 * Function Name: stop_announce_rx_timeout_timer
 * Description  : Stop the announce rx timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void stop_announce_rx_timeout_timer(const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_announce_rx_timeout_timer
 * Description  : Delete the announce rx timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void delete_announce_rx_timeout_timer(const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: process_message_interval_announce
 * Description  : Process the received message interval information for announce frames
 * Arguments    : instance              - The number of the ptp instance
 *                port_number           - The port number
 *                log_announce_interval - The received log announce interval
 * Return Value : None
 *********************************************************************************************************************/
void process_message_interval_announce(uint8_t instance, uint16_t port_number, int8_t log_announce_interval);


#endif /*BMCA_H_*/
