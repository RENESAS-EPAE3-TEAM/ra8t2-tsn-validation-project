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
 * File Name    : sync_8021_as.h
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "device_properties.h"
#include "frame_format.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef SYNC_8021AS_H_
#define SYNC_8021AS_H_

#define SYNC_INIT                               (0)
#define SYNC_MASTER                             (1)
#define SYNC_SLAVE                              (2)

#define IS_AS_CAPABLE                           (true)
#define NOT_AS_CAPABLE                          (false)

#define IS_AS_CAPABLE_ACROSS_DOMAINS            (true)
#define NOT_AS_CAPABLE_ACROSS_DOMAINS           (false)

#define IS_NEIGHBOR_GPTP_CAPABLE                (true)
#define NOT_NEIGHBOR_GPTP_CAPABLE               (false)

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/
typedef struct st_global_port_information
{
    bool                            as_capable_across_domains; /*must be the same for all domains*/
    bool                            asymmetry_measurement_mode; /*must be the same for all domains*/
    float64_t                       neighbor_rate_ratio; /*must be the same for all domains*/
    uint64_t                        mean_link_delay; /*must be the same for all domains*/
    int64_t                         delay_asymmetry; /*must be the same for all domains*/
    bool                            compute_neighbor_rate_ratio; /*must be the same for all domains*/
    bool                            compute_mean_link_delay; /*must be the same for all domains*/
    bool                            port_oper; /*must be the same for all domains*/
    int8_t                          current_log_pdelay_req_interval;
    int8_t                          initial_log_pdelay_req_interval;
    uscaled_ns_t                    pdelay_request_time;
    uint8_t                         allowed_lost_responses;
    uint8_t                         allowed_faults;
    bool                            is_measuring_delay;
    uint32_t                        mean_link_delay_threshold;
} st_global_port_information_t;

 typedef struct st_port_information
{
    bool                            as_capable;
    uint64_t                        sync_receipt_timeout_time_interval;
    int8_t                          current_log_sync_interval;
    int8_t                          inital_log_sync_interval;
    uint64_t                        sync_interval;
    bool                            ptp_port_enabled;
    uint16_t                        this_port;
    bool                            sync_locked;
    bool                            neighbor_gptp_capable;
    bool                            sync_slowdown;
    uint8_t                         number_sync_transmission;
    uint64_t                        old_sync_interval;
    bool                            gptp_capable_message_slowdown;
    uint8_t                         number_gptp_capable_message_transmissions;
    uint64_t                        gptp_capable_message_interval;
    uint64_t                        old_gptp_capable_message_interval;
    int8_t                          current_log_gptp_capable_message_interval;
    int8_t                          initial_log_gptp_capable_message_interval;
    uint16_t                        sync_sequence_id;
    bool                            one_step_receive;
    bool                            one_step_transmit;
    bool                            one_step_tx_oper;
    st_global_port_information_t*   global_port_parameters;
}st_port_information_t;

typedef struct st_domain_information
{
    bool                    begin;
    uint32_t                clock_master_sync_interval;
    st_timestamp_t          clock_slave_time;
    st_timestamp_t          sync_receipt_time;
    float64_t               clock_source_freq_offset;
    int64_t                 clock_source_phase_offset;
    uint16_t                clock_source_time_base_indicator;
    uint16_t                clock_source_time_base_indicator_old;
    float64_t               clock_source_last_phase_change;
    int64_t                 clock_source_last_gm_freq_change;
    int64_t                 current_time;
    bool                    gm_present;
    float64_t               gm_rate_ratio;
    uint16_t                gm_time_base_indicator;
    int64_t                 last_gm_phase_change;
    float64_t               last_gm_freq_change;
    int64_t                 local_clock_tick_interval;
    uint64_t                local_time;
    uint8_t                 selected_state[NUMBER_OF_ETHERNET_PORTS];
    st_timestamp_t          master_time;
    st_clock_identity_t     this_clock;
    int8_t                  parent_log_sync_interval;
    bool                    instance_enable;
    uint64_t                sync_receipt_timeout_time;
    st_port_information_t   per_port[NUMBER_OF_ETHERNET_PORTS];
}st_domain_information_t;


typedef struct st_message_trigger
{
    uint8_t                 message_type;
    uint8_t                 instance;
    uint16_t                 port_number;
}st_message_trigger_t;

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/
/**********************************************************************************************************************
* Function Name:  initialize8021AS
 * Description  : Initialize the 802.1AS Stack
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize8021AS (void);

/**********************************************************************************************************************
* Function Name:  asTask
 * Description  : The 802.1AS Task
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void asTask (void);

/**********************************************************************************************************************
 * Function Name: receive_8021_as_frame
 * Description  : Receive an ingress 802.1AS frame
 * Arguments    : port_number   - The ingress port number
 *                frame_buffer  - The associated frame_buffer
 *                rx_timestamp  - The ingress timestamp of the frame
 * Return Value : None
 *********************************************************************************************************************/
void receive_8021_as_frame (uint16_t port_number, uint8_t *frame_buffer, \
    st_timestamp_t *working_time, st_timestamp_t *rx_timestamp);

/**********************************************************************************************************************
 * Function Name: start_tx_sync_timer
 * Description  : Start the transmission timer for egress sync frames
 * Arguments    : instance_number   - The ptp instance number (domain number)
 *                port_number       - The number of the egress port for which the timer should be started
 * Return Value : error code        - 1 timer can not be adjusted
 *                                    0 change timer successful
 *********************************************************************************************************************/
void start_tx_sync_timer (uint8_t instance_number, uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: change_tx_sync_timer_interval
 * Description  : Change the tx sync timer interval
 * Arguments    : instance_number       - The ptp instance number (domain number)
 *                port_number           - The egress port number
 *                new_log_send_interval - The new log send interval
 * Return Value : error code            - 0, change successful
 *                                        1, failed to change interval
 *********************************************************************************************************************/
uint8_t change_tx_sync_timer_interval (uint8_t instance_number, uint16_t port_number, int8_t new_log_send_interval);

/**********************************************************************************************************************
 * Function Name: stop_tx_sync_timer
 * Description  : Stop the transmission timer for egress sync frames
 * Arguments    : instance_number   - The ptp instance number (domain number)
 *                port_number       - The number of the egress port for which the timer should be stoped
 * Return Value : None
 *********************************************************************************************************************/
void stop_tx_sync_timer (uint8_t instance_number, uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: initialize_sync_timeout_timer
 * Description  : Initialize the timers for ingress sync timeouts
 * Arguments    : instance          - The number of the instance (domain number)
 *                slave_port        - The port number of the slave port for which the sync timeout timer should
 *                                    be started
 *                log_sync_interval - The log_sync_interval to calculate the sync timeout time
 * Return Value : None
 *********************************************************************************************************************/
void initialize_sync_timeout_timer (const uint8_t instance, const uint16_t slave_port, const int8_t log_sync_interval);

/**********************************************************************************************************************
 * Function Name: change_sync_timeout_timer_interval
 * Description  : Change the timeout interval for sync timeouts
 * Arguments    : instance              - The number of the instance (domain number)
 *                port_number           - The port number
 * Return Value : None
 *********************************************************************************************************************/
void change_sync_timeout_timer_interval(const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: delete_sync_timeout_timer
 * Description  : Delete the current sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
void delete_sync_timeout_timer (const uint8_t instance);

void reset_sync_stack (uint8_t instance, bool status, uint8_t domain_number);

uint16_t get_slave_port (uint8_t instance);

void delete_follow_up_rx_timer (const uint8_t instance);

/**********************************************************************************************************************
 * Function Name: disable_ptp_instance
 * Description  : Disable the ptp instance
 * Arguments    : instance  -   The instance that should be disabled
 * Return Value : None
 *********************************************************************************************************************/
void disable_ptp_instance (uint8_t instance);

/**********************************************************************************************************************
 * Function Name: enable_ptp_instance
 * Description  : Enable the ptp instance
 * Arguments    : instance  -   The instance that should be enabled
 * Return Value : None
 *********************************************************************************************************************/
void enable_ptp_instance (uint8_t instance);

/**********************************************************************************************************************
 * Function Name: start_gptp_capable_tx_timer
 * Description  : Start the gptp capable transmission timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for which the timer is to be started
 * Return Value : None
 *********************************************************************************************************************/
void start_gptp_capable_tx_timer (const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: stop_gptp_capable_tx_timer
 * Description  : Stop the gptp capable transmission timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for which the timer is to be stopped
 * Return Value : None
 *********************************************************************************************************************/
void stop_gptp_capable_tx_timer (const uint8_t instance, const uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: reset_sync_timeout_timer
 * Description  : Reset the sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 *              : rcv_log_msg_interval - The received log sync interval
 * Return Value : None
 *********************************************************************************************************************/
void reset_sync_timeout_timer(const uint8_t instance,const int8_t rcv_log_msg_interval);

/**********************************************************************************************************************
 * Function Name: start_sync_timeout_timer
 * Description  : Reset the sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
void start_sync_timeout_timer(const uint8_t instance);

/**********************************************************************************************************************
 * Function Name: change_gptp_capable_tx_timer
 * Description  : Change the gptp capable transmission timer interval
 * Arguments    : instance              - The number of the ptp instance
 *                port_number           - The port number for which the timer is to be changed
 *                new_log_send_interval - The new log send interval
 * Return Value : error code            - 0, if succcessful
 *                                        1, if change failed
 *********************************************************************************************************************/
uint8_t change_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number, const int8_t new_log_send_interval);

/**********************************************************************************************************************
 * Function Name: find_instance
 * Description  : Find the instance that has a specific domain number
 * Arguments    : domain_number     - The domain number for instance matching
 *                *instance         - Buffer for the returning instance-number
 * Return Value : err_successful            -   Value is read
 *                err_no_instance_match     -   No instance found that matches the given domain number
 *********************************************************************************************************************/
uint8_t find_instance (uint8_t domain_number, uint8_t *instance);

/**********************************************************************************************************************
 * Function Name: map_instance_to_hardware_clock_timer
 * Description  : Map the highest priority actice instance to the hardware timer
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void map_instance_to_hardware_clock_timer ();


/**********************************************************************************************************************
 * Function Name: delete_gptp_capable_rx_timeout_timer
 * Description  : Delete the gptp capable rx timeout timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for the timer that should be deleted
 * Return Value : None
 *********************************************************************************************************************/
void delete_gptp_capable_rx_timeout_timer(const uint8_t instance, const uint16_t port_number);

uint8_t port_as_capable(uint8_t instance);
void message_generation(void *pvParameters);

#endif /*SYNC_8021AS_H_*/
