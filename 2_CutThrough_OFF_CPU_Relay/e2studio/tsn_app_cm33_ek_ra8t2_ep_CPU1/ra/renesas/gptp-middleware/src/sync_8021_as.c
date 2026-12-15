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
 * File Name    : sync_8021_as.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <stdio.h>
#include <math.h>
#include <string.h>
#include "data_sets.h"
#include "delay_measurement.h"
#include "bmca.h"
#include "clock_control.h"
#include "utils.h"
#include "hw_adapt.h"
#include "sync_8021_as.h"
#include "r_ptp_configuration_api.h"
#include "ptp_debug_information.h"
#include "ptp_clock_timer.h"

#include "rm_gptp_sys_port_internal.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/

#define COMPUTE_NNR_MSK             (1)
#define COMPUTE_MEAN_LINK_DELAY_MSK (2)
#define ONE_STEP_RCV_CAPABLE_MSK    (4)

#define ETHERNET_FRAME_AVAILABLE_MINIMUM_SIZE_TO_SEND (2)

/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern uint8_t g_sync_state[NUMBER_OF_INSTANCES];
extern TimerHandle_t pdelay_req_tx_timer[NUMBER_OF_ETHERNET_PORTS];
extern st_master_selection_information_t g_master_selection[NUMBER_OF_INSTANCES];

/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
st_ptp_clock_timer_t g_ptp_clock_timer[NUMBER_OF_CLOCKS]                        = {0};
st_domain_information_t g_domains[NUMBER_OF_DOMAINS]                            = {0};
st_global_port_information_t g_global_port_parameters[NUMBER_OF_ETHERNET_PORTS] = {0};
bool    domain_number_administrative_set = false;

static TaskHandle_t cyclic_message_generation_task  = NULL;
QueueHandle_t       cyclic_message_generation_queue = NULL;

uint8_t link_state_check[NUMBER_OF_ETHERNET_PORTS]  = {0};
uint8_t link_state_last[NUMBER_OF_ETHERNET_PORTS]   = {0};
uint8_t instance_using_hardware_clock = GLOBAL_TIME_INSTANCE;
uint8_t link_speed[NUMBER_OF_ETHERNET_PORTS]        = {0};

static uint8_t MULTICASTMAC[6] = {0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E};

static TimerHandle_t s_sync_tx_timer[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]                   = {NULL};
static TimerHandle_t s_gptp_capable_tx_timer[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]           = {NULL};
static TimerHandle_t s_gptp_capable_rx_timeout_timer[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]   = {NULL};
static TimerHandle_t s_sync_timeout_timer[NUMBER_OF_INSTANCES]                                        = {NULL};
static TimerHandle_t s_follow_up_rx_timer[NUMBER_OF_INSTANCES]                                        = {NULL};

static st_timestamp_t s_rx_sync_timestamp[NUMBER_OF_INSTANCES]                                          = {0};
static st_timestamp_t s_sync_working_clock_timestamp[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]     = {0};
static st_timestamp_t s_tx_sync_timestamp[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]                = {0};

static bool     s_discard_follow_up[NUMBER_OF_INSTANCES]                                    = {false};
static uint16_t s_sync_tx_sequence_id[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]        = {0};
static uint16_t s_sync_rx_sequence_id[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]        = {0};
static uint16_t s_gptp_capable_sequence_id[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS]   = {0};
static int64_t  s_correction_field_sync[NUMBER_OF_INSTANCES]                                = {0};

static void initialize_domain_structures(uint8_t instance);
static void initialize_sync_tx_timers(uint8_t instance);
static void initialize_follow_up_rx_timer(const uint8_t instance, const uint16_t slave_port, \
    const int8_t log_sync_interval);
static void initialize_tx_signaling_gptp_capable_timer(uint8_t instance);
static void initialize_rx_signaling_gptp_capable_timer(const uint8_t instance, const uint16_t port_number, \
    const int8_t log_gptp_capable_interval);
static void gptp_capable_rx_expired(TimerHandle_t port_number);
static void follow_up_rx_expired(TimerHandle_t slave_port);
static void sync_timeout_expired(TimerHandle_t slave_port);
static void handle_sync_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer, \
    st_timestamp_t *working_time, st_timestamp_t *rx_timestamp);
static void handle_follow_up_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer);
static void handle_signaling_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer);
static void handle_signaling_message_interval_request(uint8_t instance, uint16_t port_number, \
    uint8_t * p_frame_buffer);
static void handle_signaling_gptp_capable(const uint8_t instance, const uint16_t port_number, \
    const uint8_t* frame_buffer);
static void handle_signaling_gptp_capable_interval_request(uint8_t instance, uint16_t port_number,\
    uint8_t * p_frame_buffer);
static void update_sync_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer);
static void update_one_step_sync_message(uint8_t instance, uint16_t port_number, \
    uint8_t *frame_buffer);

static void update_follow_up_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer,\
    int32_t new_cumulative_scaled_rate_offset);
static void trigger_sync_generation(TimerHandle_t timer_handle);
static void generate_sync_message(uint8_t instance, uint16_t tx_port);
static void generate_follow_up_message(uint8_t instance, uint16_t port_number, \
    uint16_t sequence_id, st_timestamp_t *tx_sync_timestamp);
static void trigger_signaling_gptp_capable_generation(TimerHandle_t timer_handle);
static void generate_signaling_gptp_capable_message(uint8_t instance, uint16_t port_number);
static int32_t calculate_cumulative_scaled_rate_offset(uint8_t instance, int32_t current_cumulative_scaled_rate_offset);

static void start_follow_up_rx_timer(const uint8_t instance);
static void stop_follow_up_rx_timer(const uint8_t instance);
static void delete_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number);
static uint8_t change_rx_signaling_gptp_capable_timer(const uint8_t instance, const uint16_t port_number, \
    const int8_t new_log_rx_timeout_time);
static void reset_gptp_capable_rx_timeout_timer(const uint8_t instance, const uint16_t port_number);
static void process_message_interval_sync(uint8_t instance, uint16_t port_number, int8_t rcv_log_sync_interval);
static void update_delay_mechanism_and_check_cmlds(uint8_t instance, uint16_t port_number, e_delay_mechanism_t delay_mechanism);

/**********************************************************************************************************************
 * Function Name: initialize8021AS
 * Description  : Initialize the 802.1AS functionality
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize8021AS(void)
{
    uint8_t instance = 0;
    initialize_ptp_hardware_functionality();
    initialize_ptp_clock_timers(); // generates clock ids

    cyclic_message_generation_queue = (QueueHandle_t) xQueueCreate(MESSAGE_GENERATION_QUEUE_LENGTH,sizeof(st_message_trigger_t));

    for (instance = 0; instance < NUMBER_OF_INSTANCES; instance++)
    {
        initialize_data_sets(instance);
        initialize_domain_structures(instance);
        initialize_master_selection(instance);
        initialize_tx_signaling_gptp_capable_timer(instance);
        initialize_announce_tx_timers(instance);
        initialize_announce_rx_timeout_timer(instance);
        initialize_sync_tx_timers(instance);
    }
    initialize_pdelay_req_tx_timers();
    initialize_pdelay_response_rx_timer();
    initialize_pdelay_response_fu_rx_timer();
    init_sync_information_timer();
    map_instance_to_hardware_clock_timer();


    return;
}
/**********************************************************************************************************************
 * End of function initialize8021AS
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: asTask
 * Description  : 802.1AS Task
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void asTask(void)
{
    uint8_t instance_cnt = 0;
    bool external_port_configuration_enabled = false;

    for (uint8_t i = 0; i < NUMBER_OF_ETHERNET_PORTS; i++)
    {
        get_link_state(i, &link_state_check[i]);
        if (link_state_check[i] != link_state_last[i])
        {
            if (LINK_DOWN == link_state_check[i])
            {
                USR_LOG_INFO("Link down on Port %d", i + 1);
                for (instance_cnt = 0; instance_cnt < NUMBER_OF_INSTANCES; instance_cnt++)
                {
                    if (INSTANCE_ACTIVE == is_instance_active(instance_cnt))
                    {
                        //USR_LOG_INFO("Port_Number %u", i);
                        delete_gptp_capable_rx_timeout_timer(instance_cnt, i);
                        stop_gptp_capable_tx_timer(instance_cnt,i);
                        stop_pdelay_req_tx_timer(i);
                        g_domains[instance_cnt].per_port[i].as_capable = NOT_AS_CAPABLE;
                        g_domains[instance_cnt].per_port[i].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
                        g_domains[instance_cnt].per_port[i].global_port_parameters->mean_link_delay = 0;
                        g_domains[instance_cnt].per_port[i].global_port_parameters->neighbor_rate_ratio = 0;
                        if (SYNC_MASTER == g_sync_state[instance_cnt])
                        {
                            stop_tx_sync_timer(instance_cnt, i);
                            stop_tx_announce_timer(instance_cnt, i);
                        }
                        read_external_port_configuration_enabled(instance_cnt, &external_port_configuration_enabled);
                        if(false == external_port_configuration_enabled)
                        {
                            if (g_domains[instance_cnt].selected_state[i] == slave_port)
                            {
                                delete_sync_timeout_timer(instance_cnt);
                                stop_announce_rx_timeout_timer(instance_cnt,i);
                            }
                            g_master_selection[instance_cnt].port_specific[i].info_is = disabled;
                            g_master_selection[instance_cnt].selected[i] = false;
                            g_master_selection[instance_cnt].reselect[i] = true;
                            port_state_selection(instance_cnt);


                        }
                        //??
                        // if(i==get_slave_port(instance_cnt)){
                        //     reset_sync_role(instance_cnt);
                        // }
                        //??
                        stop_announce_rx_timeout_timer(instance_cnt, i);
                    }
                }
            }
            else if (LINK_DOWN != link_state_check[i])
            {
                USR_LOG_INFO("Link up on Port %d", i + 1);

                for (instance_cnt = 0; instance_cnt < NUMBER_OF_INSTANCES; instance_cnt++)
                {
                    if (INSTANCE_ACTIVE == is_instance_active(instance_cnt))
                    {
                        //USR_LOG_INFO("Instance %i active", instance_cnt);
                        start_gptp_capable_tx_timer(instance_cnt,i);
                        start_pdelay_req_tx_timer(i);
                    }
                }
            }
            else
            {
                ;
            }
        }
        link_state_last[i] = link_state_check[i];
    }
    for (instance_cnt = 0; instance_cnt < NUMBER_OF_INSTANCES; instance_cnt++)
    {
        if (INSTANCE_ACTIVE == is_instance_active(instance_cnt))
        {
            read_external_port_configuration_enabled(instance_cnt, &external_port_configuration_enabled);
            if ((!port_as_capable(instance_cnt)) && (SYNC_MASTER == g_sync_state[instance_cnt]) && \
                (false == external_port_configuration_enabled))
            {
                g_sync_state[instance_cnt] = SYNC_INIT;
                g_ptp_clock_timer[instance_cnt].in_operation = false;
                map_instance_to_hardware_clock_timer();
            }
        }

    }



}
/**********************************************************************************************************************
 * End of function asTask
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * Function Name: message_generation
 * Description  : Code for the message generation task; receives triggers from timer callback funtions
 * Arguments    : *pvParameters - unused
 * Return Value : None
 *********************************************************************************************************************/
void message_generation(void *pvParameters)
{
    /* All cyclically sent messages are generated by the following function calls. The timer callback methods trigger this by sending a st_message_trigger_t structure
    *  to the cyclic_message_generation_queue.
    */
    st_message_trigger_t received_message_trigger;
    FSP_PARAMETER_NOT_USED(pvParameters);

    while(pdTRUE==xQueueReceive(cyclic_message_generation_queue,&received_message_trigger,portMAX_DELAY))
    {
        {
            switch (received_message_trigger.message_type)
            {
                case MESSAGE_ID_PDELAY_REQUEST:

                    generate_pdelay_request_message(received_message_trigger.port_number);

                    break;
                case MESSAGE_ID_ANNOUNCE:

                    generate_announce_message(received_message_trigger.instance,received_message_trigger.port_number);

                    break;
                case MESSAGE_ID_SYNC:

                    generate_sync_message(received_message_trigger.instance,received_message_trigger.port_number);

                    break;

                case MESSAGE_ID_SIGNALING_GPTP_CAPABLE:

                    generate_signaling_gptp_capable_message(received_message_trigger.instance,received_message_trigger.port_number);

                    break;
                default:
                    USR_LOG_WARN("Message Type could not be matched");
                    break;
            }
        }
    }
}
/**********************************************************************************************************************
 * End of function message_generation
 *********************************************************************************************************************/



/**********************************************************************************************************************
 * Function Name: initialize_domain_structures
 * Description  : Initialize the structures for the synchronization domain
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_domain_structures(uint8_t instance)
{
    uint8_t port_count = 0;
    uint8_t priority1  = 0;
    uint64_t send_interval = 0;

    g_domains[instance].begin = false;
    if(err_successful==read_priority1(instance,&priority1))
    {
        if(priority1==255)
        {
            g_domains[instance].gm_present = false;
        }
        else
        {
            g_domains[instance].gm_present = true;
        }
    }
    memset(&g_domains[instance].clock_slave_time, 0, sizeof(st_timestamp_t));
    memset(&g_domains[instance].sync_receipt_time, 0, sizeof(st_timestamp_t));
    g_domains[instance].clock_source_freq_offset = 0;
    g_domains[instance].clock_source_phase_offset = 0;
    g_domains[instance].clock_source_time_base_indicator = 0;
    g_domains[instance].clock_source_time_base_indicator_old = 0;
    g_domains[instance].clock_source_last_phase_change = 0;
    g_domains[instance].clock_source_last_gm_freq_change = 0;
    g_domains[instance].current_time = 0;
    g_domains[instance].gm_rate_ratio = 1;
    g_domains[instance].gm_time_base_indicator = 0;
    g_domains[instance].last_gm_phase_change = 0;
    g_domains[instance].last_gm_freq_change = 0;
    g_domains[instance].local_clock_tick_interval = 0;
    g_domains[instance].local_time = 0;

    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        g_domains[instance].selected_state[port_count] = disabled_port;
    }

    memset(&g_domains[instance].master_time, 0, sizeof(st_timestamp_t));
    get_clock_identity(instance, &g_domains[instance].this_clock);
    g_domains[instance].parent_log_sync_interval = 0;
    g_domains[instance].instance_enable = true;
    g_domains[instance].sync_receipt_timeout_time = 0;
    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        g_domains[instance].per_port[port_count].as_capable = NOT_AS_CAPABLE;
        g_domains[instance].per_port[port_count].sync_receipt_timeout_time_interval = 0;
        read_current_log_sync_interval(instance,port_count,\
            &g_domains[instance].per_port[port_count].current_log_sync_interval);
        read_initial_log_sync_interval(instance, port_count,
            &g_domains[instance].per_port[port_count].inital_log_sync_interval);
        calculate_send_interval(g_domains[instance].per_port[port_count].inital_log_sync_interval,\
            &send_interval);
        g_domains[instance].per_port[port_count].sync_interval = send_interval;
        g_domains[instance].per_port[port_count].ptp_port_enabled = true;
        g_domains[instance].per_port[port_count].this_port = port_count + 1;
        g_domains[instance].per_port[port_count].sync_locked = true;
        g_domains[instance].per_port[port_count].neighbor_gptp_capable = NOT_NEIGHBOR_GPTP_CAPABLE;
        g_domains[instance].per_port[port_count].sync_slowdown = false;
        g_domains[instance].per_port[port_count].number_sync_transmission = 0;
        g_domains[instance].per_port[port_count].old_sync_interval = 0;
        g_domains[instance].per_port[port_count].gptp_capable_message_slowdown = false;
        g_domains[instance].per_port[port_count].number_gptp_capable_message_transmissions = 0;
        g_domains[instance].per_port[port_count].gptp_capable_message_interval = 0;
        g_domains[instance].per_port[port_count].old_gptp_capable_message_interval = 0;
        g_domains[instance].per_port[port_count].current_log_gptp_capable_message_interval = 0;
        g_domains[instance].per_port[port_count].sync_sequence_id = 0;
        g_domains[instance].per_port[port_count].one_step_receive = false;
        g_domains[instance].per_port[port_count].one_step_transmit = false;
        g_domains[instance].per_port[port_count].one_step_tx_oper = false;

        read_initial_log_gptp_capable_message_interval(instance, port_count, &g_domains[instance].\
            per_port[port_count].initial_log_gptp_capable_message_interval);
        g_global_port_parameters[port_count].current_log_pdelay_req_interval = 0;
        read_initial_log_pdelay_req_interval(instance, port_count,
            &g_global_port_parameters[port_count].initial_log_pdelay_req_interval);
        memset(&g_global_port_parameters[port_count].pdelay_request_time, 0, sizeof(uscaled_ns_t));
        read_allowed_lost_responses(instance, port_count, &g_global_port_parameters[port_count].\
            allowed_lost_responses);
        read_allowed_faults(instance, port_count, &g_global_port_parameters[port_count].allowed_faults);
         g_global_port_parameters[port_count].is_measuring_delay = false;
        read_mean_link_delay_thresh(instance, port_count, \
            &g_global_port_parameters[port_count].mean_link_delay_threshold);

        g_global_port_parameters[port_count].as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
        g_global_port_parameters[port_count].asymmetry_measurement_mode = false;
        g_global_port_parameters[port_count].neighbor_rate_ratio = 0;
        g_global_port_parameters[port_count].mean_link_delay = 0;
        g_global_port_parameters[port_count].delay_asymmetry = 0;
        g_global_port_parameters[port_count].compute_neighbor_rate_ratio = false;
        g_global_port_parameters[port_count].compute_mean_link_delay = false;
        g_global_port_parameters[port_count].port_oper = false;

        g_domains[instance].per_port[port_count].global_port_parameters = &g_global_port_parameters[port_count];

    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_domain_structures
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_sync_tx_timers
 * Description  : Initialize the timers for egress sync messages
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_sync_tx_timers(uint8_t instance)
{
    uint8_t  port_number    = 0;
    uint16_t timer_id       = 0;
    uint32_t send_interval  = 0;


    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        send_interval = (uint32_t)(pow(2, g_domains[instance].per_port[port_number].current_log_sync_interval) * 1000);
        build_timer_id(instance, port_number, &timer_id);
        /*Cast port_number to the data type of the function*/
         s_sync_tx_timer[instance][port_number] = (TimerHandle_t) xTimerCreate("syncTxTimer",
                                                    (send_interval / portTICK_PERIOD_MS),
                                                    pdTRUE,
                                                    (void *)timer_id,
                                                    trigger_sync_generation);

        if (NULL == s_sync_tx_timer[instance][port_number])
        {
            USR_LOG_INFO("Failed to create sync tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            g_domains[instance].per_port[port_number].current_log_sync_interval = g_domains[instance].\
                per_port[port_number].inital_log_sync_interval;
            update_current_log_sync_interval(instance, port_number, g_domains[instance].per_port[port_number].\
                current_log_sync_interval);

        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_sync_tx_timers
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_sync_timeout_timer
 * Description  : Initialize the timers for ingress sync timeouts
 * Arguments    : instance          - The number of the instance (domain number)
 *                slave_port        - The port number of the slave port for which the sync timeout timer should
 *                                    be started
 *                log_sync_interval - The log_sync_interval to calculate the sync timeout time
 * Return Value : None
 *********************************************************************************************************************/
void initialize_sync_timeout_timer(const uint8_t instance, const uint16_t slave_port, const int8_t log_sync_interval)
{
    uint8_t     sync_timeout_factor     = 0;
    uint16_t    timer_id                = 0;
    uint32_t    watchdog_timer_value    = 0;

    /*Casts are okay*/
    read_sync_receipt_timeout(instance, slave_port, &sync_timeout_factor);
    watchdog_timer_value = (uint32_t)(sync_timeout_factor * (pow(2, (double)log_sync_interval) * 1000));
    build_timer_id(instance, slave_port, &timer_id);
    /*Cast to data type of the variable of the used function*/
    if (NULL == s_sync_timeout_timer[instance])
    {
        s_sync_timeout_timer[instance] = (TimerHandle_t) xTimerCreate("syncTimeoutTimer",
                                            (watchdog_timer_value / portTICK_PERIOD_MS),
                                            pdTRUE,
                                            (void *)timer_id,
                                            sync_timeout_expired);

        if (NULL == s_sync_timeout_timer[instance])
        {
            USR_LOG_ERROR("FAILED to create sync timout timer for instance %u, port %u", instance, slave_port);
        }
        else
        {
            // USR_LOG_INFO("Create sync timeout timer for instance %u, port %u", instance, slave_port);

            initialize_follow_up_rx_timer(instance, slave_port, log_sync_interval);
            g_domains[instance].per_port[slave_port].sync_receipt_timeout_time_interval = watchdog_timer_value * 1000000;
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_sync_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_follow_up_rx_timer
 * Description  : Initialize timer to check if a follow up was received in time
 * Arguments    : slave_port        -   The port number of the slave port for which the follow up rx timer should
 *                                      be started
 *                log_sync_interval -   The log_sync_interval to calculate the follow up rx timeout time
 * Return Value : None
 *********************************************************************************************************************/
void initialize_follow_up_rx_timer(const uint8_t instance, const uint16_t slave_port, const int8_t log_sync_interval)
{
    uint8_t     sync_timeout_factor    = 0;
    uint16_t    timer_id               = 0;
    uint32_t    watchdog_timer_value   = 0;

    /*Casts are okay*/
    read_sync_receipt_timeout(instance, slave_port, &sync_timeout_factor);
    watchdog_timer_value = (uint32_t)(sync_timeout_factor * (pow(2, (double)log_sync_interval) * 1000));
    build_timer_id(instance, slave_port, &timer_id);
    /*Cast to data type of the variable of the used function*/
    s_follow_up_rx_timer[instance] = (TimerHandle_t) xTimerCreate("followUpRxTimer",
                                        (watchdog_timer_value / portTICK_PERIOD_MS),
                                        pdFALSE,
                                        (void *)timer_id,
                                        follow_up_rx_expired);

    if (NULL == s_follow_up_rx_timer[instance])
    {
        USR_LOG_ERROR("FAILED to create follow up rx timer for instance %u", instance);
    }
    else
    {
        /*USR_LOG_INFO("Create follow up rx timer for instance %u", instance);*/
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_follow_up_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_tx_signaling_gptp_capable
 * Description  : Initialize timer for transmission of gptp-capable signaling messages
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_tx_signaling_gptp_capable_timer(uint8_t instance)
{
    uint8_t     port_number     = 0;
    uint16_t    timer_id        = 0;
    uint32_t    send_interval   = 0;

    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        send_interval = (uint32_t)(pow(2, g_domains[instance].per_port[port_number].\
            initial_log_gptp_capable_message_interval) * 1000);
        build_timer_id(instance, port_number, &timer_id);
        /*Cast port_number to the data type of the function*/
        s_gptp_capable_tx_timer[instance][port_number] = (TimerHandle_t) xTimerCreate("txGptpCapable",
                                                    (send_interval / portTICK_PERIOD_MS),
                                                    pdTRUE,
                                                    (void *)timer_id,
                                                    trigger_signaling_gptp_capable_generation);

        if (NULL == s_gptp_capable_tx_timer[instance][port_number])
        {
            USR_LOG_ERROR("FAILED to initialize gptp capable tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval = \
                g_domains[instance].per_port[port_number].initial_log_gptp_capable_message_interval;
            update_current_log_gptp_capable_message_interval(instance,port_number, \
                g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval);
            /*USR_LOG_INFO("Create gptp capable tx timer for instance %u, port %u\n", instance, port_number);*/
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_tx_signaling_gptp_capable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_rx_signaling_gptp_capable_timer
 * Description  : Initialize timer for ingress gptp-capable signaling messages
 * Arguments    : instance                  - The number of the instance (domain number)
 *                port_number               - The port number
 *                log_gptp_capable_interval - The send interval for gptp capable signaling messages
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_rx_signaling_gptp_capable_timer(const uint8_t instance, const uint16_t port_number, \
    const int8_t log_gptp_capable_interval)
{
    uint8_t timeout_factor      = 0;
    uint16_t timer_id           = 0;
    uint32_t timeout_interval   = 0;

    read_gptp_capable_receipt_timeout(instance, port_number, &timeout_factor);
    timeout_interval = (uint32_t)(timeout_factor * (pow(2, (double)log_gptp_capable_interval) * 1000));
    build_timer_id(instance, port_number, &timer_id);
    s_gptp_capable_rx_timeout_timer[instance][port_number] = (TimerHandle_t) xTimerCreate("gptpCapableTimout",
                                                        (timeout_interval / portTICK_PERIOD_MS),
                                                        pdTRUE,
                                                        (void *)timer_id,
                                                        gptp_capable_rx_expired);

    if (NULL == s_gptp_capable_rx_timeout_timer[instance][port_number])
    {
        USR_LOG_INFO("Failed to create gptp capable timeout timer");
    }
    else
    {

        if (xTimerStart(s_gptp_capable_rx_timeout_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to start gptp capable timeout timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            /*USR_LOG_INFO("Start gptp capable timeout timer for instance %u port %u", instance, port_number);*/
        }
    }
}
/**********************************************************************************************************************
 * End of function initialize_rx_signaling_gptp_capable_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: follow_up_rx_expired
 * Description  : Detect if a follow up frame was not received for a two step sync frame
 * Arguments    : timer_id    -   The timer handle
 * Return Value : None
 *********************************************************************************************************************/
static void follow_up_rx_expired(TimerHandle_t timer_handle)
{
    uint8_t     instance    = 0;
    uint16_t    port_number = 0;
    uint16_t    timer_id    = 0;

    timer_id = (uint16_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &instance, &port_number);

    /*TBD: add correct parameter for domain number*/
    USR_LOG_INFO("follow up arrives to late for instance %u", instance);
    s_discard_follow_up[instance] = true;

    return;
}
/**********************************************************************************************************************
 * End of function follow_up_rx_expired
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: sync_timeout_expired
 * Description  : Timer callback function for synchronization timeouts
 * Arguments    : timer_handle - The handle to the expired timer
 * Return Value : None
 *********************************************************************************************************************/
static void sync_timeout_expired(TimerHandle_t timer_handle)
{
    st_timestamp_t timeout  = {0};
    uint8_t  instance       = 0;
    uint16_t port_number    = 0;
    uint16_t timer_id       = 0;
    uint64_t timeout_time   = 0;

    timer_id = (uint16_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &instance, &port_number);
    get_clock_value(SYNCRHONIZED_CLOCK_TIMER, &timeout);
    prepare_timestamps(&timeout, &timeout_time);
    USR_LOG_INFO("Sync-TimeOut");
    USR_LOG_INFO("timeout at %lld (sync. hardware time) for instance %u port %u", timeout_time, instance, port_number);

    if (g_master_selection[instance].external_port_configuration_enabled == false)
    {
        delete_sync_timeout_timer(instance);
        stop_announce_rx_timeout_timer(instance, port_number);
        update_sync_receipt_timeout_count(instance, port_number);
        g_domains[instance].sync_receipt_timeout_time = timeout_time;
        if ((g_domains[instance].gm_present == true) && (IS_AS_CAPABLE == g_domains[instance].per_port[port_number].as_capable))
        {
            announce_information_aged(instance,port_number);
        }


    }
    else
    {
        /*Try to change to redundant sync domain*/
        if (((WORKING_CLOCK_INSTANCE == instance) && \
             (true == g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].is_active)) || \
             ((WORKING_CLOCK_REDUNDANT_INSTANCE == instance) && \
             (true == g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].is_active)))
        {
            if (true == g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation)
            {
                g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation = true;
                g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation = false;
                xTimerStop(s_sync_timeout_timer[WORKING_CLOCK_INSTANCE], 0);
                xTimerStop(s_follow_up_rx_timer[WORKING_CLOCK_INSTANCE], 0);
                xTimerStart(s_sync_timeout_timer[WORKING_CLOCK_REDUNDANT_INSTANCE], 0);
                xTimerStart(s_follow_up_rx_timer[WORKING_CLOCK_REDUNDANT_INSTANCE], 0);
            }
            else if ((true == g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation))
            {
                g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation = true;
                g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation = false;
                xTimerStop(s_sync_timeout_timer[WORKING_CLOCK_REDUNDANT_INSTANCE], 0);
                xTimerStop(s_follow_up_rx_timer[WORKING_CLOCK_REDUNDANT_INSTANCE], 0);
                xTimerStart(s_sync_timeout_timer[WORKING_CLOCK_INSTANCE], 0);
                xTimerStart(s_follow_up_rx_timer[WORKING_CLOCK_INSTANCE], 0);
            }
            else
            {
                ;
            }
        }
        else
        {
            if (xTimerReset(s_sync_timeout_timer[instance], 0) != pdPASS)
            {
                USR_LOG_INFO("Failed to re-start sync timeout timer for instance %u", instance);
            }
            else
            {
                USR_LOG_INFO("Restart sync timer due to sync timeout in external port config");
            }
        }

    }

    map_instance_to_hardware_clock_timer();

    return;
}
/**********************************************************************************************************************
 * End of function sync_timeout_expired
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: gptp_capable_rx_expired
 * Description  : Timer callback function for gptp capable timeouts
 * Arguments    : timer_handle - The handleof the timer that has expired
 * Return Value : None
 *********************************************************************************************************************/
static void gptp_capable_rx_expired(TimerHandle_t timer_handle)
{
    uint8_t     instance        = 0;
    uint16_t    port_number     = 0;
    uint16_t    timer_id        = 0;
    uint8_t     domain_number   = 0;

    timer_id = (uint16_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &instance, &port_number);
    if (err_successful == read_domain_number(instance, &domain_number))
    {
        g_domains[instance].per_port[port_number].neighbor_gptp_capable     = false;
        g_domains[instance].per_port[port_number].as_capable                = false;
        delete_gptp_capable_rx_timeout_timer(instance, port_number);

        //switch to p2p (non CMLDS) delay mechanism only if the instance runs on Domain 0; backward compatibility to 802.1AS-2011
        if(0 == domain_number){
            update_delay_mechanism_and_check_cmlds(instance, port_number, p2p);
        }

        g_master_selection[instance].port_specific[port_number].info_is = disabled;
        g_master_selection[instance].selected[port_number] = false;
        g_master_selection[instance].reselect[port_number] = true;
        port_state_selection(instance);
        // if (SYNC_MASTER == g_sync_state[instance])
        // {
        //     stop_tx_sync_timer(instance, port_number);
        //     stop_tx_announce_timer(instance, port_number);
        //     if (!port_as_capable(instance))
        //     {
        //         g_sync_state[instance] = SYNC_INIT;
        //         g_ptp_clock_timer[instance].in_operation = false;
        //     }
        // }
        // if (SYNC_SLAVE == g_sync_state[instance])
        // {
        //     delete_sync_timeout_timer(instance);
        //     delete_announce_rx_timeout_timer(instance, port_number);
        // }

        USR_LOG_INFO("GPTP Capable Timeout for instance %u, port %u", instance, port_number);
    }

    map_instance_to_hardware_clock_timer();

    return;
}
/**********************************************************************************************************************
 * End of function follow_up_rx_expired
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: receive_8021_as_frame
 * Description  : Receive an ingress 802.1AS frame
 * Arguments    : port_number   - The ingress port number
 *                frame_buffer  - The associated frame_buffer
 *                rx_timestamp  - The ingress timestamp of the frame
 * Return Value : None
 *********************************************************************************************************************/
void receive_8021_as_frame(uint16_t port_number, uint8_t *frame_buffer, st_timestamp_t *working_time, \
    st_timestamp_t *rx_timestamp)
{
    uint8_t rcv_message_id      = 0;
    uint8_t rcv_domain_number   = 0;
    uint8_t instance            = 0;
    uint8_t instance_match      = 0;

    rcv_message_id = *(frame_buffer + MESSAGE_ID_OFFSET);
    rcv_message_id = rcv_message_id & 0x0F;
    rcv_domain_number = *(frame_buffer + DOMAIN_NUMBER_OFFSET);
    //USR_LOG_INFO("rcv_domain_number %u",rcv_domain_number);
    instance_match = find_instance(rcv_domain_number, &instance);

    if (err_successful == instance_match)
    {
        if ((g_domains[instance].per_port[port_number].ptp_port_enabled) && (g_domains[instance].instance_enable))
        {
            //USR_LOG_INFO("rcv_message_id %u on port %u", rcv_message_id, port_number);
            switch (rcv_message_id)
            {
                case MESSAGE_ID_SYNC:
                {
                    handle_sync_message(instance, port_number, frame_buffer, working_time, rx_timestamp);
                    break;
                }
                case MESSAGE_ID_FOLLOW_UP:
                {
                    handle_follow_up_message(instance, port_number, frame_buffer);
                    break;
                }
                case MESSAGE_ID_ANNOUNCE:
                {
                    handle_announce_message(instance, port_number, frame_buffer);
                    break;
                }
                case MESSAGE_ID_SIGNALING:
                {
                    handle_signaling_message(instance, port_number, frame_buffer);
                    break;
                }
                default:
                {
                    break;
                }
            }
        }
    }
    //Insance Enable check is not neede for pdelay messages as defined in 11.2.19 and 11.2.20 of IEEE 802.1AS-2020
    switch (rcv_message_id)
    {
        case MESSAGE_ID_PDELAY_REQUEST:
        {
            handle_pdelay_request_message(port_number, frame_buffer, rx_timestamp);
            break;
        }
        case MESSAGE_ID_PDELAY_RESPONSE:
        {
            handle_pdelay_response_message(port_number, frame_buffer, rx_timestamp);
            break;
        }
        case MESSAGE_ID_PDELAY_RESPONSE_FU:
        {
            handle_pdelay_response_follow_up_message(instance, port_number, frame_buffer);
            break;
        }
        default:
        {
            break;
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function receive_8021_as_frame
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_sync_message
 * Description  : Handle an ingress sync frame
 * Arguments    : instance      - The associated instance
 *                port_number   - The ingress port number
 *                frame_buffer  - The associated frame_buffer
 *                working_time  - The timestamped value of the controlled hardware clock
 *                rx_timestamp  - The ingress timestamp
 * Return Value : None
 *********************************************************************************************************************/
static void handle_sync_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer, \
    st_timestamp_t *working_time, st_timestamp_t *rx_timestamp)
{
    /*Cast from frame buffer to frame structure*/
    st_sync_frame_t *p_sync_frame = (st_sync_frame_t *)frame_buffer;
    st_timestamp_t origin_timestamp = {0};
    uint8_t rcv_version_ptp = 0;
    uint8_t is_two_step_flag = 0;
    uint16_t rcv_sdoid = 0;
    int64_t correction_field_value = 0;
    int8_t rcv_log_msg_interval = 0;

    rcv_version_ptp = (p_sync_frame->ptp_header.minor_version_ptp_version_ptp & 0x0F);
    rcv_sdoid = (p_sync_frame->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid = rcv_sdoid + p_sync_frame->ptp_header.minor_sdoid;
    rcv_log_msg_interval = p_sync_frame->ptp_header.log_message_interval;
    //USR_LOG_INFO("---");
    //USR_LOG_INFO("selected_state %u", g_domains[instance].selected_state[port_number]);
    //USR_LOG_INFO("AS_CAPABLE %u Port %u", g_domains[0].per_port[port_number].as_capable, port_number);

    if ((slave_port == g_domains[instance].selected_state[port_number]) && (VERSION_PTPV2 == rcv_version_ptp) &&\
        (SDOID_GPTP == rcv_sdoid) && (IS_AS_CAPABLE == g_domains[instance].per_port[port_number].as_capable))
    {
        reset_sync_timeout_timer(instance,rcv_log_msg_interval);
        s_sync_rx_sequence_id[instance][port_number] = NTOHS(p_sync_frame->ptp_header.sequence_id);
        memcpy(&s_rx_sync_timestamp[instance], rx_timestamp, sizeof(st_timestamp_t));
        memcpy(&s_sync_working_clock_timestamp[instance][port_number],working_time,sizeof(st_timestamp_t));
        is_two_step_flag = ((HTONS(p_sync_frame->ptp_header.flags) & TWOSTEP_FLAG)) >> 9;

        if (is_two_step_flag)
        {
            start_follow_up_rx_timer(instance);
            s_correction_field_sync[instance] = NTOHLL(p_sync_frame->ptp_header.correction_field);

            /*Cast from frame structure to frame buffer data type*/
            update_sync_message(instance, port_number, (uint8_t *)frame_buffer);
            update_rx_sync_count(instance, port_number);
        }
        else
        {
            /*TBD: Abfrage hinzufügen, ob die Domäne zum Timer0 gehört um ggf. die HW-Uhr oder eine andere Uhr zu steuern*/
            origin_timestamp.seconds_msb = NTOHS(p_sync_frame->sync_message.origin_timestamp.seconds_msb);
            origin_timestamp.seconds_lsb = NTOHL(p_sync_frame->sync_message.origin_timestamp.seconds_lsb);
            origin_timestamp.nanoseconds = NTOHL(p_sync_frame->sync_message.origin_timestamp.nanoseconds);
            correction_field_value = NTOHLL(p_sync_frame->ptp_header.correction_field);
            processing_master_time(instance, &origin_timestamp, working_time, rx_timestamp, correction_field_value,\
                                   g_domains[instance].per_port[port_number].global_port_parameters->mean_link_delay);

            update_one_step_sync_message(instance, port_number, (uint8_t *)frame_buffer);
            update_rx_one_step_sync_count(instance, port_number);
        }
        g_domains[instance].parent_log_sync_interval = rcv_log_msg_interval;
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_sync_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_follow_up_message
 * Description  : Handle an ingress follow up frame
 * Arguments    : instance      - The associated instance
 *                port_number   - The ingress port_number
 *                frame_buffer  - The associated frame buffer
 *                working_time  - The synchronized time from timer 1
 * Return Value : None
 *********************************************************************************************************************/
static void handle_follow_up_message(uint8_t instance, uint16_t port_number, uint8_t * p_frame_buffer)
{
    /*Cast from frame buffer to frame sturcuture data type*/
    st_follow_up_frame_t *p_follow_up_frame         = (st_follow_up_frame_t *)p_frame_buffer;
    st_timestamp_t precise_origin_timestamp         = {0};
    uint8_t rcv_version_ptp                         = 0;
    uint16_t rcv_sdoid                              = 0;
    int64_t correction_field_value                 = 0;
    int64_t correction_value                       = 0;
    int32_t current_cumulative_scaled_rate_offset   = 0;
    int32_t new_cumulative_scaled_rate_offset       = 0;
    uint16_t rcv_sequence_id                        = 0;

    rcv_version_ptp = (p_follow_up_frame->ptp_header.minor_version_ptp_version_ptp & 0xF);
    rcv_sdoid = (p_follow_up_frame->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid = rcv_sdoid + p_follow_up_frame->ptp_header.minor_sdoid;
    rcv_sequence_id = NTOHS(p_follow_up_frame->ptp_header.sequence_id);


    if ((slave_port == g_domains[instance].selected_state[port_number]) &&\
        (VERSION_PTPV2 == rcv_version_ptp) && (SDOID_GPTP == rcv_sdoid) &&\
        (IS_AS_CAPABLE == g_domains[instance].per_port[port_number].as_capable)&&\
        (rcv_sequence_id == s_sync_rx_sequence_id[instance][port_number])&&\
        (false == s_discard_follow_up[instance]))
    {
        stop_follow_up_rx_timer(instance);
        precise_origin_timestamp.seconds_msb = HTONS(p_follow_up_frame->follow_up_message.\
            precise_origin_timestamp.seconds_msb);
        precise_origin_timestamp.seconds_lsb = HTONL(p_follow_up_frame->follow_up_message.\
            precise_origin_timestamp.seconds_lsb);
        precise_origin_timestamp.nanoseconds = HTONL(p_follow_up_frame->follow_up_message.\
            precise_origin_timestamp.nanoseconds);
        correction_field_value = NTOHLL(p_follow_up_frame->ptp_header.correction_field);
        correction_value = correction_field_value + s_correction_field_sync[instance];

        current_cumulative_scaled_rate_offset = NTOHL(p_follow_up_frame->follow_up_message.\
                                                        follow_up_information_tlv.cumulative_scaled_rate_offset);
        new_cumulative_scaled_rate_offset = calculate_cumulative_scaled_rate_offset(instance, \
                                                                                    current_cumulative_scaled_rate_offset);

        /*ToDo: Abfrage ergänzen die in prüft, ob die HW-Uhr genutzt werden muss oder nicht*/
        /*if (((instance == g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].timer_id) || \
            (instance == g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].timer_id)) && \
            (true == g_ptp_clock_timer[instance].in_operation))
            {*/

        processing_master_time(instance, &precise_origin_timestamp, &s_sync_working_clock_timestamp[instance][port_number],\
                        &s_rx_sync_timestamp[instance], correction_value, g_domains[instance].per_port[port_number].global_port_parameters->mean_link_delay);
            //}


        /*Cast from frame structure to frame buffer*/
        update_follow_up_message(instance, port_number, (uint8_t *)p_frame_buffer, new_cumulative_scaled_rate_offset);
        update_rx_follow_up_count(instance, port_number);

    }
    else
    {
        update_rx_ptp_packet_discard_count(instance, port_number);
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_follow_up_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_signaling_message
 * Description  : Handle an ingress signaling frame
 * Arguments    : instance      - The associated instance
 *                port_number   - The ingress port number
 *                frame_buffer  - Pointer to the associated frame buffer
 * Return Value : None
 *********************************************************************************************************************/
static void handle_signaling_message(uint8_t instance, uint16_t port_number, uint8_t * p_frame_buffer)
{
    uint16_t rcv_tlv_type = 0;
    uint32_t rcv_gptp_organization_sub_type = 0;

    rcv_tlv_type = HTONS(*((uint16_t*)(p_frame_buffer + TLV_TYPE_SIGNALING_OFFSET)));
    switch (rcv_tlv_type)
    {
    case TLV_TYPE_MESSAGE_INTERVAL_REQUEST:
    {
        handle_signaling_message_interval_request(instance, port_number, p_frame_buffer);
        break;
    }
    case TLV_TYPE_GPTP_CAPABLE:
    {
        rcv_gptp_organization_sub_type = (NTOHL(*((uint32_t*)(p_frame_buffer + ORG_SUB_TYPE_GPTP_SIGNALING_OFFFSET))) >> 8);
        switch (rcv_gptp_organization_sub_type)
        {
            case ORGANIZATION_SUB_TYPE_GPTP_CAPABLE:
            {
                handle_signaling_gptp_capable(instance, port_number, p_frame_buffer);
                break;
            }
            case ORGANIZATION_SUB_TYPE_GPTP_INTERVAL_REQUEST:
            {
                handle_signaling_gptp_capable_interval_request(instance, port_number, p_frame_buffer);
                break;
            }
            default:
            {
                USR_LOG_INFO("Unknown Organization Subtype for TLV Type 0x8000");
                break;
            }
        }
        break;
    }
    default:
    {
        USR_LOG_INFO("Unknown Signaling TLV");
    }
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_signaling_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_signaling_message_interval_request
 * Description  : Handle an ingress signaling frame with an interval messaage request tlv
 * Arguments    : instance      - The associated instance
 *                port_number   - The ingress port number
 *                frame_buffer  - Pointer to the associated frame buffer
 * Return Value : None
 *********************************************************************************************************************/
static void handle_signaling_message_interval_request(uint8_t instance, uint16_t port_number, \
    uint8_t * p_frame_buffer)
{
    st_interval_request_frame_t * p_interval_request = \
        (st_interval_request_frame_t*)p_frame_buffer;

    int8_t  rcv_log_link_delay_interval = 0;
    int8_t  rcv_log_sync_interval       = 0;
    int8_t  rcv_log_announce_interval   = 0;
    bool    use_mgt_settable_log_announce_interval = false;
    bool    use_mgt_settable_log_sync_interval = false;
    bool    use_mgt_settable_log_pdelay_interval = false;
    /* uint8_t rcv_flags                   = 0; */

    //USR_LOG_INFO("rcv message interval request");
    rcv_log_link_delay_interval = p_interval_request->interval_request.message_interval_request_tlv.\
        log_link_delay_interval;
    rcv_log_sync_interval       = p_interval_request->interval_request.message_interval_request_tlv.\
        log_time_sync_interval;
    rcv_log_announce_interval   = p_interval_request->interval_request.message_interval_request_tlv.\
        log_announce_interval;
    /* rcv_flags                   = p_interval_request->interval_request.message_interval_request_tlv.flags; */
    read_use_mgt_settable_log_announce_interval(instance,port_number,&use_mgt_settable_log_announce_interval);
    read_use_mgt_settable_log_sync_interval(instance,port_number,&use_mgt_settable_log_sync_interval);
    read_use_mgt_settable_log_pdelay_req_interval(instance,port_number,&use_mgt_settable_log_pdelay_interval);
    if(!use_mgt_settable_log_announce_interval)
    {
        process_message_interval_announce(instance, port_number, rcv_log_announce_interval);
    }
    if(!use_mgt_settable_log_sync_interval)
    {
        process_message_interval_sync(instance, port_number, rcv_log_sync_interval);
    }
    if(!use_mgt_settable_log_pdelay_interval)
    {
        process_message_interval_request_pdelay(port_number, rcv_log_link_delay_interval);
    }




    return;
}
/*****************************************************************************************************************S*****
 * End of function handle_signaling_message_interval_request
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_signaling_gptp_capable
 * Description  : Handle an igress signaling gptp capable message
 * Arguments    : instance      - The associated instance
 *                port_number   - The ingress port number
 *                frame_buffer  - The frame_buffer to the associated sync message
 * Return Value : None
 *********************************************************************************************************************/
static void handle_signaling_gptp_capable(const uint8_t instance, const uint16_t port_number, \
    const uint8_t * p_frame_buffer)
{
    st_gptp_capable_frame_t * p_gptp_capable            = (st_gptp_capable_frame_t *) p_frame_buffer;
    int8_t rcv_gptp_capable_message_interval            = 0;
    static int8_t s_old_gptp_capable_message_interval   = 0;

    rcv_gptp_capable_message_interval = p_gptp_capable->gptp_capable.gptp_cpable_tlv.log_gptp_capable_message_interval;
    update_delay_mechanism_and_check_cmlds(instance, port_number, common_p2p);

    //if a neighbour instance starts sending gptp_capable set IS_NEIGHBOR_GPTP_CAPABLE and check for as_capable on the port
    if(IS_NEIGHBOR_GPTP_CAPABLE!=g_domains[instance].per_port[port_number].neighbor_gptp_capable)
    {
        g_domains[instance].per_port[port_number].neighbor_gptp_capable = IS_NEIGHBOR_GPTP_CAPABLE;
        if(true==g_domains[instance].per_port[port_number].global_port_parameters->as_capable_across_domains)
        {
            check_as_capable(port_number);
        }
    }

    if (NULL == s_gptp_capable_rx_timeout_timer[instance][port_number])
    {
        initialize_rx_signaling_gptp_capable_timer(instance, port_number, rcv_gptp_capable_message_interval);
    }
    else if (s_old_gptp_capable_message_interval != rcv_gptp_capable_message_interval)
    {
        change_rx_signaling_gptp_capable_timer(instance, port_number, rcv_gptp_capable_message_interval);
    }
    else
    {
        reset_gptp_capable_rx_timeout_timer(instance, port_number);
    }

    s_old_gptp_capable_message_interval = rcv_gptp_capable_message_interval;

    return;
}
/**********************************************************************************************************************
 * End of function handle_signaling_gptp_capable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_signaling_gptp_capable_interval_request
 * Description  : Handle an igress signaling gptp capable message interval request
 * Arguments    : instance      - THe associated instance
 *                port_number   - The ingress port number
 *                frame_buffer  - The frame_buffer to the associated sync message
 * Return Value : None
 *********************************************************************************************************************/
static void handle_signaling_gptp_capable_interval_request(uint8_t instance, uint16_t port_number, \
    uint8_t * p_frame_buffer)
{
    st_gptp_capable_message_interval_request_frame_t * p_gptp_capable_interval_request      = \
        (st_gptp_capable_message_interval_request_frame_t*) p_frame_buffer;
    int8_t rcv_loc_gptp_capable_message_interval                                            = 0;
    int8_t initial_log_gptp_capable_message_interval                                        = 0;
    int8_t old_log_gptp_capable_message_interval                                            = 0;

    rcv_loc_gptp_capable_message_interval = p_gptp_capable_interval_request->gptp_capable_message_interval_request.\
        gptp_message_interval_request_tlv.log_gptp_capable_message_interval;
    read_current_log_gptp_capable_message_interval(instance,port_number, \
                    &old_log_gptp_capable_message_interval);
    switch(rcv_loc_gptp_capable_message_interval)
    {
        case STOP_SENDING:
        {
            stop_gptp_capable_tx_timer(instance,port_number);
            break;
        }
        case NO_CHANGE:
        {
            break;
        }
        case SET_CURRENT_TO_INITAL:
        {
            read_initial_log_gptp_capable_message_interval(instance,port_number,\
                &initial_log_gptp_capable_message_interval);
            update_current_log_gptp_capable_message_interval(instance,port_number,\
                initial_log_gptp_capable_message_interval);
            g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval =\
                initial_log_gptp_capable_message_interval;
        }
        default:
        {

            if((rcv_loc_gptp_capable_message_interval>-25)&&(rcv_loc_gptp_capable_message_interval<25))
            {
                update_current_log_gptp_capable_message_interval(instance,port_number,rcv_loc_gptp_capable_message_interval);
                g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval =\
                    rcv_loc_gptp_capable_message_interval;
            }

            break;
        }
    }
    if(old_log_gptp_capable_message_interval<g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval)
    {
        g_domains[instance].per_port[port_number].gptp_capable_message_slowdown = true;
    }
    else if (false == g_domains[instance].per_port[port_number].gptp_capable_message_slowdown)
    {
        change_gptp_capable_tx_timer(instance,port_number,g_domains[instance].per_port[port_number].current_log_gptp_capable_message_interval);
    }
    return;
}
/**********************************************************************************************************************
 * End of function handle_signaling_gptp_capable_interval_request
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_sync_message
 * Description  : Forward an ingress sync frame
 * Arguments    : instance      - The number of the instance
 *                port_number   - The egress port number
 *                frame_buffer  - The frame_buffer to the associated sync message
 * Return Value : None
 *********************************************************************************************************************/
static void update_sync_message(uint8_t instance, uint16_t port_number, uint8_t * frame_buffer)
{
    /*Cast from frame buffer to frame structure*/
    st_sync_frame_t * p_sync_frame = (st_sync_frame_t *)frame_buffer;
    uint16_t port_count = 0;

    memcpy(p_sync_frame->ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(instance, &p_sync_frame->ptp_header.source_port_identity.clock_identity);
    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        if (port_number != port_count)
        {
            p_sync_frame->ptp_header.source_port_identity.port_number = HTONS(port_count + 1);
            if ((LINK_DOWN != link_state_check[port_count]) && \
            (g_domains[instance].per_port[port_count].ptp_port_enabled) && \
            (master_port == g_domains[instance].selected_state[port_count]) && \
            (IS_AS_CAPABLE == g_domains[instance].per_port[port_count].as_capable))
            {
                /*Cast from frame structure to frame buffer*/
                send_frame(port_count, (ETH_HEADER_LEN + MESSAGE_LEN_SYNC), \
                           (uint8_t *)p_sync_frame, &s_tx_sync_timestamp[instance][port_count], false);
                update_tx_sync_count(instance, port_count);
            }
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function update_sync_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_one_step_sync_message
 * Description  : Forward and modify an ingress one step sync frame
 * Arguments    : instance      - The number of the instance
 *                domain_number - The domain number
 *                port_number   - The egress port number
 *                frame_buffer  - The frame_buffer to the associated sync message
 * Return Value : None
 *********************************************************************************************************************/
static void update_one_step_sync_message(uint8_t instance, uint16_t port_number, \
    uint8_t *frame_buffer)
{
    st_sync_frame_t *p_sync_frame = (st_sync_frame_t *)frame_buffer;
    uint16_t port_count = 0;
    uint16_t sequence_id = 0;

    memcpy(p_sync_frame->ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    p_sync_frame->ptp_header.flags |= HTONS(TWOSTEP_FLAG);
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(instance, &p_sync_frame->ptp_header.source_port_identity.clock_identity);
    sequence_id = NTOHS(p_sync_frame->ptp_header.sequence_id);
    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        if (port_number != port_count)
        {
            p_sync_frame->ptp_header.source_port_identity.port_number = HTONS(port_count + 1);
            if ((LINK_DOWN != link_state_check[port_count]) && \
                (g_domains[instance].per_port[port_count].ptp_port_enabled) && \
                (master_port == g_domains[instance].selected_state[port_count]) && \
                (IS_AS_CAPABLE == g_domains[instance].per_port[port_count].as_capable))
            {
                /*Cast from frame structure to frame buffer*/
                /*TBD: add correct parameter for domain number*/
                send_frame(port_count, (ETH_HEADER_LEN + MESSAGE_LEN_SYNC), \
                           (uint8_t *)p_sync_frame, &s_tx_sync_timestamp[instance][port_count], true);
                generate_follow_up_message(instance, port_number, sequence_id, \
                    &s_tx_sync_timestamp[instance][port_count]);
                update_tx_sync_count(instance, port_count);
            }
        }
    }
}
/**********************************************************************************************************************
 * End of function update_one_step_sync_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_follow_up_message
 * Description  : Update an incoming follow up frame
 * Arguments    : port_number                           - The ingress port number
 *                frame_buffer                          - The frame buffer of the assocaited follow up message
 *                new_cumulative_scaled_rate_offset     - The cumulative scaled rate offset
 * Return Value : None
 *********************************************************************************************************************/
static void update_follow_up_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer,\
    int32_t new_cumulative_scaled_rate_offset)
{
    /*Cast from frame buffer to frame structure*/
    st_follow_up_frame_t *p_follow_up = (st_follow_up_frame_t *)frame_buffer;
    uint16_t port_count = 0;
    int64_t current_correction_field_value = 0;
    int64_t new_correction_field_value = 0;

    memcpy(p_follow_up->ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);

    current_correction_field_value = NTOHLL(p_follow_up->ptp_header.correction_field);

    get_clock_identity(instance, &p_follow_up->ptp_header.source_port_identity.clock_identity);

    p_follow_up->follow_up_message.follow_up_information_tlv.cumulative_scaled_rate_offset =
        HTONL(new_cumulative_scaled_rate_offset);

    update_cumulative_rate_ratio(instance, new_cumulative_scaled_rate_offset);

    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        if (port_number != port_count)
        {
            if ((LINK_DOWN != link_state_check[port_count]) && (g_domains[instance].per_port[port_count].ptp_port_enabled) &&\
                (IS_AS_CAPABLE == g_domains[instance].per_port[port_count].as_capable) &&\
                (master_port ==  g_domains[instance].selected_state[port_count]))
            {
                p_follow_up->ptp_header.source_port_identity.port_number = HTONS(port_count + 1);

                new_correction_field_value = calculate_correction_field(\
                    current_correction_field_value, &s_rx_sync_timestamp[instance], &s_tx_sync_timestamp[instance][port_count],\
                    g_domains[instance].per_port[get_slave_port(instance)].global_port_parameters->mean_link_delay,g_domains[instance].gm_rate_ratio);
                p_follow_up->ptp_header.correction_field = HTONLL(new_correction_field_value);
                /*Cast from frame structure to frame buffer*/
                send_frame(port_count, (ETH_HEADER_LEN + MESSAGE_LEN_FOLLOW_UP), \
                           (uint8_t *)p_follow_up, NULL, false);
                update_tx_follow_up_count(instance, port_count);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function update_follow_up_message
 *********************************************************************************************************************/

 /**********************************************************************************************************************
 * Function Name: trigger_sync_generation
 * Description  : Trigger the generation of a sync message
 * Arguments    : timer_handle   - Handle for the timer
 * Return Value : None
 *********************************************************************************************************************/
static void trigger_sync_generation(TimerHandle_t timer_handle)
{
    st_message_trigger_t message_trigger;
    uint32_t    timer_id;
    timer_id = (uint32_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id,&message_trigger.instance,&message_trigger.port_number);
    message_trigger.message_type = MESSAGE_ID_SYNC;
    xQueueSend(cyclic_message_generation_queue,&message_trigger,0);
    return;
}
/**********************************************************************************************************************
 * End of function trigger_sync_generation
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_sync_message
 * Description  : Generate a sync frame
 * Arguments    : instance  - The instance number
 *              : tx_port   - The tx_port number
 * Return Value : None
 *********************************************************************************************************************/
static void generate_sync_message(uint8_t instance, uint16_t tx_port)
{
    st_sync_frame_t sync_frame  = {0};
    uint8_t     domain_number   = 0;
    uint16_t    sequence_id     = 0;
    uint8_t     sync_receipt_timeout = 0;
    int8_t      current_log_sync_interval = 0;
    read_domain_number(instance, &domain_number);
    memcpy(sync_frame.ethernet_header.destination_address, MULTICASTMAC, MAC_ADDRESS_LEN);
    memcpy(sync_frame.ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    sync_frame.ethernet_header.ether_type = HTONS(PTP_ETHER_TYPE);
    sync_frame.ptp_header.major_sdoid_message_type = ((SDOID_GPTP & 0xFF00) >> 4) + MESSAGE_ID_SYNC;
    sync_frame.ptp_header.minor_version_ptp_version_ptp = (MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    sync_frame.ptp_header.message_length = HTONS(MESSAGE_LEN_SYNC);
    sync_frame.ptp_header.domain_number = domain_number;
    sync_frame.ptp_header.minor_sdoid = (SDOID_GPTP & 0x00FF);
    sync_frame.ptp_header.flags = HTONS(TWOSTEP_FLAG);
    sync_frame.ptp_header.correction_field = 0;
    sync_frame.ptp_header.message_type_specific = 0;
    get_clock_identity(instance, &sync_frame.ptp_header.source_port_identity.clock_identity);
    sync_frame.ptp_header.source_port_identity.port_number = HTONS(tx_port + 1);
    sync_frame.ptp_header.sequence_id = HTONS(s_sync_tx_sequence_id[instance][tx_port]);
    sequence_id = s_sync_tx_sequence_id[instance][tx_port];
    sync_frame.ptp_header.control_field = CONTROL_FIELD;
    sync_frame.ptp_header.log_message_interval = g_domains[instance].per_port[tx_port].current_log_sync_interval;

    if ((LINK_DOWN != link_state_check[tx_port]) && (g_domains[instance].per_port[tx_port].ptp_port_enabled) && \
        (IS_AS_CAPABLE == g_domains[instance].per_port[tx_port].as_capable) &&\
        (g_domains[instance].selected_state[tx_port] == master_port))
    {
        /*Cast from frame structure to frame buffer*/
        send_frame(tx_port, (ETH_HEADER_LEN + MESSAGE_LEN_SYNC + ETHERNET_FRAME_AVAILABLE_MINIMUM_SIZE_TO_SEND), (uint8_t *)&sync_frame, \
                   &s_tx_sync_timestamp[instance][tx_port], true);

        generate_follow_up_message(instance, tx_port, sequence_id, \
            &s_tx_sync_timestamp[instance][tx_port]);

        if (s_sync_tx_sequence_id[instance][tx_port] < MAX_SEQUENCE_ID)
        {
            s_sync_tx_sequence_id[instance][tx_port]++;
        }
        else
        {
            s_sync_tx_sequence_id[instance][tx_port] = 0;
        }
        update_tx_sync_count(instance, tx_port);
    }

    if(g_domains[instance].per_port[tx_port].sync_slowdown)
    {
        read_sync_receipt_timeout(instance,tx_port,&sync_receipt_timeout);
        if(g_domains[instance].per_port[tx_port].number_sync_transmission>=sync_receipt_timeout)
        {
            read_current_log_sync_interval(instance,tx_port,&current_log_sync_interval);
            change_tx_sync_timer_interval(instance,tx_port,current_log_sync_interval);
            g_domains[instance].per_port[tx_port].number_sync_transmission = 0;
            g_domains[instance].per_port[tx_port].sync_slowdown = false;
        }
        else
        {
            g_domains[instance].per_port[tx_port].number_sync_transmission++;
        }
    }
    else
    {
        g_domains[instance].per_port[tx_port].number_sync_transmission = 0;
    }

    return;
}
/**********************************************************************************************************************
 * End of function generate_sync_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_follow_up_message
 * Description  : Generate a follow up frame in case of sync-master role or sync-slave with a one-step neighbor on the
 *                slave port
 * Arguments    : instance          - The associated instance
 *                port_number       - The egress port number
 *                sequence_id       - The sequence id of the associated sync message
 *                tx_sync_timestamp - The tx timestamp of the associated sync message
 * Return Value : None
 *********************************************************************************************************************/
static void generate_follow_up_message(uint8_t instance, uint16_t port_number,\
    uint16_t sequence_id, st_timestamp_t *tx_sync_timestamp)
{
    st_follow_up_frame_t follow_up_frame = {0};
    st_timestamp_t origin_timestamp = {0};

    memcpy(&origin_timestamp, tx_sync_timestamp, sizeof(st_timestamp_t));

    memcpy(follow_up_frame.ethernet_header.destination_address, MULTICASTMAC, MAC_ADDRESS_LEN);
    memcpy(follow_up_frame.ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    follow_up_frame.ethernet_header.ether_type = HTONS(PTP_ETHER_TYPE);
    follow_up_frame.ptp_header.major_sdoid_message_type = ((SDOID_GPTP & 0xFF00) >> 4) +
                                                          MESSAGE_ID_FOLLOW_UP;
    follow_up_frame.ptp_header.minor_version_ptp_version_ptp = (MINOR_VERSION_PTP << 4) +
                                                               VERSION_PTPV2;
    follow_up_frame.ptp_header.message_length = HTONS(MESSAGE_LEN_FOLLOW_UP);
    read_domain_number(instance, &follow_up_frame.ptp_header.domain_number);
    follow_up_frame.ptp_header.minor_sdoid = (SDOID_GPTP & 0x00FF);
    follow_up_frame.ptp_header.flags = HTONS(NO_FLAGS);
    follow_up_frame.ptp_header.correction_field = 0;
    follow_up_frame.ptp_header.message_type_specific = 0;
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(instance, &follow_up_frame.ptp_header.source_port_identity.clock_identity);
    follow_up_frame.ptp_header.source_port_identity.port_number = HTONS(port_number + 1);
    follow_up_frame.ptp_header.sequence_id = HTONS(sequence_id);
    follow_up_frame.ptp_header.control_field = CONTROL_FIELD;
    follow_up_frame.ptp_header.log_message_interval = g_domains[instance].per_port[port_number].current_log_sync_interval;

    follow_up_frame.follow_up_message.precise_origin_timestamp.seconds_msb = HTONS(
        origin_timestamp.seconds_msb);
    follow_up_frame.follow_up_message.precise_origin_timestamp.seconds_lsb = HTONL(
        origin_timestamp.seconds_lsb);
    follow_up_frame.follow_up_message.precise_origin_timestamp.nanoseconds = HTONL(
        origin_timestamp.nanoseconds);
    follow_up_frame.follow_up_message.follow_up_information_tlv.tlv_type = HTONS(
        TLV_TYPE_ORGANIZATION_EXTENSION);
    follow_up_frame.follow_up_message.follow_up_information_tlv.length_field = HTONS(
        TLV_TYPE_ORGANIZATION_EXTENSION_LEN);
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_id[0] = 0x00;
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_id[1] = 0x80;
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_id[2] = 0xC2;
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_sub_type[0] = 0x00;
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_sub_type[1] = 0x00;
    follow_up_frame.follow_up_message.follow_up_information_tlv.organization_sub_type[2] = 0x01;

    follow_up_frame.follow_up_message.follow_up_information_tlv.cumulative_scaled_rate_offset = 0;
    follow_up_frame.follow_up_message.follow_up_information_tlv.gm_time_base_indicator = 0;
    memset(follow_up_frame.follow_up_message.follow_up_information_tlv.last_gm_phase_change, 0,
           LAST_GM_PHASE_CHANGE_LEN);

    follow_up_frame.follow_up_message.follow_up_information_tlv.scaled_last_gm_freq_change = 0;

    if ((LINK_DOWN != link_state_check[port_number]) && (g_domains[instance].per_port[port_number].ptp_port_enabled) &&\
        (IS_AS_CAPABLE == g_domains[instance].per_port[port_number].as_capable) &&(master_port == g_domains[instance].selected_state[port_number] ))
    {
        /* Cast from frame structure to frame buffer */
        send_frame(port_number, (ETH_HEADER_LEN + MESSAGE_LEN_FOLLOW_UP), (uint8_t *)&follow_up_frame, NULL, \
                    false);

        update_tx_follow_up_count(instance, port_number);
    }

    return;
}
/**********************************************************************************************************************
 * End of function generate_follow_up_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: trigger_signaling_gptp_capable_generation
 * Description  : Generate a signaling messages with a gptp capable tlv
 * Arguments    : timer_handle   - The handle to the timer
 * Return Value : None
 *********************************************************************************************************************/
static void trigger_signaling_gptp_capable_generation(TimerHandle_t timer_handle)
{
    uint32_t                timer_id    = 0;
    st_message_trigger_t    message_trigger;
    timer_id = (uint32_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &message_trigger.instance, &message_trigger.port_number);
    message_trigger.message_type = MESSAGE_ID_SIGNALING_GPTP_CAPABLE;
    xQueueSend(cyclic_message_generation_queue,&message_trigger,0);
    return;
}
/**********************************************************************************************************************
 * End of function trigger_signaling_gptp_capable_generation
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_signaling_gptp_capable_message
 * Description  : Generate a signaling messages with a gptp capable tlv
 * Arguments    : instance      - the instance number
 *              : port_number   - the port number
 * Return Value : None
 *********************************************************************************************************************/
static void generate_signaling_gptp_capable_message(uint8_t instance, uint16_t port_number)
{
    st_gptp_capable_frame_t gptp_capable = {0};
    uint8_t gptp_capable_receipt_timeout = 0;
    int8_t current_log_gptp_capable_message_interval = 0;

    memcpy(gptp_capable.ethernet_header.destination_address, MULTICASTMAC, MAC_ADDRESS_LEN);
    memcpy(gptp_capable.ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    gptp_capable.ethernet_header.ether_type                 = HTONS(PTP_ETHER_TYPE);
    gptp_capable.ptp_header.major_sdoid_message_type        = ((SDOID_GPTP & 0xFF00) >> 4) + MESSAGE_ID_SIGNALING;
    gptp_capable.ptp_header.minor_version_ptp_version_ptp   = (MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    gptp_capable.ptp_header.message_length                  = HTONS(MESSAGE_LEN_GPTP_CAPABLE);
    read_domain_number(instance, &gptp_capable.ptp_header.domain_number);
    gptp_capable.ptp_header.minor_sdoid = (SDOID_GPTP & 0x00FF);
    gptp_capable.ptp_header.flags = HTONS(NO_FLAGS);
    gptp_capable.ptp_header.correction_field = 0;
    gptp_capable.ptp_header.message_type_specific = 0;
    get_clock_identity(instance, &gptp_capable.ptp_header.source_port_identity.clock_identity);
    gptp_capable.ptp_header.source_port_identity.port_number = HTONS(port_number + 1);
    gptp_capable.ptp_header.sequence_id = HTONS(s_gptp_capable_sequence_id[instance][port_number]);
    gptp_capable.ptp_header.control_field = CONTROL_FIELD;
    gptp_capable.ptp_header.log_message_interval = 0x7F;

    for (uint8_t clock_id_cnt = 0; clock_id_cnt < 8; clock_id_cnt++)
    {
        gptp_capable.gptp_capable.target_port_identity.clock_identity.element[clock_id_cnt] = 0xFF;
    }

    gptp_capable.gptp_capable.target_port_identity.port_number = HTONS(0xFFFF);

    gptp_capable.gptp_capable.gptp_cpable_tlv.tlv_type = HTONS(TLV_TYPE_GPTP_CAPABLE);
    gptp_capable.gptp_capable.gptp_cpable_tlv.length_field = HTONS(GPTP_CAPABLE_TLV_LEN);
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_id[0] = 0x00;
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_id[1] = 0x80;
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_id[2] = 0xC2;
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_sub_type[0] = 0x00;
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_sub_type[1] = 0x00;
    gptp_capable.gptp_capable.gptp_cpable_tlv.organization_sub_type[2] = 0x04;
    gptp_capable.gptp_capable.gptp_cpable_tlv.log_gptp_capable_message_interval = g_domains[instance].per_port[port_number].\
        current_log_gptp_capable_message_interval;

    if ((LINK_DOWN != link_state_check[port_number]) && (g_domains[instance].per_port[port_number].ptp_port_enabled))
    {
        send_frame(port_number, ETH_HEADER_LEN + MESSAGE_LEN_GPTP_CAPABLE, (uint8_t*)&gptp_capable, NULL, false);
    }

    if (s_gptp_capable_sequence_id[instance][port_number] < MAX_SEQUENCE_ID)
    {
        s_gptp_capable_sequence_id[instance][port_number]++;
    }
    else
    {
        s_gptp_capable_sequence_id[instance][port_number] = 0;
    }

    if (g_domains[instance].per_port[port_number].gptp_capable_message_slowdown)
    {
        read_gptp_capable_receipt_timeout(instance,port_number,&gptp_capable_receipt_timeout);
        if(g_domains[instance].per_port[port_number].number_gptp_capable_message_transmissions>=gptp_capable_receipt_timeout)
        {
            read_current_log_gptp_capable_message_interval(instance,port_number,&current_log_gptp_capable_message_interval);
            change_gptp_capable_tx_timer(instance,port_number,current_log_gptp_capable_message_interval);
            g_domains[instance].per_port[port_number].number_gptp_capable_message_transmissions = 0;
            g_domains[instance].per_port[port_number].gptp_capable_message_slowdown = false;
        }
        else
        {
            g_domains[instance].per_port[port_number].number_gptp_capable_message_transmissions++;
        }
    }
    else
    {
        g_domains[instance].per_port[port_number].number_gptp_capable_message_transmissions = 0;
    }


    return;
}
/**********************************************************************************************************************
 * End of function generate_signaling_gptp_capable_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: calculate_cumulative_scaled_rate_offset
 * Description  : Calculate the cumulative scaled rate offset
 * Arguments    : instance                              - The number of the ptp intance
 *                current_cumulative_scaled_rate_offset - The current cumulative scaled rate offset
 * Return Value : scaled_rate_offset                    - The new calculated cumulative scaled rate offset
 *********************************************************************************************************************/
static int32_t calculate_cumulative_scaled_rate_offset(uint8_t instance, int32_t current_cumulative_scaled_rate_offset)
{
    uint16_t slave_port = 0;
    int32_t scaled_rate_offset = 0;
    static int32_t s_scaled_rate_offset_last = 0;
    float64_t rate_ratio = 0.0;

    slave_port = get_slave_port(instance);
    rate_ratio = current_cumulative_scaled_rate_offset * pow(2, -41) + 1.0;
    rate_ratio = rate_ratio * g_domains[instance].per_port[slave_port].global_port_parameters->neighbor_rate_ratio;
    g_domains[instance].gm_rate_ratio = rate_ratio;

    /*Cast to correct data type after calculation*/
    scaled_rate_offset = (int32_t)((rate_ratio - 1.0) * pow(2, 41));

    if (0 != scaled_rate_offset)
    {
        s_scaled_rate_offset_last = scaled_rate_offset;
    }
    else
    {
        scaled_rate_offset = s_scaled_rate_offset_last;
    }

    return scaled_rate_offset;
}
/**********************************************************************************************************************
 * End of function calculate_cumulative_scaled_rate_offset
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_tx_sync_timer
 * Description  : Start the transmission timer for egress sync frames
 * Arguments    : instance_number   - The ptp instance number (domain number)
 *                port_number       - The number of the egress port for which the timer should be started
 * Return Value : None
 *********************************************************************************************************************/
void start_tx_sync_timer(uint8_t instance_number, uint16_t port_number)
{
    if (NULL != s_sync_tx_timer[instance_number][port_number])
    {
        if(pdFALSE==xTimerIsTimerActive(s_sync_tx_timer[instance_number][port_number]))
        {
            if (xTimerStart(s_sync_tx_timer[instance_number][port_number], 0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start sync tx timer for instance %u, port %u", instance_number, port_number);
            }
            else
            {
                // USR_LOG_INFO("START sync tx timer for instance %u, port %u", instance_number, port_number);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function start_tx_sync_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: change_tx_sync_timer_interval
 * Description  : Change the tx sync timer interval
 * Arguments    : instance_number       - The ptp instance number (domain number)
 *                port_number           - The egress port number
 *                new_log_send_interval - The new log send interval
 * Return Value : error code            - 0, change successful
 *                                        1, failed to change interval
 *********************************************************************************************************************/
uint8_t change_tx_sync_timer_interval(uint8_t instance_number, uint16_t port_number, int8_t new_log_send_interval)
{
    uint8_t     err                 = 0;

    err = change_rtos_timer_log_interval(s_sync_tx_timer[instance_number][port_number],new_log_send_interval);

    if (0==err)
    {
        // USR_LOG_INFO("CHANGED tx sync timer interval for instance %u port %u", instance_number, port_number);
    }
    else
    {
        USR_LOG_ERROR("FAILED to change tx sync timer interval for instance %u port %u", instance_number, \
                        port_number);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function change_tx_sync_timer_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_tx_sync_timer
 * Description  : Stop the transmission timer for egress sync frames
 * Arguments    : instance_number   - The ptp instance number (domain number)
 *                port_number       - The number of the egress port for which the timer should be stoped
 * Return Value : None
 *********************************************************************************************************************/
void stop_tx_sync_timer(uint8_t instance_number, uint16_t port_number)
{
    if (NULL != s_sync_tx_timer[instance_number][port_number])
    {
        if (xTimerStop(s_sync_tx_timer[instance_number][port_number], 0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to stop sync tx timer for instance %u, port %u", instance_number, port_number);
        }
        else
        {
            // USR_LOG_INFO("STOP sync tx timer for instance %u, port %u", instance_number, port_number);
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function stop_tx_sync_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: change_sync_timeout_timer_interval
 * Description  : Change the timeout interval for sync timeouts
 * Arguments    : instance              - The number of the instance (domain number)
 *                port_number           - The port number
 * Return Value : None
 *********************************************************************************************************************/
void change_sync_timeout_timer_interval(const uint8_t instance, const uint16_t port_number)
{
    uint8_t sync_timeout_factor = 0;
    uint32_t new_timeout_interval = 0;

    read_sync_receipt_timeout(instance, port_number, &sync_timeout_factor);
    new_timeout_interval = (uint32_t)(sync_timeout_factor * pow(2, g_domains[instance].parent_log_sync_interval) * 1000);

    if (change_rtos_timer_interval(s_sync_timeout_timer[instance],new_timeout_interval)!=0)
    {
        USR_LOG_INFO("Failed to change sync_timeout time interval for instance %u", instance);
    }
    else
    {
        g_domains[instance].per_port[port_number].sync_receipt_timeout_time_interval = new_timeout_interval * 1000000;
        USR_LOG_INFO("Changed sync_timeout time interval for instance %u", instance);
    }

    return;
}
/**********************************************************************************************************************
 * End of function change_sync_timeout_timer_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_sync_timeout_timer
 * Description  : Delete the current sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
void delete_sync_timeout_timer(const uint8_t instance)
{
    if (NULL != s_sync_timeout_timer[instance])
    {
        if (xTimerDelete(s_sync_timeout_timer[instance], 0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to delete sync timeout timer");
        }
        else
        {
            // USR_LOG_INFO("Delete sync timeout timer for instance %u", instance);
            s_sync_timeout_timer[instance] = NULL;
            delete_follow_up_rx_timer(instance);
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function delete_sync_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_follow_up_rx_timer
 * Description  : Delete the current follow up timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
void delete_follow_up_rx_timer(const uint8_t instance)
{
    if (NULL != s_follow_up_rx_timer[instance])
    {
        if (xTimerDelete(s_follow_up_rx_timer[instance], 0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to delete follow up rx timer for instance %u", instance);
        }
        else
        {
            s_discard_follow_up[instance] = false;
            /*USR_LOG_INFO("Delete follow up rx timer for instance %u", instance);*/
            s_follow_up_rx_timer[instance] = NULL;
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function delete_follow_up_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_follow_up_rx_timer
 * Description  : Start the current follow up timeout timer
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static void start_follow_up_rx_timer(const uint8_t instance)
{
    if (NULL != s_follow_up_rx_timer[instance])
    {
        if (xTimerIsTimerActive(s_follow_up_rx_timer[instance]) == pdFALSE)
        {
            if (xTimerStart(s_follow_up_rx_timer[instance], 0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start follow up rx timer for instance %u", instance);
            }
            else
            {
                // USR_LOG_INFO("START follow up rx timer for instance %u", instance);
            }
        }
    }
    s_discard_follow_up[instance] = false;
    return;
}
/**********************************************************************************************************************
 * End of function start_follow_up_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_follow_up_rx_timer
 * Description  : Stop the current follow up timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
static void stop_follow_up_rx_timer(const uint8_t instance)
{
    if (NULL != s_follow_up_rx_timer[instance])
    {
        if (xTimerIsTimerActive(s_follow_up_rx_timer[instance]) != pdFALSE)
        {
            if (xTimerStop(s_follow_up_rx_timer[instance], 0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to stop follow up rx timer for instance %u", instance);
            }
            else
            {
                // USR_LOG_INFO("STOP follow up rx timer for instance %u", instance);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function stop_follow_up_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_gptp_capable_tx_timer
 * Description  : Start the gptp capable transmission timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for which the timer is to be started
 * Return Value : None
 *********************************************************************************************************************/
void start_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_gptp_capable_tx_timer[instance][port_number])
    {
        if (xTimerStart(s_gptp_capable_tx_timer[instance][port_number],0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to start gptp capable tx timer");
        }
        else
        {
            /* USR_LOG_INFO("START gptp capable tx timer on port %d\n", port_number); */
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function start_gptp_capable_tx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_gptp_capable_tx_timer
 * Description  : Stop the gptp capable transmission timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for which the timer is to be stopped
 * Return Value : None
 *********************************************************************************************************************/
void stop_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_gptp_capable_tx_timer[instance][port_number])
    {
        if (xTimerStop(s_gptp_capable_tx_timer[instance][port_number],0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to stop gptp capable tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            g_domains[instance].per_port[port_number].neighbor_gptp_capable = NOT_NEIGHBOR_GPTP_CAPABLE;
            /* USR_LOG_INFO("STOP gptp capable tx timer for instance %u, port %u\n", instance, port_number); */
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function stop_gptp_capable_tx_timer
 *********************************************************************************************************************/

static void delete_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_gptp_capable_tx_timer[instance][port_number])
    {
        if (xTimerDelete(s_gptp_capable_tx_timer[instance][port_number], 0) != pdPASS)
                {
                    USR_LOG_INFO("FAILED to delete gptp capable tx timer for instance %u, port %u", instance, \
                        port_number);
                }
                else
                {
                    s_gptp_capable_tx_timer[instance][port_number] = NULL;
                    /* USR_LOG_INFO("START follow up rx timer for instance %u, port %u", instance, port_number); */
                }
    }
}

/**********************************************************************************************************************
 * Function Name: change_gptp_capable_tx_timer
 * Description  : Change the gptp capable transmission timer interval
 * Arguments    : instance              - The number of the ptp instance
 *                port_number           - The port number for which the timer is to be changed
 *                new_log_send_interval - The new log send interval
 * Return Value : error code            - 0, if succcessful
 *                                        -1, if change failed
 *********************************************************************************************************************/
uint8_t change_gptp_capable_tx_timer(const uint8_t instance, const uint16_t port_number, \
    const int8_t new_log_send_interval)
{
    int8_t err = 0;
    err = change_rtos_timer_log_interval(s_gptp_capable_tx_timer[instance][port_number],new_log_send_interval);
    if (0==err)
    {
        // USR_LOG_INFO("CHANGED tx gptp capable timer interval for instance %u port %u", instance, port_number);
    }
    else
    {
        USR_LOG_ERROR("FAILED to change tx gptp capable timer interval for instance %u port %u", instance, \
                        port_number);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function change_gptp_capable_tx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: change_rx_signaling_gptp_capable_timer
 * Description  : Change the timer for the receiption of gptp capable messages
 * Arguments    : instance                  - The number of the ptp instance
 *                port_nmber                - The port number for which the timer is to be changed
 *                new_log_rx_timeout_time   - The new log rx timeout interval
 * Return Value : error code                - 0, if successful
 *                                            1, if change failed
 *********************************************************************************************************************/
static uint8_t change_rx_signaling_gptp_capable_timer(const uint8_t instance, const uint16_t port_number, \
    const int8_t new_log_rx_timeout_time)
{
    uint8_t     err = 0;
    uint8_t     timeout_factor = 0;
    uint32_t    new_timeout_interval = 0;

    read_gptp_capable_receipt_timeout(instance, port_number, &timeout_factor);

    new_timeout_interval = (uint32_t)(timeout_factor * (pow(2, (double)new_log_rx_timeout_time) * 1000));

    if (NULL != s_gptp_capable_rx_timeout_timer[instance][port_number])
    {
        if (xTimerChangePeriod(s_gptp_capable_rx_timeout_timer[instance][port_number], \
            new_timeout_interval / portTICK_PERIOD_MS, 100) != pdPASS)
        {
            USR_LOG_INFO("Failed to change gptp_capable rx timeout timer for instance %u, port %u", instance, \
                port_number);
            err = 1;
        }
        else
        {
            USR_LOG_INFO("Change gptp capable rx timer for instance %u, port %u", instance, port_number);
            err = 0;
        }
    }
    return err;
}
/**********************************************************************************************************************
 * End of function change_rx_signaling_gptp_capable_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: reset_sync_stack
 * Description  : reset the synchronization stack due to change between bmca and external port configuration or
 *                vice versa
 * Arguments    : status    -   0 means reset from external port configuration to bmca
 *                              1 means reset from bmca to external port configuration
 * Return Value : None
 *********************************************************************************************************************/
void reset_sync_stack(uint8_t instance, bool status, uint8_t domain_number)
{
    USR_LOG_INFO("reset sync stack");
    uint8_t port_count = 0;
    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        //USR_LOG_INFO("g");
        delete_gptp_capable_rx_timeout_timer(instance, port_count);
        delete_gptp_capable_tx_timer(instance, port_count);
        delete_pdelay_req_tx_timer(port_count);
        delete_pdelay_resp_rx_timer(port_count);
        delete_pdelay_resp_fu_rx_timer(port_count);
        g_domains[instance].selected_state[port_count] = disabled_port;
        g_domains[instance].per_port[port_count].as_capable = NOT_AS_CAPABLE;
        g_domains[instance].per_port[port_count].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
    }

    if (SYNC_SLAVE == g_sync_state[instance])
    {
        delete_sync_timeout_timer(instance);
        for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
        {
            delete_announce_rx_timeout_timer(instance, port_count);
        }
    }
    if (SYNC_MASTER == g_sync_state[instance])
    {
        for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
        {
            stop_tx_sync_timer(instance, port_count);
            stop_tx_announce_timer(instance, port_count);
        }
    }

    g_sync_state[instance] = SYNC_INIT;
    g_ptp_clock_timer[instance].in_operation = false;

    map_instance_to_hardware_clock_timer();

    initialize_domain_structures(instance);
    initialize_master_selection(instance);
    initialize_data_sets(instance);

    refresh_external_port_configuration_change(instance, status);
    refresh_domain_number(instance, domain_number);

    initialize_tx_signaling_gptp_capable_timer(instance);
    initialize_pdelay_req_tx_timers();
    initialize_pdelay_response_rx_timer();
    initialize_pdelay_response_fu_rx_timer();
    initialize_ptp_clock_timers();

    for(port_count = 0;port_count < NUMBER_OF_ETHERNET_PORTS;port_count++)
    {
        if (LINK_DOWN != link_state_check[port_count])
        {
            start_gptp_capable_tx_timer(instance, port_count);
            start_pdelay_req_tx_timer(port_count);
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function reset_sync_stack
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_slave_port
 * Description  : Get the slave port number
 * Arguments    : instance      -   Number of the ptp instance
 * Return Value : port_number   -   The number of the port which acts as slave port
 *********************************************************************************************************************/
uint16_t get_slave_port(uint8_t instance)
{
    uint16_t port_number = 0;

    for (uint8_t port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        if (g_domains[instance].selected_state[port_count] == slave_port)
        {
            port_number = port_count;
            break;
        }
    }
    return port_number;
}
/**********************************************************************************************************************
 * End of function get_slave_port
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: reset_sync_timeout_timer
 * Description  : Reset the sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 *              : rcv_log_msg_interval - The received log sync interval
 * Return Value : None
 *********************************************************************************************************************/
void reset_sync_timeout_timer(const uint8_t instance,const int8_t rcv_log_msg_interval)
{
    static int8_t last_rcv_log_msg_interval = -30;
    uint8_t timeout_factor = 0;
    TickType_t sync_timeout_interval = 0;
    if ((instance == WORKING_CLOCK_INSTANCE) && (true == g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation))
    {
        g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation = false;
        g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation = true;
        map_instance_to_hardware_clock_timer();
    }
    if (NULL != s_sync_timeout_timer[instance])
    {
        if (rcv_log_msg_interval==last_rcv_log_msg_interval)
        {
            if (xTimerReset(s_sync_timeout_timer[instance], 0) != pdPASS)
            {
                USR_LOG_ERROR("Failed to reset sync timeout timer for instance %u", instance);
            //USR_LOG_INFO("---");
            }
            else
            {
                // USR_LOG_INFO("Reset sync timeout timer for instance %u", instance);
                //USR_LOG_INFO("---");
            }
        }
        else
        {
            if (xTimerStop(s_sync_timeout_timer[instance], 10) != pdPASS)
            {
                USR_LOG_ERROR("Failed to reset sync timeout timer for instance %u", instance);
            }
            else
            {
                read_sync_receipt_timeout(instance,get_slave_port(instance),&timeout_factor);
                sync_timeout_interval = (TickType_t) ((pow(2,rcv_log_msg_interval)*1000*timeout_factor)/portTICK_PERIOD_MS);
                if(pdPASS!=xTimerChangePeriod(s_sync_timeout_timer[instance],sync_timeout_interval,10))
                {
                    USR_LOG_ERROR("Failed to change sync timeout timer interval for instance %u", instance);
                }
            }
        }
    last_rcv_log_msg_interval = rcv_log_msg_interval;
    }
    return;
}
/**********************************************************************************************************************
 * End of function reset_sync_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_sync_timeout_timer
 * Description  : Reset the sync timeout timer
 * Arguments    : instance  - The number of the instance (domain number)
 * Return Value : None
 *********************************************************************************************************************/
void start_sync_timeout_timer(const uint8_t instance)
{
    // if ((instance == WORKING_CLOCK_INSTANCE) && (true == g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation))
    // {
    //     g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation = false;
    //     g_ptp_clock_timer[WORKING_CLOCK_REDUNDANT_INSTANCE].in_operation = true;
    // }
    if (NULL != s_sync_timeout_timer[instance])
    {
        if (xTimerStart(s_sync_timeout_timer[instance], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to start sync timeout timer for instance %u", instance);
        }
        else
        {
            // USR_LOG_INFO("Start sync timeout timer for instance %u", instance);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function start_sync_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: port_as_capable
 * Description  : Returns if a port is as capable or not
 * Arguments    : instance              - The number of the ptp instance
 * Return Value : port_is_as_capable    - 1, if a port is as capable
 *                                        0, if no port is as capable
 *********************************************************************************************************************/
uint8_t port_as_capable(uint8_t instance)
{
    uint8_t port_is_as_capable = 0;

    for (uint8_t port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        if (IS_AS_CAPABLE == g_domains[instance].per_port[port_count].as_capable)
        {
            port_is_as_capable = 1;
            break;
        }
    }
    return port_is_as_capable;
}
/**********************************************************************************************************************
 * End of function port_as_capable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: reset_gptp_capable_rx_timeout_timer
 * Description  : Reset the gptp capable rx timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for the timer that should be resettet
 * Return Value : None
 *********************************************************************************************************************/
static void reset_gptp_capable_rx_timeout_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_gptp_capable_rx_timeout_timer[instance][port_number])
    {
        if (xTimerReset(s_gptp_capable_rx_timeout_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to re-start rx gptp capable timeout timer for instance %u, port %u", instance, \
                port_number);
        }
        else
        {
           /*  USR_LOG_INFO("Re-start rx gptp capable timeout timer for instance %u, port %u", instance, port_number); */
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function reset_gptp_capable_rx_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_gptp_capable_rx_timeout_timer
 * Description  : Delete the gptp capable rx timeout timer
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for the timer that should be deleted
 * Return Value : None
 *********************************************************************************************************************/
void delete_gptp_capable_rx_timeout_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_gptp_capable_rx_timeout_timer[instance][port_number])
    {
        if (xTimerDelete(s_gptp_capable_rx_timeout_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to delete rx gptp capable timeout timer for instance %u, port %u", instance, \
                port_number);
        }
        else
        {
            USR_LOG_INFO("Delete rx gptp capable timeout timer for instance %u, port %u", instance, port_number);
            s_gptp_capable_rx_timeout_timer[instance][port_number] = NULL;
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function delete_gptp_capable_rx_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: process_message_interval_sync
 * Description  : Process the value for the sync interval within a signaling message with message interval tlv
 * Arguments    : instance              - The number of the ptp instance
 *                port_number           - The port number
 *                rcv_log_sync_interval - The operation of new sync interval that should be used
 * Return Value : None
 *********************************************************************************************************************/
static void  process_message_interval_sync(uint8_t instance, uint16_t port_number, int8_t rcv_log_sync_interval)
{
    int8_t initial_log_sync_interval    = 0;
    int8_t old_log_sync_interval        = 0;
    read_current_log_sync_interval(instance,port_number,&old_log_sync_interval);
    if ((SYNC_MASTER == g_sync_state[instance])&&(master_port==g_domains[instance].selected_state[port_number]))
    {
        switch (rcv_log_sync_interval)
        {
            case STOP_SENDING:
            {
                stop_tx_sync_timer(instance, port_number);
                break;
            }
            case NO_CHANGE:
            {
                break;
            }
            case SET_CURRENT_TO_INITAL:
            {
                read_initial_log_sync_interval(instance,port_number, &initial_log_sync_interval);
                update_current_log_sync_interval(instance, port_number, initial_log_sync_interval);
                g_domains[instance].per_port[port_number].current_log_sync_interval = initial_log_sync_interval;

                break;
            }
            default:
            {
                if ((rcv_log_sync_interval > -25) && (rcv_log_sync_interval < 25))
                {
                    update_current_log_sync_interval(instance, port_number, rcv_log_sync_interval);
                    g_domains[instance].per_port[port_number].current_log_sync_interval = rcv_log_sync_interval;

                }
                break;
            }
        }
        if (old_log_sync_interval<g_domains[instance].per_port[port_number].current_log_sync_interval)
        {
            g_domains[instance].per_port[port_number].sync_slowdown = true;
        }
        else if (false == g_domains[instance].per_port[port_number].sync_slowdown)
        {
            change_tx_sync_timer_interval(instance,port_number,g_domains[instance].per_port[port_number].current_log_sync_interval);
        }

    }
    return;
}
/**********************************************************************************************************************
 * End of function process_message_interval_sync
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: process_message_interval_sync
 * Description  : Process the value for the sync interval within a signaling message with message interval tlv
 * Arguments    : instance              - The number of the ptp instance
 *                port_number           - The port number
 *                delay_mechanism       - The new delay_mechanism
 * Return Value : None
 *********************************************************************************************************************/
static void update_delay_mechanism_and_check_cmlds(uint8_t instance, uint16_t port_number, e_delay_mechanism_t delay_mechanism)
{
    uint8_t return_value = 0;
    e_delay_mechanism_t instance_delay_mechanism = p2p;
    uint8_t domain_number = 0;
    bool instance_enabled = false;
    bool not_all_cmlds = false;
    uint8_t instance_count = 0;

    return_value = update_delay_mechanism(instance,port_number,delay_mechanism);
    if (err_successful == return_value) // if the value was not already set
    {
        for(instance_count = 0; instance_count<NUMBER_OF_INSTANCES;instance_count++)
        {
            read_delay_mechanism(instance_count,port_number,&instance_delay_mechanism);

            if(p2p==instance_delay_mechanism)
            {
                read_domain_number(instance_count,&domain_number);
                read_instance_enable(instance_count,&instance_enabled);
                if ((0 == domain_number)&&(instance_enabled))
                {
                    update_cmlds_link_port_enable(port_number,false);
                    not_all_cmlds = true;
                }
            }
        }
        if (!not_all_cmlds)
        {
            update_cmlds_link_port_enable(port_number,true);
        }
    }

}
/**********************************************************************************************************************
 * End of function process_message_interval_sync
 *********************************************************************************************************************/



/**********************************************************************************************************************
 * Function Name: disable_ptp_instance
 * Description  : Disable the ptp instance
 * Arguments    : instance  -   The instance that should be disabled
 * Return Value : None
 *********************************************************************************************************************/
void disable_ptp_instance(uint8_t instance)
{
    uint8_t instance_count = 0;
    uint16_t port_count = 0;
    bool all_instances_disabled = false;
    bool instance_enabled = false;
    bool cmlds_link_port_enabled = false;
    USR_LOG_INFO("Disable instance %u",instance);
    g_domains[instance].instance_enable = false;
    delete_sync_timeout_timer(instance);
    for (instance_count = 0;instance_count<NUMBER_OF_INSTANCES;instance_count++)
    {
        read_instance_enable(instance_count,&instance_enabled);
        if(instance_enabled)
        {
            all_instances_disabled = false;
            break;
        }
        else
        {
            all_instances_disabled = true;
        }
    }

    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        delete_gptp_capable_rx_timeout_timer(instance, port_count);
        delete_gptp_capable_tx_timer(instance, port_count);
        delete_tx_announce_timer(instance, port_count);
        delete_announce_rx_timeout_timer(instance, port_count);
        g_domains[instance].per_port[port_count].as_capable = NOT_AS_CAPABLE;
        read_cmlds_link_port_enable(port_count,&cmlds_link_port_enabled);
        if((!cmlds_link_port_enabled)&&(0==instance))
        {
            USR_LOG_INFO("reset as capable across domains");
            g_domains[instance].per_port[port_count].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
        }
        g_domains[instance].per_port[port_count].neighbor_gptp_capable = NOT_NEIGHBOR_GPTP_CAPABLE;

        g_master_selection[instance].port_specific[port_count].info_is = disabled;
        g_master_selection[instance].selected[port_count] = false;
        g_master_selection[instance].reselect[port_count] = true;
        port_state_selection(instance);
        if(all_instances_disabled)
        {
            USR_LOG_INFO("inhibit pdelay");
            g_domains[instance].per_port[port_count].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
            stop_pdelay_req_tx_timer(port_count);

        }
    }

    g_ptp_clock_timer[instance].in_operation = false;

    return;
}
/**********************************************************************************************************************
 * End of function disable_ptp_instance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: enable_ptp_instance
 * Description  : Enable the ptp instance
 * Arguments    : instance  -   The instance that should be enabled
 * Return Value : None
 *********************************************************************************************************************/
void enable_ptp_instance(uint8_t instance)
{
    uint8_t instance_count = 0;
    uint16_t port_count = 0;
    bool all_instances_disabled = true;
    bool instance_enabled = false;
    initialize_tx_signaling_gptp_capable_timer(instance);
    initialize_announce_tx_timers(instance);
    initialize_announce_rx_timeout_timer(instance);
    initialize_sync_tx_timers(instance);
    g_domains[instance].instance_enable = true;
    for (instance_count = 0;instance_count<NUMBER_OF_INSTANCES;instance_count++)
    {
        if(instance_count != instance) // check if another instance is enabled
        {
            read_instance_enable(instance_count,&instance_enabled);
            if(instance_enabled)
            {
                all_instances_disabled = false;
                break;
            }
            else
            {
                all_instances_disabled = true;
            }
        }
    }
    for (port_count = 0;port_count<NUMBER_OF_ETHERNET_PORTS;port_count++)
    {
        if(LINK_DOWN != link_state_check[port_count])
        {
            start_gptp_capable_tx_timer(instance,port_count);
            if(all_instances_disabled)
            {
                start_pdelay_req_tx_timer(port_count);
            }
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function enable_ptp_instance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: find_instance
 * Description  : Find the instance that has a specific domain number
 * Arguments    : domain_number     - The domain number for instance matching
 *                *instance         - Buffer for the returning instance-number
 * Return Value : err_successful            -   Value is read
 *                err_no_instance_match     -   No instance found that matches the given domain number
 *********************************************************************************************************************/
uint8_t find_instance (uint8_t domain_number, uint8_t *instance)
{
    uint8_t err = err_no_instance_match;
    uint8_t instance_cnt = 0;
    uint8_t domain_number_tmp = 0;

    //USR_LOG_INFO("find instance for domain %i", domain_number);

    for (instance_cnt = 0; instance_cnt <= NUMBER_OF_INSTANCES; instance_cnt++)
    {
        //USR_LOG_INFO("iterating %i", instance_cnt);
        read_domain_number(instance_cnt, &domain_number_tmp);
        if (domain_number == domain_number_tmp)
        {
            //USR_LOG_INFO("instance %i has domain number %i", instance_cnt, domain_number);
            *instance = instance_cnt;
            err = err_successful;

            break;
        }
    }
    //USR_LOG_INFO("return value %i", err);
    return err;
}
/**********************************************************************************************************************
 * End of function enable_ptp_instance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: map_instance_to_hardware_clock_timer
 * Description  : Map the highest priority actice instance to the hardware timer (priority from domain 0 (highest)
 * to domain 3 (lowest))
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void map_instance_to_hardware_clock_timer ()
{
    uint8_t instance    = 0;
    bool instance_match = false;

    for (instance = 0; instance < NUMBER_OF_INSTANCES; instance++)
    {
        if ((true == g_domains[instance].instance_enable) && (true == g_ptp_clock_timer[instance].in_operation))
        {
            instance_match = true;

            if (instance == instance_using_hardware_clock)
            {
                break;
            }
            else
            {
                instance_using_hardware_clock = instance;
                break;
            }
        }
    }

    if (instance_match == false)
    {
        instance_using_hardware_clock = GLOBAL_TIME_INSTANCE;
    }

    return;
}
/**********************************************************************************************************************
 * End of function map_instance_to_hardware_clock_timer
 *********************************************************************************************************************/
