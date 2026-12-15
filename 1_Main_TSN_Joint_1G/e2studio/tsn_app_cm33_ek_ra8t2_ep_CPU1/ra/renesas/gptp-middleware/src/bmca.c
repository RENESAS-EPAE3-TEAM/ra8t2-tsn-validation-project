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
 * File Name    : bmca.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <string.h>
#include "bmca.h"
#include "sync_8021_as.h"
#include "hw_adapt.h"
#include "data_sets.h"
#include "utils.h"
#include "ptp_clock_timer.h"

#include "rm_gptp_sys_port_internal.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define DEFAULT_ANNOUNCE_RECEIPT_TIMEOUT_TIME (3000000000) /*three seconds*/

#define NO_MASTER       (0)
#define ROOT_VALUE      (1)
#define RECEIVED_VALUE  (2)
#define EQUAL_VALUES    (0)
#define CURRENT_MASTER  (0)

#define COMPARE_TO_GM_PRIORITY      (false)
#define COMPARE_TO_SYSTEM_PRIORITY  (true)

#define SYSTEM_IDENTITY_LEN (14)

#define STEPS_REMOVED_MAX (255)

#define EXTERNAL_PORT_CONFIGURATION_ENABLED     (true)
#define EXTERNAL_PORT_CONFIGURATION_DISABLED    (false)
/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern st_domain_information_t  g_domains[NUMBER_OF_DOMAINS];
extern st_ptp_clock_timer_t     g_ptp_clock_timer[NUMBER_OF_INSTANCES];
extern uint8_t                  link_state_check[NUMBER_OF_ETHERNET_PORTS];
extern QueueHandle_t            cyclic_message_generation_queue;

/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
st_master_selection_information_t   g_master_selection[NUMBER_OF_INSTANCES];
uint8_t                             g_sync_state[NUMBER_OF_DOMAINS] = {SYNC_INIT};

static uint8_t MULTICASTMAC[6] = {0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E};

static TimerHandle_t    s_announce_tx_timer[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS] = {NULL};
static TimerHandle_t    s_announce_rx_timeout_timer[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS] = {NULL};
static uint16_t         s_announce_sequence_id[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS] = {0};

static void announce_timeout_expired (TimerHandle_t timer_handle);
static void trigger_announce_generation(TimerHandle_t timer_handle);
static void create_message_priority_vector (st_announce_frame_t *p_announce_frame,
                                           uint16_t rcv_port, st_priority_vector_t *message_priority_vector);
static void update_announce_message (uint8_t instance, st_announce_frame_t *p_announce);
static void update_path_trace_tlv (uint8_t instance, st_path_trace_tlv_t *p_path_trace_tlv);
static void start_announce_rx_timeout_timer (const uint8_t instance, const uint16_t port_number);
static e_rcv_info_t rcv_info(uint8_t instance, uint16_t port_number, st_priority_vector_t *p_message_priority);
static void compare_and_set_gm_priority(st_priority_vector_t *p_comparison_result, st_priority_vector_t *p_compare_to);
static void compute_master_priority_vector(uint8_t instance, uint16_t port_number, st_priority_vector_t *p_gm_priority_vector, st_priority_vector_t *p_master_priority_vector);
//static void restart_announce_rx_timeout_timer (uint16_t port_number);
static int8_t change_announce_rx_timeout_timer(const uint8_t instance,const uint16_t port_number,const int8_t log_rx_msg_interval);
static uint8_t check_announce_is_valid (uint8_t instance, st_clock_identity_t *clock_identity, uint8_t steps_removed,
                                       st_path_trace_tlv_t *path_trace_tlv);

static void update_parent_ds_master_change(st_priority_vector_t *p_message_priority_vector, uint8_t instance);
/**********************************************************************************************************************
 * Function Name: initialize_announce_tx_timers
 * Description  : Initialize the transmission timers for announce messages for each port
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_announce_tx_timers(uint8_t instance)
{
    uint8_t     port_number     = 0;
    uint32_t    send_interval   = 0;
    uint16_t    timer_id        = 0;

    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        /*cast is needed because of function declaration*/
        send_interval = (uint32_t)(pow(2, (double)g_master_selection[instance].port_specific[port_number].\
                            initial_log_announce_interval) * 1000);
        build_timer_id(instance,port_number,&timer_id);
        s_announce_tx_timer[instance][port_number] = (TimerHandle_t)xTimerCreate("announceTxTimer",
                                                        (send_interval / portTICK_PERIOD_MS),
                                                        pdTRUE,
                                                        (void *)timer_id,
                                                        trigger_announce_generation);

        if (NULL == s_announce_tx_timer[instance][port_number])
        {
            USR_LOG_INFO("Failed to create announce tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            g_master_selection[instance].port_specific[port_number].current_log_announce_interval =
                g_master_selection[instance].port_specific[port_number].initial_log_announce_interval;
            update_current_log_announce_interval(instance, port_number,
                                                g_master_selection[instance].port_specific[port_number].\
                                                current_log_announce_interval);
        }
    }
}
/**********************************************************************************************************************
 * End of function initialize_announce_tx_timers
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_announce_rx_timeout_timer
 * Description  : Initialize the rx timeoput timers that detects announce timeouts
 * Arguments    : instance - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_announce_rx_timeout_timer(uint8_t instance)
{
    uint8_t     port_number             = 0;
    uint8_t     announce_timeout_factor = 0;
    uint32_t    watchdog_timer_value    = 0;
    uint16_t    timer_id                = 0;

    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        read_announce_receipt_timeout(instance, port_number, &announce_timeout_factor);
        /*Casts are okay*/
        watchdog_timer_value = (uint32_t)(announce_timeout_factor * (pow(2, (double)g_master_selection[instance].\
                            port_specific[port_number].current_log_announce_interval) * 1000));
        /*cast is needed because of function declaration*/
        build_timer_id(instance,port_number,&timer_id);
        s_announce_rx_timeout_timer[instance][port_number] = (TimerHandle_t) xTimerCreate("announceRxTimer",
                                                                watchdog_timer_value,
                                                                pdFALSE,
                                                                (void *)timer_id,
                                                                announce_timeout_expired);
        if (NULL == s_announce_rx_timeout_timer[instance][port_number])
        {
            USR_LOG_INFO("Failed to create announce rx timeout timer for instance %u, port %u", \
                instance, port_number);
        }
        else
        {
            // USR_LOG_INFO("create announce rx timeout timer for instance %u, port %u", instance, port_number);
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_announce_rx_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: announce_timeout_expired
 * Description  : Callback that is executed if an rx announce timeout occure
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static void announce_timeout_expired(TimerHandle_t timer_handle)
{
    uint8_t     instance        = 0;
    uint16_t    timer_id        = 0;
    uint16_t    port_number     = 0;

    timer_id = (uint16_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &instance, &port_number);
    USR_LOG_INFO("Instance %u, Port %u: announce rx expired",instance,port_number);

    if ((g_master_selection[instance].port_specific[port_number].info_is == received)&&(g_master_selection[instance].port_specific[port_number].updt_info == false)&&\
        IS_AS_CAPABLE==g_domains[instance].per_port[port_number].as_capable)
    {
        announce_information_aged(instance,port_number);
    }
    update_announce_receipt_timeout_count(instance, port_number);
    map_instance_to_hardware_clock_timer();

    return;
}
/**********************************************************************************************************************
 * End of function announce_timeout_expired
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_master_selection
 * Description  : Initialize the master selection that stores the information needed for the best master selection
 *                process
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_master_selection(uint8_t instance)
{
    uint16_t port_count     = 0;
    memset(&g_master_selection[instance], 0, sizeof(st_master_selection_information_t));
    read_priority1(instance, &g_master_selection[instance].system_priority.system_identity.priority1);
    read_clock_class(instance, &g_master_selection[instance].system_priority.system_identity.\
        clock_quality.clock_class);
    read_clock_accuracy(instance, &g_master_selection[instance].system_priority.system_identity.\
        clock_quality.clock_accuracy);
    read_offset_scaled_log_variance(instance, &g_master_selection[instance].system_priority.\
        system_identity.clock_quality.offset_scaled_log_variance);
    read_priority2(instance, &g_master_selection[instance].system_priority.system_identity.priority2);
    get_clock_identity(instance, &g_master_selection[instance].\
        system_priority.system_identity.clock_identity);
    g_master_selection[instance].system_priority.receive_port = 0;
    g_master_selection[instance].external_port_configuration_enabled = false;

    for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        g_master_selection[instance].port_specific[port_count].announce_receipt_timeout_time_interval = \
            DEFAULT_ANNOUNCE_RECEIPT_TIMEOUT_TIME;

        read_initial_log_announce_interval(instance, port_count, \
            &g_master_selection[instance].port_specific[port_count].initial_log_announce_interval);
        read_current_log_announce_interval(instance, port_count, \
            &g_master_selection[instance].port_specific[port_count].current_log_announce_interval);
        g_master_selection[instance].port_specific[port_count].message_steps_removed = 0;
        g_master_selection[instance].port_specific[port_count].port_steps_removed = 0;
        g_master_selection[instance].reselect[port_count] = true;
        g_master_selection[instance].selected[port_count] = false;
        g_master_selection[instance].port_specific[port_count].info_is = disabled;
        g_master_selection[instance].port_specific[port_count].port_priority.receive_port = port_count;
        g_master_selection[instance].port_specific[port_count].port_priority.source_port_identity.port_number = port_count;
        g_master_selection[instance].port_specific[port_count].port_priority.steps_removed  = 0;
        g_master_selection[instance].port_specific[port_count].announce_slowdown = false;
        g_master_selection[instance].port_specific[port_count].number_announce_transmissions = 0;
        memcpy(&g_master_selection[instance].port_specific[port_count].port_priority.system_identity ,&g_master_selection[instance].system_priority, sizeof(st_clock_identity_t));
        memcpy(&g_master_selection[instance].port_specific[port_count].port_priority.source_port_identity.clock_identity ,&g_domains[instance].this_clock, sizeof(st_clock_identity_t));



    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_master_selection
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_announce_message
 * Description  : Handle an ingress announce frame
 * Arguments    : instance      - The associated instance
 *                port_number   - The number of the ingress ethernet port
 *                frame buffer  - Pointer to the frame buffer
 * Return Value : None
 *********************************************************************************************************************/
void handle_announce_message(uint8_t instance, uint16_t port_number, uint8_t *frame_buffer)
{
    /*Cast from frame buffer to frame structure*/
    st_announce_frame_t *   p_announce = (st_announce_frame_t *)frame_buffer;
    st_priority_vector_t    message_priority_vector = {0};

    int8_t          sync_send_interval          = 0;
    uint8_t         port_count                  = 0;
    uint8_t         rcv_version_ptp             = 0;
    uint8_t         valid_announce              = 0;
    uint16_t        rcv_sdoid                   = 0;
    e_rcv_info_t    received_info               = other_info;
    bool            discard_announce            = false;

    rcv_version_ptp = (p_announce->ptp_header.minor_version_ptp_version_ptp & 0x0F);
    rcv_sdoid = (p_announce->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid = rcv_sdoid + p_announce->ptp_header.minor_sdoid;

    if ((VERSION_PTPV2 == rcv_version_ptp) && (SDOID_GPTP == rcv_sdoid) && (IS_AS_CAPABLE == g_domains[instance].\
        per_port[port_number].as_capable))
    {
        update_rx_announce_count(instance, port_number);

        switch (g_master_selection[instance].external_port_configuration_enabled)
        {
        case EXTERNAL_PORT_CONFIGURATION_ENABLED:
        {
            if (slave_port == g_domains[instance].selected_state[port_number])
            {
                g_master_selection[instance].gm_priority.steps_removed = NTOHS(p_announce->announce_message.steps_removed);
                g_master_selection[instance].gm_priority.receive_port = port_number;
                memcpy(g_master_selection[instance].gm_priority.system_identity.clock_identity.element, \
                    p_announce->announce_message.grandmaster_identity.element, sizeof(st_clock_identity_t));
                g_master_selection[instance].gm_priority.system_identity.priority1 = \
                    p_announce->announce_message.grandmaster_priority1;
                g_master_selection[instance].gm_priority.system_identity.priority2 = \
                    p_announce->announce_message.grandmaster_priority2;
            }
            break;
        }
        case EXTERNAL_PORT_CONFIGURATION_DISABLED:
        {
            valid_announce = check_announce_is_valid(instance, &p_announce->ptp_header.source_port_identity.clock_identity,
                                                     p_announce->announce_message.steps_removed, \
                                                     &p_announce->announce_message.path_trace_tlv);
            if (valid_announce)
            {

                create_message_priority_vector(p_announce,port_number,&message_priority_vector);
                received_info = rcv_info(instance,port_number,&message_priority_vector);

                if (received_info != inferior_master_info)
                {
                    stop_announce_rx_timeout_timer(instance, port_number); // announce timeout timer is only stopped for repeated or superior info
                }
                if (received_info == superior_master_info)
                {
                    memcpy(&g_master_selection[instance].port_specific[port_number].port_priority,&message_priority_vector,sizeof(st_priority_vector_t));
                    g_master_selection[instance].port_specific[port_number].port_steps_removed = p_announce->announce_message.steps_removed;
                    delete_sync_timeout_timer(instance);
                    read_current_log_sync_interval(instance,port_number,&sync_send_interval);
                    initialize_sync_timeout_timer(instance, port_number,sync_send_interval);
                    start_sync_timeout_timer(instance);
                    change_announce_rx_timeout_timer(instance,port_number,p_announce->ptp_header.log_message_interval);
                    start_announce_rx_timeout_timer(instance, port_number);
                    g_master_selection[instance].port_specific[port_number].info_is = received;
                    g_master_selection[instance].selected[port_number] = false;
                    g_master_selection[instance].reselect[port_number] = true;
                    port_state_selection(instance);
                }
                else if (received_info == repeated_master_info)
                {
                    start_announce_rx_timeout_timer(instance, port_number);
                }
            }
            else
            {
                update_rx_ptp_packet_discard_count(instance, port_number);
                discard_announce = true;
            }
            break;
        }
        }
        if (discard_announce == false)
        {
            update_announce_message(instance, p_announce);
            for (port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
            {
                if (port_number != port_count)
                {
                    if ((LINK_DOWN != link_state_check[port_count]) && (IS_AS_CAPABLE == g_domains[instance].\
                        per_port[port_count].as_capable) && (g_domains[instance].selected_state[port_count] == master_port) &&\
                        (g_domains[instance].selected_state[port_number] == slave_port) && (g_domains[instance].\
                        per_port[port_count].ptp_port_enabled))
                    {
                        memcpy(&p_announce->ethernet_header.source_address, get_src_mac_address(), \
                               MAC_ADDRESS_LEN);
                        p_announce->ptp_header.source_port_identity.port_number = HTONS(port_count + 1);
                        /*Cast from frame sturcture to frame buffer*/
                        send_frame(port_count, (ETH_HEADER_LEN + HTONS(p_announce->ptp_header.message_length)), \
                                   (uint8_t *)p_announce, NULL, false);

                        update_tx_announce_count(instance, port_count);
                    }
                }
            }
        }
        discard_announce = false;
    }
    return;
}
/**********************************************************************************************************************
 * End of function handle_announce_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: trigger_announce_generation
 * Description  : Trigger the generation of an announce message
 * Arguments    : timer_handle   - The handle of the timer
 * Return Value : None
 *********************************************************************************************************************/
static void trigger_announce_generation(TimerHandle_t timer_handle)
{
    uint8_t     instance    = 0;
    uint16_t    timer_id    = 0;
    uint16_t    tx_port     = 0;
    st_message_trigger_t message_trigger;

    timer_id = (uint16_t)pvTimerGetTimerID(timer_handle);
    convert_timer_id(timer_id, &instance, &tx_port); //get instance and tx_port from timer_id
    message_trigger.instance = instance;
    message_trigger.port_number = tx_port;
    message_trigger.message_type = MESSAGE_ID_ANNOUNCE;
    xQueueSend(cyclic_message_generation_queue,&message_trigger,0);
    return;
}
/**********************************************************************************************************************
 * End of function trigger_announce_generation
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: generate_announce_message
 * Description  : Generate an egress announce message
 * Arguments    : instance   - The instance number
 *                tx_port    - The egress port number
 * Return Value : None
 *********************************************************************************************************************/
void generate_announce_message(uint8_t instance, uint16_t tx_port)
{
    st_announce_frame_t announce_frame = {0};
    uint8_t announce_receipt_timeout = 0;
    int8_t current_log_announce_interval = 0;
    memcpy(announce_frame.ethernet_header.destination_address, MULTICASTMAC, MAC_ADDRESS_LEN);
    memcpy(announce_frame.ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    announce_frame.ethernet_header.ether_type               = HTONS(PTP_ETHER_TYPE);
    announce_frame.ptp_header.major_sdoid_message_type      = ((SDOID_GPTP & 0xFF00) >> 4) + MESSAGE_ID_ANNOUNCE;
    announce_frame.ptp_header.minor_version_ptp_version_ptp =(MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    announce_frame.ptp_header.message_length                =HTONS(MESSAGE_LEN_ANNOUNCE);
    read_domain_number(instance, &announce_frame.ptp_header.domain_number);
    announce_frame.ptp_header.minor_sdoid   = (SDOID_GPTP & 0x00FF);
    announce_frame.ptp_header.flags         = HTONS(PTP_TRACEABLE);
    announce_frame.ptp_header.correction_field = 0;
    announce_frame.ptp_header.message_type_specific = 0;
    get_clock_identity(instance,&announce_frame.ptp_header.source_port_identity.clock_identity);
    announce_frame.ptp_header.source_port_identity.port_number                          = HTONS(tx_port + 1);
    announce_frame.ptp_header.sequence_id                                               = \
        HTONS(s_announce_sequence_id[instance][tx_port]);
    announce_frame.ptp_header.control_field                                             = CONTROL_FIELD;
    announce_frame.ptp_header.log_message_interval                                      = g_master_selection[instance].\
        port_specific[tx_port].current_log_announce_interval;
    announce_frame.announce_message.current_utc_offset                                  = HTONS(37);
    announce_frame.announce_message.grandmaster_priority1                               = g_master_selection[instance].\
        system_priority.system_identity.priority1;
    announce_frame.announce_message.grandmaster_clock_quality.clock_class               = g_master_selection[instance].\
        system_priority.system_identity.clock_quality.clock_class;
    announce_frame.announce_message.grandmaster_clock_quality.clock_accuracy            = g_master_selection[instance].\
        system_priority.system_identity.clock_quality.clock_accuracy;
    announce_frame.announce_message.grandmaster_clock_quality.offset_scaled_log_variance = \
        HTONS(g_master_selection[instance].system_priority.system_identity.clock_quality.offset_scaled_log_variance);
    announce_frame.announce_message.grandmaster_priority2                                = \
        g_master_selection[instance].system_priority.system_identity.priority2;
    get_clock_identity(instance,&announce_frame.announce_message.grandmaster_identity);
    announce_frame.announce_message.steps_removed                                       = 0;
    announce_frame.announce_message.time_source                                         = internal_oscillator;
    announce_frame.announce_message.path_trace_tlv.tlv_type                             = \
        HTONS(TLV_TYPE_PATH_TRACE);
    announce_frame.announce_message.path_trace_tlv.length_field                         = HTONS(8);
    get_clock_identity(instance,&announce_frame.announce_message.path_trace_tlv.path_sequence[0].clock_identity);

    if ((LINK_DOWN != link_state_check[tx_port]) && (g_domains[instance].per_port[tx_port].ptp_port_enabled) && \
        (IS_AS_CAPABLE == g_domains[instance].per_port[tx_port].as_capable)) /*&& \
        (EXTERNAL_PORT_CONFIGURATION_DISABLED == g_master_selection[instance].external_port_configuration_enabled))*/
    {
        send_frame(tx_port, (ETH_HEADER_LEN + MESSAGE_LEN_ANNOUNCE), (uint8_t *)&announce_frame, NULL, \
            false);

        if (s_announce_sequence_id[instance][tx_port] < MAX_SEQUENCE_ID)
        {
            s_announce_sequence_id[instance][tx_port]++;
        }
        else
        {
            s_announce_sequence_id[instance][tx_port] = 0;
        }
    }

    if(g_master_selection[instance].port_specific[tx_port].announce_slowdown)
    {
        read_announce_receipt_timeout(instance,tx_port,&announce_receipt_timeout);
        if(g_master_selection[instance].port_specific[tx_port].number_announce_transmissions>=announce_receipt_timeout)
        {
            g_master_selection[instance].port_specific[tx_port].announce_slowdown = false;
            read_current_log_announce_interval(instance,tx_port,&current_log_announce_interval);
            change_tx_announce_timer_interval(instance,tx_port,current_log_announce_interval);
            g_master_selection[instance].port_specific[tx_port].number_announce_transmissions = 0;
        }
        else
        {
            g_master_selection[instance].port_specific[tx_port].number_announce_transmissions++;
        }
    }
    else
    {
        g_master_selection[instance].port_specific[tx_port].number_announce_transmissions = 0;
    }
    return;
}
/**********************************************************************************************************************
 * End of function generate_announce_message
 *********************************************************************************************************************/


 /**********************************************************************************************************************
* Function Name:  port_state_selection
 * Description  : Select all port states of the instance
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void port_state_selection (uint8_t instance)
{
    uint16_t port_index = 0;
    int32_t memcmp_res = 0;
    uint8_t old_sync_state = 0;
    e_rcv_info_t passive_check = superior_master_info;
    bool check_for_disabled = false;
    bool check_for_slave_port = false;
    bool device_is_gm = false;
    st_priority_vector_t comparison_vector;
    st_message_trigger_t message_trigger;

    memcpy(&comparison_vector,&g_master_selection[instance].system_priority,sizeof(st_priority_vector_t));
    memcpy(&g_master_selection[instance].last_gm_priority,&g_master_selection[instance].gm_priority,sizeof(st_priority_vector_t));


    // Determine the best known master information
    for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
    {

        g_master_selection[instance].reselect[port_index] = false;
        if((memcmp(&g_master_selection[instance].port_specific[port_index].port_priority.source_port_identity.clock_identity,&g_domains[instance].this_clock,sizeof(st_clock_identity_t))!= 0 )&&
        (g_master_selection[instance].port_specific[port_index].info_is!=disabled)&&(g_master_selection[instance].port_specific[port_index].info_is!=aged))
        {
            compare_and_set_gm_priority(&comparison_vector,&g_master_selection[instance].port_specific[port_index].port_priority);
        }

    }
    memcpy(&g_master_selection[instance].gm_priority,&comparison_vector,sizeof(st_priority_vector_t));
    if (memcmp(&g_master_selection[instance].system_priority,&g_master_selection[instance].gm_priority,sizeof(st_priority_vector_t))==0)
    {
        device_is_gm = true;
        g_master_selection[instance].master_steps_removed = 0;
    }
    else
    {
        g_master_selection[instance].master_steps_removed = g_master_selection[instance].gm_priority.steps_removed;
    }

    // Computer master_priority vectors for all ports
    for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
    {
        compute_master_priority_vector(instance,port_index,&g_master_selection[instance].gm_priority,&g_master_selection[instance].port_specific[port_index].master_priority);
    }


    // update gm_present
    if(g_master_selection[instance].gm_priority.system_identity.priority1 == 255)
    {
        g_domains[instance].gm_present = false;
    }
    else
    {
        g_domains[instance].gm_present = true;
    }


    // Determine port states
    for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
    {
        switch (g_master_selection[instance].port_specific[port_index].info_is)
        {

            case disabled:
                g_domains[instance].selected_state[port_index] = disabled_port;
                break;

            case aged:

                g_domains[instance].selected_state[port_index] = master_port;
                g_master_selection[instance].port_specific[port_index].updt_info = true;

                break;

            case mine:
                g_domains[instance].selected_state[port_index] = master_port;
                memcmp_res = memcmp(&g_master_selection[instance].port_specific[port_index].master_priority,\
                &g_master_selection[instance].port_specific[port_index].port_priority,sizeof(st_priority_vector_t));

                if((g_master_selection[instance].master_steps_removed != g_master_selection[instance].port_specific[port_index].port_steps_removed )|| \
                    (memcmp_res!=0))
                    {
                        g_master_selection[instance].port_specific[port_index].updt_info = true;
                    }
                break;

            case received:


                passive_check = rcv_info(instance,port_index,&g_master_selection[instance].port_specific[port_index].master_priority);

                if ((port_index==g_master_selection[instance].gm_priority.receive_port)&&(device_is_gm == false))
                {
                    g_domains[instance].selected_state[port_index] = slave_port;
                    update_parent_ds_master_change(&g_master_selection[instance].port_specific[port_index].port_priority,instance);
                }
                else{
                    if (passive_check == superior_master_info) //master priority vector is better than port priority vector
                    {
                        g_domains[instance].selected_state[port_index] = master_port;
                        g_master_selection[instance].port_specific[port_index].updt_info = true;
                    }
                    else
                    {
                        g_domains[instance].selected_state[port_index] = passive_port;
                    }
                }
                break;

            default:
                break;
        }
        if (g_master_selection[instance].port_specific[port_index].updt_info == true)
        {
            announce_information_update(instance,port_index);
        }
    }

    // Determine the instance sync role
    old_sync_state = g_sync_state[instance];
    for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
    {
        if(g_domains[instance].selected_state[port_index] != disabled_port)
        {
            check_for_disabled = check_for_disabled || true;
        }
        if(g_domains[instance].selected_state[port_index]==slave_port)
        {
            check_for_slave_port = check_for_slave_port || true;
        }
    }
    if (check_for_disabled == false)
    {
        g_sync_state[instance] = SYNC_INIT;
    }
    else if (check_for_slave_port == true)
    {
        g_sync_state[instance] = SYNC_SLAVE;
    }
    else
    {
        g_sync_state[instance] = SYNC_MASTER;
    }

    // if the state of the instance has changed, start or stop timers for sync and announce message generation
    if (g_sync_state[instance] != old_sync_state)
    {
        if (g_sync_state[instance] == SYNC_INIT)
        {
            delete_sync_timeout_timer(instance);
            for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
            {
                stop_announce_rx_timeout_timer(instance, port_index);
                stop_tx_announce_timer(instance,port_index);
                stop_tx_sync_timer(instance,port_index);
            }
        }


        switch (g_sync_state[instance])
        {
        case SYNC_INIT:
            USR_LOG_INFO("Instance %u: New sync state: INIT",instance+1);
            break;

        case SYNC_MASTER:
            USR_LOG_INFO("Instance %u: New sync state GRAND MASTER",instance+1);
            break;

        case SYNC_SLAVE:
            USR_LOG_INFO("Instance %u: New sync state SLAVE",instance+1);
            break;

        default:
            break;
        }

    }

    for(port_index=0;port_index < NUMBER_OF_ETHERNET_PORTS;port_index++)
    {

        if ((g_sync_state[instance]==SYNC_MASTER)&&(g_domains[instance].gm_present == true)&&(g_domains[instance].selected_state[port_index]==master_port)\
            &&((g_master_selection[instance].selected[port_index] == false)||(g_sync_state[instance] != old_sync_state)))
        {
            // send sync and announce if the device is the GM and a port is in master state
            delete_sync_timeout_timer(instance);
            message_trigger.instance = instance;
            message_trigger.port_number = port_index;
            message_trigger.message_type = MESSAGE_ID_ANNOUNCE;
            xQueueSend(cyclic_message_generation_queue,&message_trigger,0);
            start_tx_announce_timer(instance,port_index);
            start_tx_sync_timer(instance, port_index);
            stop_announce_rx_timeout_timer(instance, port_index);

        }
        else if ((g_domains[instance].selected_state[port_index]!=master_port)||(g_sync_state[instance] != SYNC_MASTER))
        {
            stop_tx_announce_timer(instance,port_index);
            stop_tx_sync_timer(instance,port_index);
        }
        g_master_selection[instance].selected[port_index] = true;
    }


    // The path trace array is uptdated in handle announce



    return;
}
/**********************************************************************************************************************
 * End of function port_state_selection
 *********************************************************************************************************************/

 /**********************************************************************************************************************
* Function Name : compare_and_set_gm_priority
 * Description  : Compare priority vectors to determine the gm_priority vector
 * Arguments    : p_comparison_result - one of the vectors that are compared, the better vector is written to this address
 *              : p_compare_to        - the vector p_compraison_result is compared to
 * Return Value : None
 *********************************************************************************************************************/
static void compare_and_set_gm_priority(st_priority_vector_t *p_comparison_result, st_priority_vector_t *p_compare_to)
{
    int32_t memcmp_res = 0;
    st_priority_vector_t gm_path_priority_vector;
    memcpy(&gm_path_priority_vector,p_compare_to,sizeof(st_priority_vector_t));
    gm_path_priority_vector.steps_removed = gm_path_priority_vector.steps_removed+1;

    memcmp_res = memcmp(&p_comparison_result->system_identity,&gm_path_priority_vector.system_identity,sizeof(st_system_identity_t));
    if (memcmp_res<0)
    {
        return;
    }
    else if (memcmp_res>0)
    {
        memcpy(p_comparison_result,&gm_path_priority_vector,sizeof(st_priority_vector_t));
        return;
    }
    else
    {
        if(p_comparison_result->steps_removed<gm_path_priority_vector.steps_removed)
        {
            return;
        }
        else if(p_comparison_result->steps_removed>gm_path_priority_vector.steps_removed)
        {
            memcpy(p_comparison_result,&gm_path_priority_vector,sizeof(st_priority_vector_t));
            return;
        }
        else
        {
            memcmp_res = memcmp(&p_comparison_result->source_port_identity,&gm_path_priority_vector.source_port_identity,sizeof(st_port_identity_t));
            if (memcmp_res<0)
            {
                return;
            }
            else if (memcmp_res>0)
            {
                memcpy(p_comparison_result,&gm_path_priority_vector,sizeof(st_priority_vector_t));
                return;
            }
            else
            {
                if (p_comparison_result->receive_port<p_compare_to->receive_port)
                {
                    return;
                }
                else if (p_comparison_result->receive_port>gm_path_priority_vector.receive_port)
                {
                    memcpy(p_comparison_result,&gm_path_priority_vector,sizeof(st_priority_vector_t));
                    return;
                }
                else
                {
                    //should not happen since only different vectors are expected
                    return;

                }
            }
        }
    }


}
/**********************************************************************************************************************
 * End of function compare_and_set_gm_priority
 *********************************************************************************************************************/

 /**********************************************************************************************************************
* Function Name : compute_master_priority_vector
 * Description  : compute the master priority vector
 * Arguments    : instance            - instance numbert
 *              : port_number         - number of the port the master_priority vector shall be computed for
 *              : p_gm_priority_vector  - the instance's gm_priority vector
 *              : p_master_priority_vector        - the vector p_compraison_result is compared to
 * Return Value : None
 *********************************************************************************************************************/
static void compute_master_priority_vector(uint8_t instance, uint16_t port_number, st_priority_vector_t *p_gm_priority_vector, st_priority_vector_t *p_master_priority_vector)
{
    memcpy(p_master_priority_vector,p_gm_priority_vector,sizeof(st_priority_vector_t));
    memcpy(&p_master_priority_vector->source_port_identity.clock_identity,&g_domains[instance].this_clock,sizeof(st_clock_identity_t));
    p_master_priority_vector->receive_port = port_number;
    p_master_priority_vector->source_port_identity.port_number = port_number;
}
/**********************************************************************************************************************
 * End of function compute_master_priority_vector
 *********************************************************************************************************************/

 /**********************************************************************************************************************
* Function Name:  announce_information_aged
 * Description  : Handle aged announce information
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void announce_information_aged(uint8_t instance, uint16_t port_number)
{
    g_master_selection[instance].port_specific[port_number].info_is = aged;
    g_master_selection[instance].reselect[port_number] = true;
    g_master_selection[instance].selected[port_number] = false;
    port_state_selection(instance);
    announce_information_update(instance,port_number);

    return;
}
/**********************************************************************************************************************
 * End of function announce_information_aged
 *********************************************************************************************************************/

 /**********************************************************************************************************************
* Function Name:  announce_information_update
 * Description  : Update aged announce information
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void announce_information_update(uint8_t instance, uint16_t port_number)
{
    memcpy(&g_master_selection[instance].port_specific[port_number].port_priority,&g_master_selection[instance].port_specific[port_number].master_priority,sizeof(st_priority_vector_t));
    g_master_selection[instance].port_specific[port_number].port_steps_removed = g_master_selection[instance].master_steps_removed;
    g_master_selection[instance].port_specific[port_number].updt_info = false;
    g_master_selection[instance].port_specific[port_number].info_is = mine;
    g_master_selection[instance].port_specific[port_number].new_info = true;
    return;
}
/**********************************************************************************************************************
 * End of function announce_information_update
 *********************************************************************************************************************/
 /**********************************************************************************************************************
* Function Name:  rcv_info
 * Description  : compares message_priority_vector to port_priority_vector
 * Arguments    : instance  - The number of the ptp instance
 *              : port_number - The number of the port the announce message was received
 *              : p_message_priority - pointer to the message priority structure of the received announce message
 * Return Value : None
 *********************************************************************************************************************/
static e_rcv_info_t rcv_info(uint8_t instance, uint16_t port_number, st_priority_vector_t *p_message_priority)
{
    int32_t comp_res = 0;
    st_priority_vector_t actual_port_priority;
    memcpy(&actual_port_priority,&g_master_selection[instance].port_specific[port_number].port_priority,sizeof(st_priority_vector_t));
    comp_res = memcmp(&p_message_priority->system_identity,&actual_port_priority.system_identity,sizeof(st_system_identity_t));

    if(comp_res<0)
    {
        return superior_master_info;
    }
    else if (comp_res>0)
    {
        return inferior_master_info;
    }
    else
    {
        if (p_message_priority->steps_removed<actual_port_priority.steps_removed)
        {
            return superior_master_info;
        }
        else if (p_message_priority->steps_removed>actual_port_priority.steps_removed)
        {
            return inferior_master_info;
        }
        else
        {
            comp_res = memcmp(&p_message_priority->source_port_identity.clock_identity,&actual_port_priority.source_port_identity.clock_identity,sizeof(st_clock_identity_t));


            if (comp_res<0)
            {
                return superior_master_info;
            }
            else if (comp_res>0)
            {
                return inferior_master_info;
            }
            else
            {
                if(p_message_priority->source_port_identity.port_number<actual_port_priority.source_port_identity.port_number)
                {
                    return superior_master_info;
                }
                else if (p_message_priority->source_port_identity.port_number>actual_port_priority.source_port_identity.port_number)
                {
                    return inferior_master_info;
                }
                else
                {

                    if (p_message_priority->receive_port<actual_port_priority.receive_port)
                    {
                        return superior_master_info;
                    }
                    else if (p_message_priority->receive_port>actual_port_priority.receive_port)
                    {
                        return inferior_master_info;
                    }
                    else
                    {
                        return repeated_master_info;
                    }

                }
            }
        }
    }


}
/**********************************************************************************************************************
 * End of function rcv_info
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: create_message_priority_vector
 * Description  : Create a messeage priority vector based on the received information from the announce frame
 * Arguments    : p_announce_message        - The announce_message part of the received announce frame
 *                p_gm_clock_identity       - The received grandmaster clock identity
 *                steps_removed             - The received steps removed value
 *                p_source_port_identity    - The received source port identity
 *                rcv_port                  - The ingress port of the announce frame
 *                p_message_priority_vector - The message priority vector that should be created
 * Return Value : None
 *********************************************************************************************************************/
static void create_message_priority_vector(st_announce_frame_t *p_announce_frame, \
                                           uint16_t rcv_port, \
                                           st_priority_vector_t *p_message_priority_vector)
{
    p_message_priority_vector->system_identity.priority1                                = \
        p_announce_frame->announce_message.grandmaster_priority1;
    p_message_priority_vector->system_identity.clock_quality.clock_class                = \
        p_announce_frame->announce_message.grandmaster_clock_quality.clock_class;
    p_message_priority_vector->system_identity.clock_quality.clock_accuracy             = \
        p_announce_frame->announce_message.grandmaster_clock_quality.clock_accuracy;
    p_message_priority_vector->system_identity.clock_quality.offset_scaled_log_variance = \
        NTOHS(p_announce_frame->announce_message.grandmaster_clock_quality.offset_scaled_log_variance);
    p_message_priority_vector->system_identity.priority2                                = \
        p_announce_frame->announce_message.grandmaster_priority2;
    p_message_priority_vector->steps_removed = NTOHS(p_announce_frame->announce_message.steps_removed);
    memcpy(&p_message_priority_vector->source_port_identity.clock_identity,&p_announce_frame->ptp_header.source_port_identity.clock_identity,sizeof(st_clock_identity_t));
    p_message_priority_vector->source_port_identity.port_number = NTOHS(p_announce_frame->ptp_header.source_port_identity.port_number);
    memcpy(&p_message_priority_vector->system_identity.clock_identity,&p_announce_frame->announce_message.grandmaster_identity,sizeof(st_clock_identity_t));
    p_message_priority_vector->receive_port                     = rcv_port;

    return;
}
/**********************************************************************************************************************
 * End of function create_message_priority_vector
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_device_system_identity
 * Description  : Generate the device system identity
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void generate_device_system_identity(void)
{
    ;
}
/**********************************************************************************************************************
 * End of function generate_device_system_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_announce_message
 * Description  : Update the received announce message
 * Arguments    : p_announce  - The announce message that should be updated
 * Return Value : None
 *********************************************************************************************************************/
static void update_announce_message(uint8_t instance, st_announce_frame_t *p_announce)
{
    uint16_t message_length = 0;
    uint16_t steps_removed  = 0;

    message_length  = NTOHS(p_announce->ptp_header.message_length);
    steps_removed   = NTOHS(p_announce->announce_message.steps_removed);

    p_announce->ptp_header.message_length = HTONS(message_length + CLOCK_IDENTITY_LEN);
    get_clock_identity(instance,&p_announce->ptp_header.source_port_identity.clock_identity);
    p_announce->announce_message.steps_removed = HTONS(steps_removed + 1);

    update_path_trace_tlv(instance, &p_announce->announce_message.path_trace_tlv);

    return;
}
/**********************************************************************************************************************
 * End of function update_announce_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_path_trace_tlv
 * Description  : Update the receive path trace tlv
 * Arguments    : p_path_trace_tlv  - The path trace tlv that should be updated
 *                p_message_length    - The message length field that should be updated after path trace tlv updata
 * Return Value : None
 *********************************************************************************************************************/
static void update_path_trace_tlv(uint8_t instance, st_path_trace_tlv_t *p_path_trace_tlv)
{
    uint8_t number_of_entries   = 0;
    uint16_t new_tlv_length     = 0;

    number_of_entries               = NTOHS(p_path_trace_tlv->length_field) / CLOCK_IDENTITY_LEN;
    new_tlv_length                  = NTOHS(p_path_trace_tlv->length_field) + CLOCK_IDENTITY_LEN;
    p_path_trace_tlv->length_field  = HTONS(new_tlv_length);
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(instance, &p_path_trace_tlv->path_sequence[number_of_entries].clock_identity);

    return;
}
/**********************************************************************************************************************
 * End of function update_path_trace_tlv
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: start_tx_announce_timer
 * Description  : Start the timer for the transmission of announce frames
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The egress port number for which the tx timer should be started
 * Return Value : None
 *********************************************************************************************************************/
void start_tx_announce_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_announce_tx_timer[instance][port_number])
    {
        if (xTimerIsTimerActive(s_announce_tx_timer[instance][port_number]) == pdFALSE)
        {
            if (xTimerReset(s_announce_tx_timer[instance][port_number], 0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start announce tx timer for instance %u, port %u", instance, port_number);
            }
            else
            {
                /* USR_LOG_INFO("START announce tx timer for instance %u, port %u", instance, port_number); */
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function start_tx_announce_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_tx_announce_timer
 * Description  : Stop the timer for the transmission of announce frames
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The egress port number for which the tx timer should be started
 * Return Value : None
 *********************************************************************************************************************/
void stop_tx_announce_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_announce_tx_timer[instance][port_number])
    {
        if (xTimerStop(s_announce_tx_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to stop announce tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            /*USR_LOG_INFO("STOP announce tx timer for instance %u, port %u", instance, port_number);*/
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function stop_tx_announce_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_tx_announce_timer
 * Description  : Delete the tx announce timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void delete_tx_announce_timer (const uint8_t instance, const uint16_t port_number)
{
     if (NULL != s_announce_tx_timer[instance][port_number])
    {
        if (xTimerDelete(s_announce_tx_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to stop announce tx timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            s_announce_tx_timer[instance][port_number] = NULL;
            USR_LOG_INFO("DELETE announce tx timer for instance %u, port %u", instance, port_number);
        }
    }
}

/**********************************************************************************************************************
 * End of function stop_tx_announce_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: change_tx_announce_timer_interval
 * Description  : Change the transmission interval of announce frames
 * Arguments    : instance              - The number of the instance (domain number)
 *                port_number           - The egress port number for which the tx interval should be changed
 *                new_log_send_interval - The new log announce interval
 * Return Value : None
 *********************************************************************************************************************/
uint8_t change_tx_announce_timer_interval(const uint8_t instance, const uint16_t port_number, \
    const int8_t new_log_send_interval)
{
    int8_t err = 0;

    err = change_rtos_timer_log_interval(s_announce_tx_timer[instance][port_number],new_log_send_interval);
    if(0==err)
    {
        // USR_LOG_INFO("CHANGED announce tx timer interval for instance %u, port %u", instance, port_number);
    }
    else
    {
        USR_LOG_ERROR("FAILED to change announce tx timer interval for instance %u, port %u", instance, port_number);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function change_tx_announce_timer_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_announce_rx_timeout_timer
 * Description  : Start an announce rx timeout timer that detects announce timeouts
 * Arguments    : instance      - The numer of the instance (domain number)
 *                port_number   - The port number for the associated timer
 * Return Value : None
 *********************************************************************************************************************/
static void start_announce_rx_timeout_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_announce_rx_timeout_timer[instance][port_number])
    {
        if (xTimerIsTimerActive(s_announce_rx_timeout_timer[instance][port_number]) == pdFALSE)
        {
            if (xTimerReset(s_announce_rx_timeout_timer[instance][port_number], 0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start announce rx timeout timer for instance %u, port %u", instance, port_number);
            }
            else
            {
                // USR_LOG_INFO("START announce rx timeout timer for instance %u port %d", instance, port_number);
            }
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function start_announce_rx_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_announce_rx_timeout_timer
 * Description  : Stop an announce rx timeout timer that detects announce timeouts
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number for the associated timer
 * Return Value : None
 *********************************************************************************************************************/
void stop_announce_rx_timeout_timer(const uint8_t instance, const uint16_t port_number)
{
    if (NULL != s_announce_rx_timeout_timer[instance][port_number])
    {
        if (xTimerIsTimerActive(s_announce_rx_timeout_timer[instance][port_number]) != pdFALSE)
        {
            if (xTimerStop(s_announce_rx_timeout_timer[instance][port_number], 0) != pdPASS)
            {
                USR_LOG_INFO("FAILED to stop rx announce timeout timer for instance %u, port %u", instance, port_number);
            }
            else
            {
                /* USR_LOG_INFO("STOP announce rx timeout timer for instance %u, port %u", instance, port_number); */
            }
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function stop_announce_rx_timeout_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_announce_rx_timeout_timer
 * Description  : Delete the announce rx timer for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 * Return Value : None
 *********************************************************************************************************************/
void delete_announce_rx_timeout_timer(const uint8_t instance,const uint16_t port_number)
{
    if (NULL != s_announce_rx_timeout_timer[instance][port_number])
    {
        if (xTimerDelete(s_announce_rx_timeout_timer[instance][port_number], 0) != pdPASS)
        {
            USR_LOG_INFO("Failed to delete rx announce timeout timer for instance %u, port %u", instance, port_number);
        }
        else
        {
            s_announce_rx_timeout_timer[instance][port_number] = NULL;
            USR_LOG_INFO("DELETE announce rx timeout timer for instance %u, port %u", instance, port_number);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function delete_announce_rx_timeout_timer
 *********************************************************************************************************************/

 /**********************************************************************************************************************
 * Function Name: change_announce_rx_timeout_timer
 * Description  : Change the announce rx timer interval for a specific port
 * Arguments    : instance      - The number of the instance (domain number)
 *                port_number   - The port number
 *                log_rx_msg_interval - The log message interval of the received message
 * Return Value : error code
 *********************************************************************************************************************/
static int8_t change_announce_rx_timeout_timer(const uint8_t instance,const uint16_t port_number,const int8_t log_rx_msg_interval)
{
    int8_t err = 0;
    uint32_t timeout_interval = 0;
    uint8_t timeout_factor = 0;

    read_announce_receipt_timeout(instance,port_number,&timeout_factor);
    timeout_interval = (uint32_t)(1000*pow(2,log_rx_msg_interval)*timeout_factor);
    err = change_rtos_timer_interval(s_announce_rx_timeout_timer[instance][port_number],timeout_interval);
    return err;
}
/**********************************************************************************************************************
 * End of function delete_announce_rx_timeout_timer
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: check_announce_is_valid
 * Description  : Check if an announce frame is valid to be processed
 * Arguments    : clock_identity    -   The clock identity of the sender of the announce frame
 *                steps_removed     -   The steps removed value of the received announce frame
 *                path_trace_tlv    -   The received path trace tlv
 * Return Value : None
 *********************************************************************************************************************/
static uint8_t check_announce_is_valid(uint8_t instance, st_clock_identity_t *clock_identity, uint8_t steps_removed,
                                       st_path_trace_tlv_t *path_trace_tlv)
{
    uint8_t clock_id_valid = 0;
    uint8_t steps_removed_valid = 0;
    uint8_t path_trace_invalid = 0;
    uint8_t valid = 0;
    uint8_t path_trace_tlv_entries = 0;

    if (memcmp(clock_identity, &g_domains[instance].this_clock, sizeof(st_clock_identity_t)) != 0)
    {
        clock_id_valid = 1;
    }

    if (steps_removed < STEPS_REMOVED_MAX)
    {
        steps_removed_valid = 1;
    }

    path_trace_tlv_entries = HTONS(path_trace_tlv->length_field) / 8;

    for (uint8_t i = 0; i < path_trace_tlv_entries; i++)
    {
        if (memcmp(&path_trace_tlv->path_sequence[i], &g_domains[instance].this_clock, sizeof(st_clock_identity_t)) == 0)
        {
            path_trace_invalid = 1;
            break;
        }
    }

    if (clock_id_valid && steps_removed_valid && !path_trace_invalid)
    {
        valid = 1;
    }

    return valid;
}
/**********************************************************************************************************************
 * End of function check_announce_is_valid
 *********************************************************************************************************************/

static void update_parent_ds_master_change(st_priority_vector_t *p_message_priority_vector, uint8_t instance)
{
    update_parent_port_identity(instance, &p_message_priority_vector->source_port_identity);
    update_grandmaster_identity(instance, &p_message_priority_vector->system_identity.clock_identity);
    update_grandmaster_clock_quality(instance, &p_message_priority_vector->system_identity.clock_quality);
    update_grandmaster_priority1(instance, p_message_priority_vector->system_identity.priority1);
    update_grandmaster_priority2(instance, p_message_priority_vector->system_identity.priority2);

    return;
}
/**********************************************************************************************************************
 * End of function update_parent_ds_master_change
 *********************************************************************************************************************/

void process_message_interval_announce(uint8_t instance, uint16_t port_number, int8_t rcv_log_announce_interval)
{
    int8_t initial_log_announce_interval = 0;
    int8_t old_log_announce_interval = 0;


    if (SYNC_MASTER == g_sync_state[instance]&&(master_port==g_domains[instance].selected_state[port_number]))
    {
        read_current_log_announce_interval(instance,port_number,&old_log_announce_interval);
        switch (rcv_log_announce_interval)
        {
            case STOP_SENDING:
            {
                stop_tx_announce_timer(instance, port_number);
                break;
            }
            case NO_CHANGE:
            {
                break;
            }
            case SET_CURRENT_TO_INITAL:
            {
                read_initial_log_announce_interval(instance,port_number,&initial_log_announce_interval);
                update_current_log_announce_interval(instance, port_number, initial_log_announce_interval);
                g_master_selection[instance].port_specific[port_number].current_log_announce_interval = \
                initial_log_announce_interval;


                break;
            }
            default:
            {
                if ((rcv_log_announce_interval > -25) && (rcv_log_announce_interval < 25))
                {
                    update_current_log_announce_interval(instance, port_number, rcv_log_announce_interval);
                    g_master_selection[instance].port_specific[port_number].current_log_announce_interval = \
                    rcv_log_announce_interval;
                }
                break;
            }
        }
        if(old_log_announce_interval<g_master_selection[instance].port_specific[port_number].current_log_announce_interval)
        {
            g_master_selection[instance].port_specific[port_number].announce_slowdown = true;
        }
        else if (false ==g_master_selection[instance].port_specific[port_number].announce_slowdown)
        {
            change_tx_announce_timer_interval(instance,port_number,g_master_selection[instance].port_specific[port_number].current_log_announce_interval);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function process_mesage_interval_announce
 *********************************************************************************************************************/
