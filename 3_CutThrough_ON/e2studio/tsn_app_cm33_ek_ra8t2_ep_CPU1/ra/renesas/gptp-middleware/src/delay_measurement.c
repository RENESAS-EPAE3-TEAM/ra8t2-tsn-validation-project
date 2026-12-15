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
 * File Name    : delay_measurement.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <string.h>
#include <math.h>
#include "utils.h"
#include "delay_measurement.h"
#include "sync_8021_as.h"
#include "hw_adapt.h"
#include "data_sets.h"
#include "bmca.h"
#include "ptp_clock_timer.h"

#include "rm_gptp_sys_port_internal.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define MAX_MEASUREMENTS        (10)
#define PDELAY_DOMAIN_NUMBER    (0)
/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/
/* Structure to save the timestamps for pdelay measurements */
typedef struct st_pdelay_timestamps
{
    st_timestamp_t  t1_timestamp;
    uint16_t        t1_sequence_number;
    bool            t1_valid;
    st_timestamp_t  t2_timestamp;
    uint16_t        t2_sequence_number;
    bool            t2_valid;
    st_timestamp_t  t3_timestamp;
    uint16_t        t3_sequence_number;
    bool            t3_valid;
    st_timestamp_t  t4_timestamp;
    uint16_t        t4_sequence_number;
    bool            t4_valid;
}st_pdelay_timestamps_t;
/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern st_domain_information_t              g_domains[NUMBER_OF_DOMAINS];
extern uint8_t                              link_state_check[NUMBER_OF_ETHERNET_PORTS];
extern uint8_t                              g_sync_state[NUMBER_OF_INSTANCES];
extern bool                                 domain_number_administrative_set;
extern QueueHandle_t                        cyclic_message_generation_queue;
extern st_master_selection_information_t    g_master_selection[NUMBER_OF_INSTANCES];
/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
static TimerHandle_t            s_pdelay_req_tx_timer[NUMBER_OF_ETHERNET_PORTS]                 = {NULL};
static TimerHandle_t            s_pdelay_resp_rx_timer[NUMBER_OF_ETHERNET_PORTS]                = {NULL};
static TimerHandle_t            s_pdelay_resp_fu_rx_timer[NUMBER_OF_ETHERNET_PORTS]             = {NULL};
static st_pdelay_timestamps_t   s_requestor_timestamps[NUMBER_OF_ETHERNET_PORTS]                = {0};
static st_pdelay_timestamps_t   s_responder_timestamps[NUMBER_OF_ETHERNET_PORTS]                = {0};
static uint16_t                 s_pdelay_request_sequence_id[NUMBER_OF_ETHERNET_PORTS]          = {0};
static uint32_t                 s_mean_link_delay[NUMBER_OF_ETHERNET_PORTS]                     = {0};
static uint8_t                  s_lost_responses[NUMBER_OF_ETHERNET_PORTS]                      = {0};
static uint8_t                  s_neighbor_pdelay_req_domain_number[NUMBER_OF_ETHERNET_PORTS]   = {0};
static uint16_t                 s_neighbor_pdelay_req_sdoid[NUMBER_OF_ETHERNET_PORTS]           = {0};

static uint8_t MULTICASTMAC[6] = {0x01, 0x80, 0xC2, 0x00, 0x00, 0x0E};

static void         trigger_pdelay_request_generation(TimerHandle_t port_number);
static void         generate_pdelay_response_message (uint16_t port_number, uint8_t * frame_buffer);
static void         generate_pdelay_response_follow_up_message (uint16_t port_number, uint8_t * frame_buffer);
static uint32_t     calculate_pdelay (uint16_t port_number, double rate_ratio);
static void         calculate_mean_link_delay (uint8_t instance, uint16_t port_number);
static float64_t    calculate_neighbor_rate_ratio (uint8_t instance, uint16_t port_number);
static uint8_t      check_pdelay_valid (uint16_t port_number, uint16_t sequence_id, \
        st_port_identity_t * p_port_identity);
static void         start_pdelay_response_rx_timer (const uint16_t port_number);
static void         stop_pdelay_response_rx_timer (const uint16_t port_number);
static void         pdelay_response_rx_timer_expired(TimerHandle_t port_number);
static void         start_pdelay_response_fu_rx_timer (const uint16_t port_number);
static void         stop_pdelay_response_fu_rx_timer (const uint16_t port_number);
static void         pdelay_response_fu_rx_timer_expired (TimerHandle_t port_number);
static void         count_lost_response(uint16_t port_number);
static bool         check_port_enabled(uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: initialize_pdelay_req_tx_timers
 * Description  : Initialize the transmission timer for peer delay request messages
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_req_tx_timers(void)
{
    uint8_t     port_number     = 0;
    uint32_t    send_interval   = 0;
    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        send_interval = (uint32_t)((pow(2,(double)g_domains[0].per_port[port_number].\
                global_port_parameters->initial_log_pdelay_req_interval) * 1000));
        /*Cast is okay here because function expects void * */
        s_pdelay_req_tx_timer[port_number] = (TimerHandle_t) xTimerCreate("pDelayReqTxTimer",
                                                        (send_interval / portTICK_PERIOD_MS),
                                                        pdTRUE,
                                                        (void * ) port_number,
                                                        trigger_pdelay_request_generation);

        if (NULL == s_pdelay_req_tx_timer[port_number])
        {
            USR_LOG_INFO("Failed to create pDelay timer");
        }
        else
        {
            /*printf("create pDelay timer for port %d\n", port_number);*/
            g_domains[0].per_port[port_number].global_port_parameters->current_log_pdelay_req_interval = \
                    g_domains[0].per_port[port_number].global_port_parameters->initial_log_pdelay_req_interval;
            update_current_log_pdelay_req_interval (0, port_number, \
                    g_domains[0].per_port[port_number].global_port_parameters->current_log_pdelay_req_interval);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_pdelay_req_tx_timers
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_pdelay_response_rx_timer
 * Description  : Initialize the timer to check if a pdelay response arrives within the pdelay interval
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_response_rx_timer(void)
{
    uint8_t     port_number     = 0;
    uint32_t    watch_dog   = 0;
    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        watch_dog = (uint32_t)(((pow(2,(double)g_domains[0].per_port[port_number].\
                global_port_parameters->initial_log_pdelay_req_interval) * 1000)));
        /*Cast is okay here because function expects void */
        s_pdelay_resp_rx_timer[port_number] = (TimerHandle_t) xTimerCreate("pDelayRespRxTimer",
                                                        (watch_dog / portTICK_PERIOD_MS),
                                                        pdFALSE,
                                                        (void * ) port_number,
                                                        pdelay_response_rx_timer_expired);

        if (NULL == s_pdelay_resp_rx_timer[port_number])
        {
            USR_LOG_INFO("Failed to create pDelay resp rx timer");
        }
        else
        {
            /*printf("create pDelay response rx timer for port %d\n", port_number);*/
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_pdelay_response_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_pdelay_response_fu_rx_timer
 * Description  : Initialize the timer to check if a pdelay response follow up arrives within the pdelay interval
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_pdelay_response_fu_rx_timer(void)
{
    uint8_t     port_number     = 0;
    uint32_t    watch_dog       = 0;
    for (port_number = 0; port_number < NUMBER_OF_ETHERNET_PORTS; port_number++)
    {
        watch_dog = (uint32_t)(((pow(2,(double)g_domains[0].per_port[port_number].\
                global_port_parameters->initial_log_pdelay_req_interval) * 1000)));
        /*Cast is okay here because function expects void * */
        s_pdelay_resp_fu_rx_timer[port_number] = (TimerHandle_t) xTimerCreate("pDelayRespFuRxTimer",
                                                        (watch_dog / portTICK_PERIOD_MS),
                                                        pdFALSE,
                                                        (void * ) port_number,
                                                        pdelay_response_fu_rx_timer_expired);

        if (NULL == s_pdelay_resp_fu_rx_timer[port_number])
        {
            USR_LOG_INFO("Failed to create response fu rx timer");
        }
        else
        {
            /*printf("create pDelay response fu rx timer for port %d\n", port_number);*/
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_pdelay_response_fu_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_pdelay_request_message
 * Description  : Handle an ingress peer delay request message
 * Arguments    : port_number   - The ethernet port number of the ingress port
 *                frame_buffer  - Pointer of the associated frame buffer
 *                rx_timestamp  - The associated ingress timestamp
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_request_message(uint16_t port_number, uint8_t* frame_buffer, st_timestamp_t* rx_timestamp)
{
    /*Cast from the frame buffer to the structure of a peer delay request */
    st_pdelay_request_frame_t * p_pdelay_request        = (st_pdelay_request_frame_t *) frame_buffer;
    bool                        cmlds_link_port_enabled = false;
    uint8_t                     rcv_version_ptp         = 0;
    uint8_t                     rcv_domain_number       = 0;
    uint16_t                    rcv_sdoid               = 0;
    uint8_t                     instance_count          = 0;
    bool                        neighbor_gptp_capable   = 0;
    bool                        inst0_port_enabled       = false;
    bool                        inst0_enabled           = false;

    read_cmlds_link_port_enable(port_number, &cmlds_link_port_enabled);
    read_instance_enable(0,&inst0_enabled);
    read_enable_ptp_port(0,port_number,&inst0_port_enabled);
    rcv_version_ptp = (p_pdelay_request->ptp_header.minor_version_ptp_version_ptp & 0x0F);


    rcv_sdoid           = (p_pdelay_request->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid           = rcv_sdoid + p_pdelay_request->ptp_header.minor_sdoid;
    s_neighbor_pdelay_req_sdoid[port_number] = rcv_sdoid;
    rcv_domain_number   = p_pdelay_request->ptp_header.domain_number;
    s_neighbor_pdelay_req_domain_number[port_number] = rcv_domain_number;
    if ((VERSION_PTPV2 == rcv_version_ptp) && (0 == rcv_domain_number) &&(SDOID_GPTP == rcv_sdoid||\
        (SDOID_CMLDS == rcv_sdoid)))
    {
        if ((SDOID_GPTP == rcv_sdoid) && (cmlds_link_port_enabled == true))
        {
            for(instance_count=0;instance_count<NUMBER_OF_INSTANCES;instance_count++)
            {
                neighbor_gptp_capable = g_domains[instance_count].per_port[port_number].neighbor_gptp_capable;
                if (neighbor_gptp_capable)
                {
                    break;
                }
            }
            if(!neighbor_gptp_capable) // set P2P delay mechanism only if the neigbor does not send gptp capable signaling messages
            {
                update_cmlds_link_port_enable(port_number, false);
            }

        }
        if ((SDOID_CMLDS == rcv_sdoid) && (cmlds_link_port_enabled == false))
        {
            update_cmlds_link_port_enable(port_number, true);
        }
        read_cmlds_link_port_enable(port_number, &cmlds_link_port_enabled);

        if(((SDOID_GPTP==rcv_sdoid)&&(inst0_enabled)&&(inst0_port_enabled))||(SDOID_CMLDS == rcv_sdoid)&&(cmlds_link_port_enabled))
        {
            memcpy(&s_responder_timestamps[port_number].t2_timestamp, rx_timestamp, sizeof(st_timestamp_t));

            generate_pdelay_response_message(port_number, frame_buffer);
            update_rx_pdelay_request_count(0, port_number);
            if (SDOID_CMLDS == rcv_sdoid)
            {
                update_cmlds_rx_pdelay_request_count(port_number);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_pdelay_request_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_pdelay_response_message
 * Description  : Handle an ingress peer delay response message
 * Arguments    : port_number   - The ethernet port number of the ingress port
 *                frame_buffer  - Pointer to the associated frame buffer
 *                rx_timestamp  - The associated ingress timestamp
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_response_message(uint16_t port_number, uint8_t* frame_buffer, st_timestamp_t* rx_timestamp)
{
    /*Cast from the frame buffer to the structure of a peer delay response */
    st_pdelay_response_frame_t *    p_pdelay_response               = (st_pdelay_response_frame_t *) frame_buffer;
    uint8_t                         p_delay_response_valid          = 0;
    uint8_t                         rcv_version_ptp                 = 0;
    uint8_t                         rcv_domain_number               = 0;
    uint16_t                        rcv_sdoid                       = 0;
    uint16_t                        rcv_sequence_id                 = 0;
    st_port_identity_t              rcv_requesting_port_identity    = {0};
    bool                            inst0_port_enabled              = false;
    bool                            inst0_enabled                   = false;
    bool                            cmlds_port_enabled              = false;

    read_instance_enable(0,&inst0_enabled);
    read_enable_ptp_port(0,port_number,&inst0_port_enabled);
    read_cmlds_link_port_enable(port_number,&cmlds_port_enabled);
    rcv_version_ptp = (p_pdelay_response->ptp_header.minor_version_ptp_version_ptp & 0x0F);
    rcv_domain_number = p_pdelay_response->ptp_header.domain_number;
    rcv_sdoid = (p_pdelay_response->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid = rcv_sdoid + p_pdelay_response->ptp_header.minor_sdoid;
    if ((VERSION_PTPV2 == rcv_version_ptp) && ((SDOID_CMLDS == rcv_sdoid)&&(cmlds_port_enabled) || (SDOID_GPTP == rcv_sdoid) && \
        (inst0_enabled)&&(inst0_port_enabled)))
    {
        stop_pdelay_response_rx_timer(port_number);
        rcv_sequence_id = NTOHS(p_pdelay_response->ptp_header.sequence_id);
        memcpy(&rcv_requesting_port_identity, &p_pdelay_response->pdelay_response_message.requesting_port_identity, \
        sizeof(st_port_identity_t));
        p_delay_response_valid = check_pdelay_valid(port_number, rcv_sequence_id, \
                &rcv_requesting_port_identity);


        if ((p_delay_response_valid))
        {
            /*Cast used to ensure byte order during NTOHS()*/
            s_requestor_timestamps[port_number].t2_sequence_number = HTONS(p_pdelay_response->ptp_header.sequence_id);
            s_requestor_timestamps[port_number].t2_timestamp.seconds_msb = (uint16_t)NTOHS(p_pdelay_response->\
                    pdelay_response_message.request_receipt_timestamp.seconds_msb);

            /*Cast used to ensure byte order during NTOHL()*/
            s_requestor_timestamps[port_number].t2_timestamp.seconds_lsb = (uint32_t)NTOHL(p_pdelay_response->\
                    pdelay_response_message.request_receipt_timestamp.seconds_lsb);

            /*Cast used to ensure byte order during NTOHL()*/
            s_requestor_timestamps[port_number].t2_timestamp.nanoseconds = (uint32_t)NTOHL(p_pdelay_response->\
                    pdelay_response_message.request_receipt_timestamp.nanoseconds);
            s_requestor_timestamps[port_number].t2_valid = true;

            s_requestor_timestamps[port_number].t4_sequence_number = HTONS(p_pdelay_response->ptp_header.sequence_id);
            memcpy(&s_requestor_timestamps[port_number].t4_timestamp, rx_timestamp, sizeof(st_timestamp_t));
            s_requestor_timestamps[port_number].t4_valid = true;

            update_rx_pdelay_response_count(0, port_number);
            if (SDOID_CMLDS == rcv_sdoid)
            {
                update_cmlds_rx_pdelay_response_count(port_number);
            }
        }
        else
        {
            update_rx_ptp_packet_discard_count(0, port_number);
            if (SDOID_CMLDS == rcv_sdoid)
            {
                update_cmlds_rx_ptp_packet_discard_count(port_number);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_pdelay_response_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: handle_pdelay_response_follow_up_message
 * Description  : Handle an ingress peer delay response follow up message
 * Arguments    :   instance        - The associated instance
 *                  port_number     - The ethernet port number of the ingress port
 *                  frame_buffer    - Pointer to the associated frame_buffer
 * Return Value : None
 *********************************************************************************************************************/
void handle_pdelay_response_follow_up_message(uint8_t instance, uint16_t port_number, uint8_t* frame_buffer)
{
    /*Cast from the frame buffer to the structure of a peer delay response follow up */
    st_pdelay_response_follow_up_frame_t *  p_pdelay_response_follow_up         = \
            (st_pdelay_response_follow_up_frame_t *) frame_buffer;
    uint8_t                                 p_delay_response_follow_up_valid    = 0;
    uint8_t                                 rcv_version_ptp                     = 0;
    uint8_t                                 rcv_domain_number                   = 0;
    uint16_t                                rcv_sdoid                           = 0;
    uint16_t                                rcv_sequence_id                     = 0;
    st_port_identity_t                      rcv_requesting_port_identity        = {0};

    rcv_version_ptp = (p_pdelay_response_follow_up->ptp_header.minor_version_ptp_version_ptp & 0x0F);
    rcv_domain_number = p_pdelay_response_follow_up->ptp_header.domain_number;
    rcv_sdoid = (p_pdelay_response_follow_up->ptp_header.major_sdoid_message_type & 0xF0) << 4;
    rcv_sdoid = rcv_sdoid + p_pdelay_response_follow_up->ptp_header.minor_sdoid;
    stop_pdelay_response_fu_rx_timer(port_number);
    if ((VERSION_PTPV2 == rcv_version_ptp) && ((SDOID_CMLDS == rcv_sdoid) || (SDOID_GPTP == rcv_sdoid)) && \
        (PDELAY_DOMAIN_NUMBER == rcv_domain_number))
    {
        rcv_sequence_id = NTOHS(p_pdelay_response_follow_up->ptp_header.sequence_id);
        memcpy(&rcv_requesting_port_identity, &p_pdelay_response_follow_up->pdelay_response_follow_up_message.\
                requesting_port_identity, sizeof(st_port_identity_t));
        p_delay_response_follow_up_valid = check_pdelay_valid(port_number, rcv_sequence_id, \
                &rcv_requesting_port_identity);


        if ((p_delay_response_follow_up_valid) && (s_requestor_timestamps[port_number].t2_valid == true))
        {
            /*Cast used to ensure byte order during NTOHS()*/
            s_requestor_timestamps[port_number].t3_sequence_number = HTONS(p_pdelay_response_follow_up->ptp_header.sequence_id);
            s_requestor_timestamps[port_number].t3_timestamp.seconds_msb = \
                    (uint16_t)NTOHS(p_pdelay_response_follow_up->pdelay_response_follow_up_message.\
                    response_origin_timestamp.seconds_msb);

            /*Cast used to ensure byte order during NTOHL()*/
            s_requestor_timestamps[port_number].t3_timestamp.seconds_lsb = \
                    (uint32_t)NTOHL(p_pdelay_response_follow_up->pdelay_response_follow_up_message.\
                    response_origin_timestamp.seconds_lsb);

            /*Cast used to ensure byte order during NTOHL()*/
            s_requestor_timestamps[port_number].t3_timestamp.nanoseconds = \
                    (uint32_t)NTOHL(p_pdelay_response_follow_up->pdelay_response_follow_up_message.\
                    response_origin_timestamp.nanoseconds);
            s_requestor_timestamps[port_number].t3_valid = true;

            calculate_mean_link_delay(instance, port_number);

             update_rx_pdelay_response_fu_count(instance, port_number);
             if (SDOID_CMLDS == rcv_sdoid)
             {
                update_cmlds_rx_pdelay_response_fu_count(port_number);
             }
        }
        else
        {
            update_rx_ptp_packet_discard_count(instance, port_number);
            if (SDOID_CMLDS == rcv_sdoid)
            {
                update_cmlds_rx_ptp_packet_discard_count(port_number);
            }
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function handle_pdelay_response_follow_up_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: trigger_pdelay_request_generation
 * Description  : Gernerate an ingress peer delay request message
 * Arguments    : port_number   - The port number of the egress ethernet port
 * Return Value : None
 *********************************************************************************************************************/
static void trigger_pdelay_request_generation(TimerHandle_t port_number)
{
    st_message_trigger_t message_trigger;

    message_trigger.instance = 0;
    message_trigger.port_number = (uint16_t)pvTimerGetTimerID(port_number);
    message_trigger.message_type = MESSAGE_ID_PDELAY_REQUEST;
    xQueueSend(cyclic_message_generation_queue,&message_trigger,0);
    return;
}
/**********************************************************************************************************************
 * End of function trigger_pdelay_request_generation
 *********************************************************************************************************************/



/**********************************************************************************************************************
 * Function Name: generate_pdelay_request_message
 * Description  : Gernerate an ingress peer delay request message
 * Arguments    : tx_port   - The egress port number
 * Return Value : None
 *********************************************************************************************************************/
 void generate_pdelay_request_message(uint16_t tx_port)
{
    bool                        cmlds_link_port_enabled = false;
    st_pdelay_request_frame_t   pdelay_request          = {0};
    uint16_t                    sdoid                   = 0;


    read_cmlds_link_port_enable(tx_port, &cmlds_link_port_enabled);


    if (cmlds_link_port_enabled == true)
    {
        sdoid = SDOID_CMLDS;
    }
    else
    {
        sdoid = SDOID_GPTP;
    }

    memcpy(pdelay_request.ethernet_header.destination_address, MULTICASTMAC, MAC_ADDRESS_LEN);
    memcpy(pdelay_request.ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    pdelay_request.ethernet_header.ether_type                   = HTONS(PTP_ETHER_TYPE);
    pdelay_request.ptp_header.major_sdoid_message_type          = ((sdoid & 0xFF00) >> 4) + \
            MESSAGE_ID_PDELAY_REQUEST;
    pdelay_request.ptp_header.minor_version_ptp_version_ptp     = (MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    pdelay_request.ptp_header.message_length                    = HTONS(MESSAGE_LEN_PDELAY_REQUEST);
    pdelay_request.ptp_header.domain_number                     = PDELAY_DOMAIN_NUMBER;
    pdelay_request.ptp_header.minor_sdoid                       = (sdoid & 0x00FF);
    pdelay_request.ptp_header.flags                             = HTONS(NO_FLAGS);
    pdelay_request.ptp_header.correction_field                  = 0;
    pdelay_request.ptp_header.message_type_specific             = 0;
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(0, &pdelay_request.ptp_header.source_port_identity.clock_identity);
    pdelay_request.ptp_header.source_port_identity.port_number  = HTONS(tx_port + 1);
    pdelay_request.ptp_header.sequence_id                       = HTONS(s_pdelay_request_sequence_id[tx_port]);
    pdelay_request.ptp_header.control_field                     = CONTROL_FIELD;
    pdelay_request.ptp_header.log_message_interval              = g_domains[0].per_port[tx_port].\
            global_port_parameters->current_log_pdelay_req_interval;
    pdelay_request.pdelay_request_message.origin_timestamp.seconds_msb = 0;
    pdelay_request.pdelay_request_message.origin_timestamp.seconds_lsb = 0;
    pdelay_request.pdelay_request_message.origin_timestamp.nanoseconds = 0;
    if (s_pdelay_request_sequence_id[tx_port] < MAX_SEQUENCE_ID)
    {
        s_pdelay_request_sequence_id[tx_port]++;
    }
    else
    {
        s_pdelay_request_sequence_id[tx_port] = 0;
    }

    if ((LINK_DOWN != link_state_check[tx_port]) && (g_domains[0].per_port[tx_port].ptp_port_enabled))
    {
        /*Cast from frame structure to frame buffer*/

        send_frame(tx_port, (ETH_HEADER_LEN + MESSAGE_LEN_PDELAY_REQUEST), (uint8_t*)&pdelay_request, \
                &s_requestor_timestamps[tx_port].t1_timestamp, false);
        s_requestor_timestamps[tx_port].t1_sequence_number = HTONS(pdelay_request.ptp_header.sequence_id);
        s_requestor_timestamps[tx_port].t1_valid = true;

        if (g_domains[0].per_port[tx_port].global_port_parameters->as_capable_across_domains == IS_AS_CAPABLE_ACROSS_DOMAINS)
        {
            start_pdelay_response_rx_timer(tx_port);
            start_pdelay_response_fu_rx_timer(tx_port);
        }
        /*Correct Instance*/
        update_tx_pdelay_request_count(0, tx_port);
        if (SDOID_CMLDS == sdoid)
        {
            update_cmlds_tx_pdelay_request_count(tx_port);
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of function generate_pdelay_request_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_pdelay_response_message
 * Description  : Generate an egress pdelay response frame for an associated ingress pdelay response frame
 * Arguments    : port_number   - The port number of the egress ethernet port
 *                frame_buffer  - Pointer the the frame buffer of the associated pdelay request frame
 * Return Value : None
 *********************************************************************************************************************/
static void generate_pdelay_response_message(uint16_t port_number, uint8_t* frame_buffer)
{
    /*Cast to peer delay response frame structure*/
    st_pdelay_response_frame_t *    p_pdelay_response       = (st_pdelay_response_frame_t*) frame_buffer;
    bool                            cmlds_link_port_enabled = false;
    uint16_t                        sdoid                   = 0;


    read_cmlds_link_port_enable(port_number, &cmlds_link_port_enabled);

    if (cmlds_link_port_enabled == true)
    {
        sdoid = SDOID_CMLDS;
    }
    else
    {
        sdoid = SDOID_GPTP;
    }

    memcpy(p_pdelay_response->ethernet_header.source_address, get_src_mac_address(), MAC_ADDRESS_LEN);
    p_pdelay_response->ptp_header.major_sdoid_message_type          = ((sdoid & 0xFF00) >> 4) + \
            MESSAGE_ID_PDELAY_RESPONSE;
    p_pdelay_response->ptp_header.minor_version_ptp_version_ptp     = (MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    p_pdelay_response->ptp_header.message_length                    = HTONS(MESSAGE_LEN_PDELAY_RESPONSE);
    p_pdelay_response->ptp_header.domain_number                     = PDELAY_DOMAIN_NUMBER;
    p_pdelay_response->ptp_header.minor_sdoid                       = (sdoid & 0x00FF);
    p_pdelay_response->ptp_header.flags                             = HTONS(TWOSTEP_FLAG);
    p_pdelay_response->ptp_header.correction_field                  = 0;
    p_pdelay_response->ptp_header.message_type_specific             = 0;
    memcpy(p_pdelay_response->pdelay_response_message.requesting_port_identity.clock_identity.element, \
            p_pdelay_response->ptp_header.source_port_identity.clock_identity.element, 8);
    /*ToDo: Add function to set clock_identifiert depending on domain number*/
    get_clock_identity(0, &p_pdelay_response->ptp_header.source_port_identity.clock_identity);
    p_pdelay_response->pdelay_response_message.requesting_port_identity.port_number = p_pdelay_response->ptp_header.\
            source_port_identity.port_number;
    p_pdelay_response->ptp_header.source_port_identity.port_number  = HTONS(port_number + 1);
    p_pdelay_response->ptp_header.control_field                     = CONTROL_FIELD;
    p_pdelay_response->ptp_header.log_message_interval              = 0x7F;

    p_pdelay_response->pdelay_response_message.request_receipt_timestamp.seconds_msb = \
            HTONS(s_responder_timestamps[port_number].t2_timestamp.seconds_msb);
    p_pdelay_response->pdelay_response_message.request_receipt_timestamp.seconds_lsb = \
            HTONL(s_responder_timestamps[port_number].t2_timestamp.seconds_lsb);
    p_pdelay_response->pdelay_response_message.request_receipt_timestamp.nanoseconds = \
            HTONL(s_responder_timestamps[port_number].t2_timestamp.nanoseconds);


    if ((LINK_DOWN != link_state_check[port_number]) && (check_port_enabled(port_number)))
    {
        send_frame(port_number, (ETH_HEADER_LEN + MESSAGE_LEN_PDELAY_RESPONSE), (uint8_t*) p_pdelay_response, \
        &s_responder_timestamps[port_number].t3_timestamp, false);

        /*Correct Instance*/
        update_tx_pdelay_response_count(0, port_number);
        if (SDOID_CMLDS == sdoid)
        {
            update_cmlds_tx_pdelay_response_count(port_number);
        }

        generate_pdelay_response_follow_up_message(port_number, frame_buffer);
    }


    return;
}
/**********************************************************************************************************************
 * End of function generate_pdelay_response_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: generate_pdelay_response_follow_up_message
 * Description  : Generate an egress pdelay response follow up frame for an associated pdelay response frame
 * Arguments    : port_number   - The port number of the egress ethernet port
 *                frame_buffer  - Pointer to the associated pdelay response frame
 * Return Value : None
 *********************************************************************************************************************/
static void generate_pdelay_response_follow_up_message(uint16_t port_number, uint8_t* frame_buffer)
{
    /*Cast from frame buffer to peer delay response follow up structure*/
    st_pdelay_response_follow_up_frame_t * p_pdelay_response_follow_up = (st_pdelay_response_follow_up_frame_t*) \
            frame_buffer;
    bool                            cmlds_link_port_enabled = 0;
    uint16_t                        sdoid                   = 0;

    read_cmlds_link_port_enable(port_number, &cmlds_link_port_enabled);

    if (cmlds_link_port_enabled == true)
    {
        sdoid = SDOID_CMLDS;
    }
    else
    {
        sdoid = SDOID_GPTP;
    }

    p_pdelay_response_follow_up->ptp_header.major_sdoid_message_type        = ((sdoid & 0xFF00) >> 4) + \
            MESSAGE_ID_PDELAY_RESPONSE_FU;
    p_pdelay_response_follow_up->ptp_header.minor_version_ptp_version_ptp   = (MINOR_VERSION_PTP << 4) + VERSION_PTPV2;
    p_pdelay_response_follow_up->ptp_header.minor_sdoid                     = (SDOID_GPTP & 0x00FF);
    p_pdelay_response_follow_up->ptp_header.flags                           = HTONS (NO_FLAGS);
    p_pdelay_response_follow_up->ptp_header.control_field                   = CONTROL_FIELD;
    p_pdelay_response_follow_up->pdelay_response_follow_up_message.response_origin_timestamp.seconds_msb   = \
            HTONS(s_responder_timestamps[port_number].t3_timestamp.seconds_msb);
    p_pdelay_response_follow_up->pdelay_response_follow_up_message.response_origin_timestamp.seconds_lsb    = \
            HTONL(s_responder_timestamps[port_number].t3_timestamp.seconds_lsb);
    p_pdelay_response_follow_up->pdelay_response_follow_up_message.response_origin_timestamp.nanoseconds            = \
            HTONL(s_responder_timestamps[port_number].t3_timestamp.nanoseconds);

    if ((LINK_DOWN != link_state_check[port_number]) && (check_port_enabled(port_number)))
    {
        /*Cast from peer delay response follow up structure to frame buffer data type*/
        send_frame(port_number, (ETH_HEADER_LEN + MESSAGE_LEN_PDELAY_RESPONSE_FU), \
                (uint8_t*) p_pdelay_response_follow_up, NULL, false);

        /*Correct Instance*/
        update_tx_pdelay_response_fu_count(0, port_number);
        if (SDOID_CMLDS == sdoid)
        {
            update_cmlds_tx_pdelay_response_fu_count(port_number);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function generate_pdelay_response_follow_up_message
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: calculate_pdelay
 * Description  : Calculate the current pdelay for a specific ethernet port
 * Arguments    : port_number       - The number of the ethernet port for which the pdelay is calculated
 *                rate_ratio        - The calculated rate ratio between the local clock and the clock of the neighbor
 *                                    connected the port with the associated port number
 * Return Value : current_pdelay    - The current pdelay for the associated ethernet port
 *********************************************************************************************************************/
static uint32_t calculate_pdelay(uint16_t port_number, double rate_ratio)
{
    uint32_t        current_pdelay          = 0;
    static uint32_t s_current_pdelay_last   = 0;
    uint64_t        timestamp_t1            = 0;
    uint64_t        timestamp_t2            = 0;
    uint64_t        timestamp_t3            = 0;
    uint64_t        timestamp_t4            = 0;



    //USR_LOG_INFO("p %u snv %u, tnv %u", port_number, sequence_not_valid, timestamps_not_valid);

    s_lost_responses[port_number] = 0;
    prepare_timestamps(&s_requestor_timestamps[port_number].t1_timestamp, &timestamp_t1);
    prepare_timestamps(&s_requestor_timestamps[port_number].t2_timestamp, &timestamp_t2);
    prepare_timestamps(&s_requestor_timestamps[port_number].t3_timestamp, &timestamp_t3);
    prepare_timestamps(&s_requestor_timestamps[port_number].t4_timestamp, &timestamp_t4);

    current_pdelay = (uint32_t)(((rate_ratio * (timestamp_t4 - timestamp_t1)) - (timestamp_t3 - timestamp_t2)) / 2);

    if (current_pdelay > 5000)
    {
        current_pdelay = s_current_pdelay_last;
    }
    else
    {
        s_current_pdelay_last = current_pdelay;
    }
    s_requestor_timestamps[port_number].t1_valid = false;
    s_requestor_timestamps[port_number].t2_valid = false;
    s_requestor_timestamps[port_number].t3_valid = false;
    s_requestor_timestamps[port_number].t4_valid = false;


    return current_pdelay;
}
/**********************************************************************************************************************
 * End of function calculate_pdelay
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: calculate_mean_link_delay
 * Description  : Calculate the mean pdelay for a specific ethernet port
 * Arguments    :   instance        - The associated instance
 *                  port_number     - The number of the ethernet port for which the mean link delay is calculated
 * Return Value : None
 *********************************************************************************************************************/
static void calculate_mean_link_delay(uint8_t instance, const uint16_t port_number)
{
    static uint8_t  s_pdelay_count[NUMBER_OF_ETHERNET_PORTS]                            = {0};
    static uint8_t  s_measurements[NUMBER_OF_ETHERNET_PORTS]                            = {1};
    static uint32_t s_pdelay_measurements[NUMBER_OF_ETHERNET_PORTS][MAX_MEASUREMENTS]   = {0};
    uint32_t        sum_pdelay                                                          = 0;
    uint32_t        current_pdelay                                                      = 0;
    double          rate_ratio                                                          = 1.0;
    bool            sequence_valid          = false;
    bool            timestamps_valid        = false;
    uint16_t        sequence_not_valid      = 0;
    uint16_t        timestamps_not_valid    = 0;


    // wait for all timestamps
    while ((!sequence_valid) && (sequence_not_valid < 10))
    {
        if ((s_requestor_timestamps[port_number].t1_sequence_number != s_requestor_timestamps[port_number].t2_sequence_number) ||
            (s_requestor_timestamps[port_number].t1_sequence_number != s_requestor_timestamps[port_number].t3_sequence_number) ||
            (s_requestor_timestamps[port_number].t1_sequence_number != s_requestor_timestamps[port_number].t4_sequence_number))
        {
            sequence_not_valid++;
            vTaskDelay(1);

        }
        else
        {
            sequence_valid = true;
        }
    }

    while ((!timestamps_valid) && (timestamps_not_valid < 10))
    {
        if ((s_requestor_timestamps[port_number].t1_valid != true) || (s_requestor_timestamps[port_number].t2_valid != true) ||
            (s_requestor_timestamps[port_number].t3_valid != true) || (s_requestor_timestamps[port_number].t4_valid != true))
        {
            timestamps_not_valid++;
            vTaskDelay(1);
        }
        else
        {
            timestamps_valid = true;
        }
    }

    if(sequence_valid && timestamps_valid)
    {
        rate_ratio      = calculate_neighbor_rate_ratio(instance, port_number);
        current_pdelay  = calculate_pdelay(port_number, rate_ratio);

        s_pdelay_measurements[port_number][s_pdelay_count[port_number]] = current_pdelay;

        if (s_measurements[port_number] < MAX_MEASUREMENTS)
        {
            for (uint8_t count = 0; count < s_measurements[port_number]; count++)
            {
                sum_pdelay = sum_pdelay + s_pdelay_measurements[port_number][count];
            }
        }
        else
        {
            for (uint8_t count = 0; count < MAX_MEASUREMENTS; count++)
            {
                sum_pdelay = sum_pdelay + s_pdelay_measurements[port_number][count];
            }
        }

        sum_pdelay = sum_pdelay + s_pdelay_measurements[port_number][s_pdelay_count[port_number]];

        s_pdelay_count[port_number]++;

        if ((MAX_MEASUREMENTS - 1) == s_pdelay_count[port_number])
        {
            s_pdelay_count[port_number] = 0;
        }

        if (s_measurements[port_number] < MAX_MEASUREMENTS)
        {
            s_mean_link_delay[port_number] = sum_pdelay / s_measurements[port_number];
            s_measurements[port_number]++;
        }
        else
        {
            s_mean_link_delay[port_number] = sum_pdelay / MAX_MEASUREMENTS;
        }

        if ((s_mean_link_delay[port_number] <= g_domains[instance].per_port[port_number].global_port_parameters->mean_link_delay_threshold) && \
            (IS_AS_CAPABLE_ACROSS_DOMAINS != g_domains[instance].per_port[port_number].global_port_parameters->as_capable_across_domains))
        {

            USR_LOG_INFO("Port %d IS_AS_CAPABLE_ACROSS_DOMAINS", port_number+1);
            //g_domains[instance].per_port[port_number].global_port_parameters->as_capable_across_domains = IS_AS_CAPABLE_ACROSS_DOMAINS;
            g_domains[GLOBAL_TIME_INSTANCE].per_port[port_number].global_port_parameters->as_capable_across_domains = IS_AS_CAPABLE_ACROSS_DOMAINS;

            check_as_capable(port_number);


        }
        else if ((s_mean_link_delay[port_number] > g_domains[instance].per_port[port_number].\
                    global_port_parameters->mean_link_delay_threshold) && (IS_AS_CAPABLE_ACROSS_DOMAINS == g_domains[instance].\
                    per_port[port_number].global_port_parameters->as_capable_across_domains))
        {
            g_domains[instance].per_port[port_number].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
            USR_LOG_INFO("Port %d NOT_AS_CAPABLE_ACROSS_DOMAINS", port_number+1);
            check_as_capable(port_number);
        }
        else
        {
            ;
        }

        g_domains[instance].per_port[port_number].global_port_parameters->mean_link_delay = s_mean_link_delay[port_number];
    }
    else
    {
        count_lost_response(port_number);
    }
    return;
}
/**********************************************************************************************************************
 * End of function calculate_mean_link_delay
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: calculate_neighbor_rate_ratio
 * Description  : Calculate the neighbor rate ratio for a specific ethernet port
 * Arguments    :   instance            - The associated instance
 *                  port_number         - The port number for which the neighbor rate ratio is calculated
 * Return Value : neighbor_rate_ratio   - The neighbor rate ratio for the associated ethernet port
 *********************************************************************************************************************/
static float64_t calculate_neighbor_rate_ratio(uint8_t instance, uint16_t port_number)
{
    static uint64_t s_last_timestamp_t3[NUMBER_OF_ETHERNET_PORTS] = {0};
    static uint64_t s_last_timestamp_t4[NUMBER_OF_ETHERNET_PORTS] = {0};
    uint64_t        timestamp_t3                                  = 0;
    uint64_t        timestamp_t4                                  = 0;
    uint64_t        delta_t3                                      = 0;
    uint64_t        delta_t4                                      = 0;
    float64_t       neighbor_rate_ratio                           = 0.0;

    prepare_timestamps(&s_requestor_timestamps[port_number].t3_timestamp, &timestamp_t3);
    prepare_timestamps(&s_requestor_timestamps[port_number].t4_timestamp, &timestamp_t4);

    if ((0 == s_last_timestamp_t3[port_number])  || (0 == s_last_timestamp_t4[port_number]))
    {
        s_last_timestamp_t3[port_number]    = timestamp_t3;
        s_last_timestamp_t4[port_number]    = timestamp_t4;
        neighbor_rate_ratio                 = 0.0;
    }
    else
    {
        delta_t3 = timestamp_t3 - s_last_timestamp_t3[port_number];
        delta_t4 = timestamp_t4 - s_last_timestamp_t4[port_number];

        /*Cast values to the result data type*/
        neighbor_rate_ratio = (float64_t)(delta_t3) / (float64_t)(delta_t4);
    }

    s_last_timestamp_t3[port_number] = timestamp_t3;
    s_last_timestamp_t4[port_number] = timestamp_t4;

    g_domains[instance].per_port[port_number].global_port_parameters->neighbor_rate_ratio = neighbor_rate_ratio;

    return neighbor_rate_ratio;
}
/**********************************************************************************************************************
 * End of function calculate_neighbor_rate_ratio
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_pdelay_req_tx_timer
 * Description  : Start the pdelay request tx timer for a specific ethernet port
 * Arguments    : port_number           - The port number for which the timer should be started
 * Return Value : none
 *********************************************************************************************************************/
void start_pdelay_req_tx_timer(uint16_t port_number)
{
    if (NULL != s_pdelay_req_tx_timer[port_number])
    {
        if (xTimerIsTimerActive(s_pdelay_req_tx_timer[port_number]) == pdFALSE)
        {
            if (xTimerStart(s_pdelay_req_tx_timer[port_number],0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start pdelay req tx timer on port %u", port_number);
            }
            else
            {
                g_domains[0].per_port[port_number].global_port_parameters->is_measuring_delay = true;
                update_cmlds_link_port_enable(port_number, true);
                /* USR_LOG_INFO("START PDelay req timer on port %d\n", port_number); */
            }
        }

    }
    return;
}
/**********************************************************************************************************************
 * End of function start_pdelay_req_tx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: change_pdelay_req_tx_timer_interval
 * Description  : Change the timer period to send pdelay request frames
 * Arguments    : port_number           -   The port number for which the timer interval should be changed
 *                new_log_send_interval -   The new log send interval
 * Return Value : none
 *********************************************************************************************************************/
int8_t change_pdelay_req_tx_timer_interval(uint16_t port_number, int8_t new_log_send_interval)
{
    int8_t     err = 0;

    err = change_rtos_timer_log_interval(s_pdelay_req_tx_timer[port_number],new_log_send_interval);
    if (0==err)
    {
        err = change_rtos_timer_log_interval(s_pdelay_resp_rx_timer[port_number],new_log_send_interval);
    }
    else
    {
        USR_LOG_INFO("Failed to change pdelay req tx timer interval for port %d", port_number);
    }
    if (0==err)
    {
        err = change_rtos_timer_log_interval(s_pdelay_resp_fu_rx_timer[port_number],new_log_send_interval);
    }
    else
    {
        USR_LOG_INFO("Failed to change pdelay resp rx timer interval for port %d", port_number);
    }
    if(0==err)
    {
        // USR_LOG_INFO("CHANGED pdelay req tx timer interval for port %d", port_number);
    }
    else
    {
        USR_LOG_INFO("Failed to change pdelay resp fu tx timer interval for port %d", port_number);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function change_pdelay_req_tx_timer_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_pdelay_req_tx_timer
 * Description  : Stop the pdelay req tx timer
 * Arguments    : port_number   -   The port number for which the timer should stopped
 * Return Value : none
 *********************************************************************************************************************/
void stop_pdelay_req_tx_timer(uint16_t port_number)
{
    if (NULL != s_pdelay_req_tx_timer[port_number])
    {
        if (xTimerStop(s_pdelay_req_tx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to stop pdelay req tx timer on Port %u", port_number);
        }
        else
        {
            /*USR_LOG_INFO("STOP PDelay req timer on port %d\n", port_number);*/
            g_domains[0].per_port[port_number].global_port_parameters->is_measuring_delay = false;
            stop_pdelay_response_rx_timer(port_number);
            stop_pdelay_response_fu_rx_timer(port_number);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function stop_pdelay_req_tx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_pdelay_req_tx_timer
 * Description  : Delete the pdelay req tx timer
 * Arguments    : port_number   -   The port number for which the timer should stopped
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_req_tx_timer (uint16_t port_number)
{
    if (NULL != s_pdelay_req_tx_timer[port_number])
    {
        if (xTimerDelete(s_pdelay_req_tx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_INFO("Failed to delete pdelay req tx timer");
        }
        else
        {
            /* USR_LOG_INFO("DELETE PDelay req timer on port %d\n", port_number); */
            s_pdelay_req_tx_timer[port_number] = NULL;
            g_domains[0].per_port[port_number].global_port_parameters->is_measuring_delay = false;
        }
    }
}
/**********************************************************************************************************************
 * End of function delete_pdelay_req_tx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: check_pdelay_valid
 * Description  : Check if the received pdelay is valid
 * Arguments    : rcv_port_number   -   The ingress ethernet port
 *                sequence_ie       -   The sequence id of the ingress frame
 *                p_port_identity   -   Pointer to the received port identity
 * Return Value : none
 *********************************************************************************************************************/
static uint8_t check_pdelay_valid (uint16_t rcv_port_number, uint16_t sequence_id, \
        st_port_identity_t * p_port_identity)
{
    uint8_t             valid                           = 0;
    uint8_t             sequence_id_valid               = 0;
    uint8_t             requesting_clock_identity_valid = 0;
    uint8_t             requesting_port_number_valid    = 0;
    uint16_t            requesting_port_number          = 0;
    st_clock_identity_t own_clock_identity              = {0};

    /*Correct Instance*/
    get_clock_identity(0, &own_clock_identity);
    requesting_port_number = NTOHS(p_port_identity->port_number);

    if (sequence_id == (s_pdelay_request_sequence_id[rcv_port_number] - 1))
    {
        sequence_id_valid = 1;
    }

    if (memcmp(&p_port_identity->clock_identity, &own_clock_identity,sizeof(st_clock_identity_t)) == 0)
    {
        requesting_clock_identity_valid = 1;
    }

    if ((rcv_port_number + 1) == requesting_port_number)
    {
        requesting_port_number_valid = 1;
    }

    if (sequence_id_valid && requesting_clock_identity_valid && requesting_port_number_valid)
    {
        valid = 1;
    }

    return valid;
}
/**********************************************************************************************************************
 * End of function check_pdelay_valid
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_pdelay_response_rx_timer
 * Description  : Start the pdelay response rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void start_pdelay_response_rx_timer (const uint16_t port_number)
{
    if (NULL != s_pdelay_resp_rx_timer[port_number])
    {
        if (xTimerIsTimerActive(s_pdelay_resp_rx_timer[port_number]) == pdFALSE)
        {
            if (xTimerReset(s_pdelay_resp_rx_timer[port_number],0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start pdelay resp rx timer");
            }
            else
            {
                /* USR_LOG_INFO("START PDelay resp rx timer on port %d\n", port_number); */
            }
        }

    }
    return;
}
/**********************************************************************************************************************
 * End of function start_pdelay_response_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_pdelay_response_rx_timer
 * Description  : Stop the pdelay response rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void stop_pdelay_response_rx_timer (const uint16_t port_number)
{
    if (NULL != s_pdelay_resp_rx_timer[port_number])
    {
        if (xTimerStop(s_pdelay_resp_rx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_ERROR("FAILED to stop pdelay resp rx timer");
        }
        else
        {
            // USR_LOG_INFO("STOP PDelay resp rx timer on port %d\n", port_number);
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function stop_pdelay_response_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: delete_pdelay_resp_rx_timer
 * Description  : Delete the pdelay response rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_resp_rx_timer (uint16_t port_number)
{
    if (NULL != s_pdelay_resp_rx_timer[port_number])
    {
        if (xTimerDelete(s_pdelay_resp_rx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_INFO("Failed to delete pdelay resp rx timer");
        }
        else
        {
            /* USR_LOG_INFO("DELETE PDelay resp rx timer on port %d\n", port_number); */
            s_pdelay_resp_rx_timer[port_number] = NULL;
        }
    }
}
/**********************************************************************************************************************
 * End of function stop_pdelay_response_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: pdelay_response_rx_timer_expired
 * Description  : Callback if the pdelay response rx timer expires
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void pdelay_response_rx_timer_expired(TimerHandle_t port_number)
{
    uint32_t port;
    port = (uint32_t)pvTimerGetTimerID(port_number);
    count_lost_response(port);
    return;
}
/**********************************************************************************************************************
 * End of function pdelay_response_rx_timer_expired
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: start_pdelay_response_fu_rx_timer
 * Description  : Start the pdelay response follow up rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void start_pdelay_response_fu_rx_timer (const uint16_t port_number)
{
    if (NULL != s_pdelay_resp_fu_rx_timer[port_number])
    {
        if (xTimerIsTimerActive(s_pdelay_resp_fu_rx_timer[port_number]) == pdFALSE)
        {
            if (xTimerReset(s_pdelay_resp_fu_rx_timer[port_number],0) != pdPASS)
            {
                USR_LOG_ERROR("FAILED to start pdelay resp rx timer");
            }
        }

    }
    return;
}
/**********************************************************************************************************************
 * End of function start_pdelay_response_fu_rx_timer
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: stop_pdelay_response_fu_rx_timer
 * Description  : Stop the pdelay response follow up rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void stop_pdelay_response_fu_rx_timer (const uint16_t port_number)
{
    if (NULL != s_pdelay_resp_fu_rx_timer[port_number])
    {
        if (xTimerStop(s_pdelay_resp_fu_rx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_INFO("Failed to stop pdelay resp fu rx timer");
        }
        else
        {
            // USR_LOG_INFO("STOP PDelay resp fu rx timer on port %d", port_number);
        }
    }

}
/**********************************************************************************************************************
 * End of function stop_pdelay_response_fu_rx_timer
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * Function Name: delete_pdelay_resp_fu_rx_timer
 * Description  : Delete the pdelay response follow up rx timer
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
void delete_pdelay_resp_fu_rx_timer (uint16_t port_number)
{
    if (NULL != s_pdelay_resp_fu_rx_timer[port_number])
    {
        if (xTimerDelete(s_pdelay_resp_fu_rx_timer[port_number],0) != pdPASS)
        {
            USR_LOG_INFO("Failed to delete pdelay resp rx timer");
        }
        else
        {
            /*USR_LOG_INFO("DELETE PDelay resp fu rx timer on port %d", port_number);*/
            s_pdelay_resp_fu_rx_timer[port_number] = NULL;
        }
    }
}

/**********************************************************************************************************************
 * Function Name: pdelay_response_fu_rx_timer_expired
 * Description  : Callback if the pdelay response follow up rx timer expires
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
static void pdelay_response_fu_rx_timer_expired (TimerHandle_t port_number)
{
    uint32_t port;

    port = (uint32_t)pvTimerGetTimerID(port_number);
    if (s_requestor_timestamps[port].t2_valid) // count lost response only if a valid pdelay resonse was received
    {
        count_lost_response(port);
    }


}
/**********************************************************************************************************************
 * End of function pdelay_response_fu_rx_timer_expired
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * Function Name: count_lost_response
 * Description  : Counts lost responses
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
 static void count_lost_response(uint16_t port_number)
{
    if (s_lost_responses[port_number] <= g_domains[0].per_port[port_number].global_port_parameters->allowed_lost_responses)
    {
        s_lost_responses[port_number]++;
    }
    else
    {
        USR_LOG_INFO("Port %u allowed_lost_responses exceeded",port_number+1);
        if(IS_AS_CAPABLE_ACROSS_DOMAINS==g_domains[0].per_port[port_number].global_port_parameters->as_capable_across_domains)
        {
            USR_LOG_INFO("Port %u NOT_AS_CAPABLE_ACROSS_DOMAINS ",port_number+1);
        }
        g_domains[0].per_port[port_number].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
        check_as_capable(port_number);
        update_pdelay_allowed_lost_responses_excceded_count(0, port_number);
        stop_pdelay_response_rx_timer(port_number);
        stop_pdelay_response_fu_rx_timer(port_number);
    }
}

/**********************************************************************************************************************
 * End of function count_lost_response
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: check_port_enabled
 * Description  : check whether a port is enabled on at least one instance
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : enabled_!disabled
 *********************************************************************************************************************/
static bool check_port_enabled(uint16_t port_number)
{
    uint8_t instance_idx = 0;
    bool enabled = false;
    for (instance_idx = 0; instance_idx < NUMBER_OF_INSTANCES; instance_idx++)
    {
        enabled |= g_domains[instance_idx].per_port[port_number].ptp_port_enabled;
    }
    return enabled;
}
/**********************************************************************************************************************
 * End of function check_port_enabled
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: check_as_capable
 * Description  : Check if the conditions for as capable are fulfilled
 * Arguments    : port_number   -   The ethernet port number
 * Return Value : none
 *********************************************************************************************************************/
void check_as_capable(uint16_t port_number)
{
    bool external_port_configuration    = false;
    uint8_t instance_cnt                = 0;
    uint8_t domain_number               = 0;

    for(instance_cnt = 0; instance_cnt < NUMBER_OF_INSTANCES; instance_cnt++)
    {
        if(err_successful == read_domain_number(instance_cnt, &domain_number))
        {
            read_external_port_configuration_enabled(instance_cnt,&external_port_configuration);
            if  (true==(g_domains[instance_cnt].per_port[port_number].ptp_port_enabled)&& \
                ((IS_AS_CAPABLE_ACROSS_DOMAINS == g_domains[instance_cnt].per_port[port_number].global_port_parameters->as_capable_across_domains) &&
                (((IS_NEIGHBOR_GPTP_CAPABLE == g_domains[instance_cnt].per_port[port_number].neighbor_gptp_capable) || \
                ((domain_number == 0) && \
                (s_neighbor_pdelay_req_domain_number[port_number] == 0) && \
                (s_neighbor_pdelay_req_sdoid[port_number] == 0x0100)) || \
                (true == external_port_configuration)) || (true == domain_number_administrative_set))))
            {
                g_domains[instance_cnt].per_port[port_number].as_capable = IS_AS_CAPABLE;
                USR_LOG_INFO("Inst %u, Domain 0x%X, Port %u: IS_AS_CAPABLE",instance_cnt,domain_number,port_number+1);


                read_external_port_configuration_enabled(instance_cnt, &external_port_configuration);
                if((false == external_port_configuration)&&(disabled == g_master_selection[instance_cnt].port_specific[port_number].info_is))
                {
                    announce_information_aged(instance_cnt,port_number);
                }



            }
            else
            {
                USR_LOG_INFO("Inst %u, Domain 0x%X, Port %u: NOT_AS_CAPABLE",instance_cnt,domain_number,port_number+1);
                g_domains[instance_cnt].per_port[port_number].as_capable = NOT_AS_CAPABLE;
                read_external_port_configuration_enabled(instance_cnt, &external_port_configuration);
                if(false == external_port_configuration)
                {
                    g_master_selection[instance_cnt].port_specific[port_number].info_is = disabled;
                    g_master_selection[instance_cnt].selected[port_number] = false;
                    g_master_selection[instance_cnt].reselect[port_number] = true;
                    port_state_selection(instance_cnt);

                }
            }
        }
    }
        return;
}
/**********************************************************************************************************************
 * End of function check_as_capable
 *********************************************************************************************************************/

void process_message_interval_request_pdelay(uint16_t port_number, int8_t rcv_log_pdelay_value)
{
    int8_t  initial_log_pdelay_req_interval = 0;

    switch (rcv_log_pdelay_value)
    {
        case STOP_SENDING:
        {
            stop_pdelay_req_tx_timer(port_number);
            break;
        }
        case NO_CHANGE:
        {
            break;
        }
        case SET_CURRENT_TO_INITAL:
        {
            read_initial_log_pdelay_req_interval(0, port_number, &initial_log_pdelay_req_interval);
            if (0 == change_pdelay_req_tx_timer_interval(port_number, initial_log_pdelay_req_interval))
            {
                update_current_log_pdelay_req_interval(0, port_number, initial_log_pdelay_req_interval);
                g_domains[0].per_port[port_number].global_port_parameters->current_log_pdelay_req_interval = initial_log_pdelay_req_interval;
            }
            break;
        }
        default:
        {
            if ((rcv_log_pdelay_value > -25) && (rcv_log_pdelay_value < 25) )
            {
                if (0 == change_pdelay_req_tx_timer_interval(port_number, rcv_log_pdelay_value))
                {
                    update_current_log_pdelay_req_interval(0, port_number, rcv_log_pdelay_value);
                    g_domains[0].per_port[port_number].global_port_parameters->current_log_pdelay_req_interval = rcv_log_pdelay_value;
                }
            }
            break;
        }
    }

    return;
}
/**********************************************************************************************************************
 * End of process_message_interval_request_pdelay
 *********************************************************************************************************************/
