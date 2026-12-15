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
 * File Name    : data_sets.c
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
#include "hw_adapt.h"
#include "frame_format.h"
#include "bmca.h"
#include "delay_measurement.h"
#include "sync_8021_as.h"
#include "ptp_clock_timer.h"
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define ENABLE      (true)
#define DISABLE     (false)
#define USE         (true)
#define UNUSE       (false)

#define STATISTICS_OVERFLOW (4294967295)

#define INSTANCE_1 (0)
#define INSTANCE_2 (1)

#define DEFAULT_MEAN_LINK_DELAY_THRESHOLD       (800)
#define DEFAULT_COMPUTE_MEAN_LINK_DELAY         (true)

#define DEFAULT_LOG_SYNC_INTERVAL               (-3)
#define DEFAULT_SYNC_RECEIPT_TIMEOUT            (3)
#define DEFAULT_LOG_ANNOUNCE_INTERVAL           (0)
#define DEFAULT_ANNOUNCE_RECEIPT_TIMEOUT        (3)
#define DEFAULT_LOG_PDELAY_INTERVAL             (0)
#define DEFAULT_ALLOWED_LOST_RESPONSES          (9)
#define DEFAULT_LOG_GPTP_CAPABLE_INTERVAL       (0)
#define DEFAULT_GPTP_CAPABLE_RECEIPT_TIMEOUT    (9)

#define DEFAULT_ALLOWED_FAULTS                  (9)

#define CURRENT_UTC_OFFSET                      (37)

#define DEFAULT_PRIORITY1                   (248)
#define DEFAULT_CLOCK_CLASS                 (248)
#define DEFAULT_CLOCK_ACCURACY              (254)
#define DEFAULT_OFFSET_SCALED_LOG_VARIANCE  (17258)
#define DEFAULT_PRIORITY2                   (247)
#define NOT_GM_CAPABLE                      (255)

#define DEFAULT_DELAY_MECHANISM             (common_p2p)

#define DEFAULT_EXTERNAL_PORT_CONFIGURATION (false)

#define DEFAULT_WORKING_CLOCK_DOMAIN_NUMBER             (0x20)
#define DEFAULT_WORKING_CLOCK_REDUNDANT_DOMAIN_NUMBER   (0x21)
#define DEFAULT_GLOBAL_TIME_DOMAIN_NUMBER               (0x0)
#define DEFAULT_GLOBAL_TIME_REDUNDANT_DOMAIN_NUMBER     (0x1)
/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/
/*Structure of the default data set (defaultDS)*/
typedef struct st_default_ds_t
{
    st_clock_identity_t clock_identity; /*read only*/
    uint16_t            number_ports; /*read only*/
    st_clock_quality_t  clock_quality; /*read only*/
    uint8_t             priority1; /*read write*/
    uint8_t             priority2; /*read write*/
    bool                gm_capable; /*read only*/
    int16_t             current_utc_offset; /*read only*/
    bool                current_utc_offset_valid; /*read only*/
    bool                leap59; /*read only*/
    bool                leap61; /*read only*/
    bool                time_traceable; /*read only*/
    bool                frequence_traceable; /*read only*/
    bool                ptp_timescale; /*read only*/
    e_time_source_t     time_source; /*read only*/
    uint8_t             domain_number; /*read write*/
    uint16_t            sdo_id; /*read only*/
    bool                external_port_configuration_enabled; /*read write*/
    bool                instance_enabled; /*read write*/
}st_default_ds_t;

/*Structure of the current data set (currentDS)*/
typedef struct st_current_ds_t
{
    uint16_t            steps_removed;
    time_interval_t     offset_from_master;
    scaled_ns_t         last_gm_phase_change;
    float64_t           last_gm_freq_change;
    uint16_t            gm_time_base_indicator;
    uint32_t            gm_change_count;
    uint32_t            time_of_last_gm_change_event;
    uint32_t            time_of_last_gm_phase_change_event;
    uint32_t            time_of_last_gm_freq_change_event;
}st_current_ds_t;


/*Structure of the parend data set parentDS*/
typedef struct st_parent_ds_t
{
    st_port_identity_t  parent_port_identity;
    int32_t             cumulative_rate_ratio;
    st_clock_identity_t grand_master_identity;
    st_clock_quality_t  grandmaster_clock_quality;
    uint8_t             grandmaster_priority_1;
    uint8_t             grandmaster_priority_2;
}st_parent_ds_t;

typedef struct st_port_ds_t
{
    st_port_identity_t  port_identity; /*read only*/
    e_port_state_t      port_state; /*read only*/
    bool                ptp_port_enabled; /*read write*/
    e_delay_mechanism_t delay_mechanism; /*read write*/
    bool                is_measuring_delay; /*read only*/
    bool                as_capable; /*read only*/
    time_interval_t     mean_link_delay; /*read only*/
    time_interval_t     mean_link_delay_thresh; /*read write*/
    time_interval_t     delay_asymmetry; /*read write*/
    int32_t             neighbor_rate_ratio; /*read only*/
    int8_t              initial_log_announce_interval; /*read write*/
    int8_t              current_log_announce_interval; /*read only*/
    bool                use_mgt_settable_log_announce_interval; /*read write*/
    int8_t              mgt_settable_log_announce_interval; /*read write*/
    uint8_t             announce_receipt_timeout; /*read write*/
    int8_t              initial_log_sync_interval; /*read write*/
    int8_t              current_log_sync_interval; /*read only*/
    bool                use_mgt_settable_log_sync_interval; /*read write*/
    int8_t              mgt_settable_log_sync_interval; /*read write*/
    uint8_t             sync_receipt_timeout; /*read write*/
    uint64_t            sync_receipt_timeout_time_interval; /*read only*/
    int8_t              initial_log_pdelay_req_interval; /*read write*/
    int8_t              current_log_pdelay_req_interval; /*read only*/
    bool                use_mgt_settable_log_pdelay_req_interval; /*read write*/
    int8_t              mgt_settable_log_pdelay_req_interval; /*read write*/
    int8_t              initial_log_gptp_capable_message_interval;
    int8_t              current_log_gptp_capable_message_interval;
    bool                use_mgt_settable_log_gptp_capable_message_interval;
    int8_t              mgt_settable_gptp_capable_message_interval;
    bool                initial_compute_neighbor_rate_ratio;
    bool                current_compute_neighbor_rate_ratio;
    bool                use_mgt_settable_compute_neighbor_rate_ratio;
    bool                mgt_compute_neighbor_rate_ratio;
    bool                initial_compute_mean_link_delay;
    bool                current_compute_mean_link_delay;
    bool                use_mgt_settable_compute_mean_link_delay;
    bool                mgt_settable_compute_mean_link_delay;
    uint8_t             allowed_lost_responses;
    uint8_t             allowed_faults;
    uint8_t             gptp_capable_receipt_timeout;
    uint8_t             version_number;
    bool                one_step_tx_oper;
    bool                one_step_receive;
    bool                one_step_transmit;
    bool                initial_one_step_tx_oper;
    bool                current_one_step_tx_oper;
    bool                use_mgt_settable_one_step_tx_oper;
    bool                mgt_settable_one_step_tx_oper;
    bool                sync_locked;
    /*pDelayTruncatedTimestampsArray*/
    uint8_t              minorVersionNumber;
}st_port_ds_t;

typedef struct st_port_statistics_t
{
    uint32_t rx_sync_count;
    uint32_t rx_one_step_sync_count;
    uint32_t rx_follow_up_count;
    uint32_t rx_pdelay_request_count;
    uint32_t rx_pdelay_response_count;
    uint32_t rx_pdelay_response_fu_count;
    uint32_t rx_announce_count;
    uint32_t rx_ptp_packet_discard_count;
    uint32_t sync_receipt_timeout_count;
    uint32_t announce_receipt_timeout_count;
    uint32_t pdelay_allowed_lost_responses_excceded_count;
    uint32_t tx_sync_count;
    uint32_t tx_one_step_sync_count;
    uint32_t tx_follow_up_count;
    uint32_t tx_pdelay_request_count;
    uint32_t tx_pdelay_response_count;
    uint32_t tx_pdelay_response_fu_count;
    uint32_t tx_announce_count;
}st_port_statistics_t;
/*Structure of the external port configuration port parameter data set (externalPortConfigurationPortDS)*/
typedef struct st_ext_port_configuration_port_ds_t
{
    e_port_state_t desired_state;
}st_ext_port_configuration_port_ds_t;
/*Structure of the cmlds default data set (cmldsDefaultDS)*/
typedef struct st_cmlds_default_ds_t
{
    st_clock_identity_t clock_identity;
    uint16_t            number_link_ports;
}st_cmlds_default_ds_t;

/*Strucutre of the cmlds link port data set (cmldsLinkPortDS) - Only the variable cmlds_link_port_enabled is
  implemented. All other values are also part of the port data set (port_ds)*/
typedef struct st_cmlds_link_port_ds_t
{
    /* port_identity; */
    bool cmlds_link_port_enabled;
    /* is_measuring_delay */
    /* as_capable_across_domains */
    /* mean_link_delay */
    /* mean_link_delay_threshold */
    /* delay_asymmetry */
    /* neighbor_rate_ratio */
    /* initial_log_pdelay_req_interval*/
    /* current_log_pdelay_req_interval*/
    /* use_mgt_settable_log_pdelay_req_interval*/
    /* mgt_settable_log_pdelay_req_interval*/
    /* initial_compute_neighbor_rate_ratio*/
    /* current_compute_neighbor_rate_ratio*/
    /* use_mgt_settable_compute_neighbor_rate_ratio*/
    /* mgt_settable_compute_neighbor_rate_ratio*/
    /* initial_compute_mean_link_delay*/
    /* current_compute_mean_link_delay*/
    /* use_mgt_settable_compute_mean_link_delay*/
    /* mgt_settable_compute_mean_link_delay*/
    /* allowed_lost_responses*/
    /* allowed_faults*/
    /* version_number*/
    /* pdelay_truncated_timestamp_array*/
    /*  inor_version_number*/
}st_cmlds_link_port_ds_t;

typedef struct st_cmlds_link_port_statistics_ds_t
{
    uint32_t rx_pdelay_request_count;
    uint32_t rx_pdelay_response_count;
    uint32_t rx_pdelay_respose_fu_count;
    uint32_t rx_ptp_packet_discard_count;
    uint32_t pdelay_allowed_lost_responses_exceeded_count;
    uint32_t tx_pdelay_request_count;
    uint32_t tx_pdelay_response_count;
    uint32_t tx_pdelay_response_fu_count;
} st_cmlds_link_port_statistics_ds_t;

/* Structure of the IEEE 802.1ASdm ammendment PTP Instance Synchronization Parameter Data Set
(ptpInstanceSyncDS) for sync status configuration and information */
typedef struct st_ptp_instance_sync_ds_t
{
    bool        is_synced;                              /* read only */
    uint64_t    offset_from_time_transmitter_max;       /* read write */
    uint32_t    rx_sync_count_time_receiver_p_thresh;   /* read write */
    uint32_t    offset_max_exceeded_count_thresh;       /* read write */
    uint32_t    offset_max_met_count_thresh;            /* read write */
} st_ptp_instance_sync_ds_t;

/*Enum for the configuration changes*/
typedef enum e_configuration_change_index_t
{
    index_instance_enable = 0,
    index_priority1,
    index_priority2,
    index_domain_number,
    index_external_port_configuration,
    index_enable_ptp_port,
    index_delay_mechanism,
    index_mean_link_delay_threshold,
    index_initial_log_announce_interval,
    index_use_mgt_settable_log_announce_interval,
    index_mgt_settable_log_announce_interval,
    index_announce_receipt_timeout,
    index_initial_log_sync_interval,
    index_use_mgt_settable_log_sync_interval,
    index_mgt_settable_log_sync_interval,
    index_sync_receipt_timeout,
    index_initial_log_pdelay_req_interval,
    index_use_mgt_settable_pdelay_req_interval,
    index_mgt_settable_pdelay_req_interval,
    index_initial_log_gptp_capable_message_interval,
    index_use_mgt_settable_log_gptp_capable_message_interval,
    index_mgt_settable_log_gptp_capable_message_interval,
    index_allowed_lost_responses,
    index_allowed_faults,
    index_desired_port_state
}e_configuration_change_index_t;

/*Structure for configuration parameters*/
typedef struct st_configuration_parameters_t
{
    uint8_t             instance;
    uint8_t             priority;
    uint8_t             domain_number;
    uint8_t             timeout_value;
    uint8_t             limit;
    uint16_t            port_number;
    bool                enable_disable;
    int8_t              log_message_interval;
    e_port_state_t      port_state;
    e_delay_mechanism_t delay_mechanism;
    uint32_t     mean_link_delay_thresh;
}st_configuration_parameters_t;

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/
extern st_domain_information_t              g_domains[NUMBER_OF_INSTANCES];
extern st_master_selection_information_t    g_master_selection[NUMBER_OF_INSTANCES];
extern st_ptp_clock_timer_t                 g_ptp_clock_timer[NUMBER_OF_INSTANCES];
extern uint8_t                              g_sync_state[NUMBER_OF_INSTANCES];
extern bool                                 domain_number_administrative_set;

/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/
static st_default_ds_t                      s_default_ds[NUMBER_OF_INSTANCES];
static st_current_ds_t                      s_current_ds[NUMBER_OF_INSTANCES];
static st_parent_ds_t                       s_parent_ds[NUMBER_OF_INSTANCES];
static st_port_ds_t                         s_port_ds[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS];
static st_port_statistics_t                 s_port_statistics_ds[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS];
static st_ext_port_configuration_port_ds_t \
                s_external_port_configuration_ds[NUMBER_OF_INSTANCES][NUMBER_OF_ETHERNET_PORTS];
static st_cmlds_default_ds_t                s_cmlds_default_ds;
static st_cmlds_link_port_ds_t              s_cmlds_link_port_ds[NUMBER_OF_ETHERNET_PORTS];
static st_cmlds_link_port_statistics_ds_t   s_cmlds_link_port_statistics_ds[NUMBER_OF_ETHERNET_PORTS];
static st_ptp_instance_sync_ds_t            s_ptp_instance_sync_ds[NUMBER_OF_INSTANCES];

static void     process_configuration_change (e_configuration_change_index_t index, \
                        st_configuration_parameters_t * p_config_param);
static void     initialize_default_data_set (uint8_t instance);
static void     initialize_current_data_set (uint8_t instance);
static void     initialize_parent_data_set (uint8_t instance);
static void     initialize_port_data_set (uint8_t instance);
static void     initialize_port_statistics (uint8_t instance);
static void     initialize_external_port_configuration_ds (uint8_t instance);
static void     initialize_cmlds_default_ds (void);
static void     initialize_cmlds_link_port_ds (void);
static void     initialize_cmlds_link_port_statistics_ds (void);
static void     initialize_ptp_instance_sync_ds (uint8_t instance);
static void     update_sync_role_external_port_configuration (st_configuration_parameters_t * p_config_param);
static uint8_t  check_for_slave_port (uint8_t instance);

/**********************************************************************************************************************
 * Function Name: process_configuration_change
 * Description  : Process an incoming configuration change
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static void process_configuration_change(e_configuration_change_index_t index, \
        st_configuration_parameters_t * p_config_param)
{
    switch (index)
    {
        case index_instance_enable:
        {
            g_domains[p_config_param->instance].instance_enable = p_config_param->enable_disable;
            map_instance_to_hardware_clock_timer();
            if (false == p_config_param->enable_disable)
            {
                disable_ptp_instance(p_config_param->instance);
            }
            if (true == p_config_param->enable_disable)
            {
                enable_ptp_instance(p_config_param->instance);
            }
            break;
        }
        case index_priority1:
        {
            g_master_selection[p_config_param->instance].system_priority.system_identity.priority1 = \
                p_config_param->priority;

            port_state_selection(p_config_param->instance);
            break;
        }
        case index_priority2:
        {
            g_master_selection[p_config_param->instance].system_priority.system_identity.priority2 = \
                p_config_param->priority;
            port_state_selection(p_config_param->instance);
            break;
        }
        case index_domain_number:
        {
            s_default_ds[p_config_param->instance].domain_number = p_config_param->domain_number;

            for (int port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
            {
                //USR_LOG_INFO("b");
                g_domains[p_config_param->instance].per_port[port_cnt].global_port_parameters->as_capable_across_domains = NOT_AS_CAPABLE_ACROSS_DOMAINS;
                g_domains[p_config_param->instance].per_port[port_cnt].as_capable = NOT_AS_CAPABLE;
            }

            if (0 != p_config_param->domain_number)
            {
                domain_number_administrative_set = true;
                for (int port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
                {
                    stop_gptp_capable_tx_timer(p_config_param->instance, port_cnt);
                }
            }
            else
            {
                domain_number_administrative_set = false;
                for (int port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
                {
                    start_gptp_capable_tx_timer(p_config_param->instance,port_cnt);
                    start_pdelay_req_tx_timer(port_cnt);
                }
            }
            break;
        }
        case index_external_port_configuration:
        {
            g_master_selection[p_config_param->instance].external_port_configuration_enabled = \
                    p_config_param->enable_disable;
            reset_sync_stack(p_config_param->instance, p_config_param->enable_disable, p_config_param->domain_number);
            break;
        }
        case index_enable_ptp_port:
        {
            bool external_port_configuration_enabled = false;
            g_domains[p_config_param->instance].per_port[p_config_param->port_number].ptp_port_enabled = \
            p_config_param->enable_disable;
            if (false == p_config_param->enable_disable)
            {
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].as_capable = false;
                stop_gptp_capable_tx_timer(p_config_param->instance,p_config_param->port_number);
                delete_gptp_capable_rx_timeout_timer(p_config_param->instance,p_config_param->port_number);
                if (SYNC_MASTER == g_sync_state[p_config_param->instance])
                {
                    stop_tx_sync_timer(p_config_param->instance, p_config_param->port_number);
                    stop_tx_announce_timer(p_config_param->instance, p_config_param->port_number);
                }
                read_external_port_configuration_enabled(p_config_param->instance, &external_port_configuration_enabled);
                if(false == external_port_configuration_enabled)
                {
                    if (g_domains[p_config_param->instance].selected_state[p_config_param->port_number] == slave_port)
                    {
                        delete_sync_timeout_timer(p_config_param->instance);
                        stop_announce_rx_timeout_timer(p_config_param->instance,p_config_param->port_number);
                    }
                    g_master_selection[p_config_param->instance].port_specific[p_config_param->port_number].info_is = disabled;
                    g_master_selection[p_config_param->instance].selected[p_config_param->port_number] = false;
                    g_master_selection[p_config_param->instance].reselect[p_config_param->port_number] = true;
                    port_state_selection(p_config_param->instance);
                }
            }
            else if (INSTANCE_ACTIVE == is_instance_active(p_config_param->instance))
            {
                start_gptp_capable_tx_timer(p_config_param->instance,p_config_param->port_number);
            }
            break;
        }
        case index_delay_mechanism:
        {
            if (common_p2p == p_config_param->delay_mechanism)
            {
                update_cmlds_link_port_enable(p_config_param->port_number, true);
            }
            if (p2p == p_config_param->delay_mechanism)
            {
                update_cmlds_link_port_enable(p_config_param->port_number, false);
            }
            break;
        }
        case index_mean_link_delay_threshold:
        {
            g_domains[p_config_param->instance].per_port[p_config_param->port_number].global_port_parameters->mean_link_delay_threshold = \
                p_config_param->mean_link_delay_thresh;
            break;
        }
        case index_initial_log_announce_interval:
        {
            g_master_selection[p_config_param->instance].port_specific[p_config_param->port_number].initial_log_announce_interval = \
                    p_config_param->log_message_interval;
            break;
        }
        case index_use_mgt_settable_log_announce_interval:
        {
            if (USE == p_config_param->enable_disable)
            {
                g_master_selection[p_config_param->instance].port_specific[p_config_param->port_number].current_log_announce_interval = \
                        s_port_ds[p_config_param->instance][p_config_param->port_number].\
                        mgt_settable_log_announce_interval;
            }
            if (UNUSE == p_config_param->enable_disable)
            {
                g_master_selection[p_config_param->instance].port_specific->current_log_announce_interval = g_master_selection[p_config_param->instance].\
                        port_specific->initial_log_announce_interval;
                s_port_ds[p_config_param->instance][p_config_param->port_number].mgt_settable_log_announce_interval = \
                        g_master_selection[p_config_param->instance].port_specific->current_log_announce_interval;
            }
            change_tx_announce_timer_interval(p_config_param->instance, p_config_param->port_number,g_master_selection[p_config_param->port_number].\
                    port_specific[p_config_param->port_number].current_log_announce_interval);
            break;
        }
        case index_mgt_settable_log_announce_interval:
        {
            bool use_mgt_settable_log_announce_interval = false;
            read_use_mgt_settable_log_announce_interval(p_config_param->instance,p_config_param->port_number,&use_mgt_settable_log_announce_interval);
            if(USE == use_mgt_settable_log_announce_interval)
            {
                if(0==change_tx_announce_timer_interval(p_config_param->instance,p_config_param->port_number,p_config_param->log_message_interval))
                {
                    g_master_selection[p_config_param->instance].port_specific[p_config_param->port_number].current_log_announce_interval = p_config_param->log_message_interval;
                }
            }
            break;
        }
        case index_announce_receipt_timeout:
        {
            //Nothing to do here, since the announce receipt time interval is only computed in the SUPERIOR_MASTER_PORT_STATE of the port_announce_statemachine
            break;
        }
        case index_initial_log_sync_interval:
        {
            g_domains[p_config_param->instance].per_port[p_config_param->port_number].inital_log_sync_interval = \
                    p_config_param->log_message_interval;
            break;
        }
        case index_use_mgt_settable_log_sync_interval:
        {
            if (USE == p_config_param->enable_disable)
            {
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_sync_interval = \
                        s_port_ds[p_config_param->instance][p_config_param->port_number].mgt_settable_log_sync_interval;
            }
            if (UNUSE == p_config_param->enable_disable)
            {
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_sync_interval = \
                        g_domains[p_config_param->instance].per_port[p_config_param->port_number].\
                        inital_log_sync_interval;
                s_port_ds[p_config_param->instance][p_config_param->port_number].mgt_settable_log_sync_interval = \
                        g_domains[p_config_param->instance].per_port[p_config_param->port_number].\
                        current_log_sync_interval;
            }

            change_tx_sync_timer_interval(p_config_param->instance, p_config_param->port_number, g_domains[p_config_param->instance].\
                    per_port[p_config_param->port_number].current_log_sync_interval);
            break;
        }
        case index_mgt_settable_log_sync_interval:
        {
            bool use_mgt_settable_log_announce_interval = false;
            read_use_mgt_settable_log_sync_interval(p_config_param->instance,p_config_param->port_number,&use_mgt_settable_log_announce_interval);
            if (USE == use_mgt_settable_log_announce_interval)
            {
                if(0==change_tx_sync_timer_interval(p_config_param->instance,p_config_param->port_number,p_config_param->log_message_interval))
                {
                    g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_sync_interval = p_config_param->log_message_interval;
                }
            }
            break;
        }
        case index_sync_receipt_timeout:
        {
            change_sync_timeout_timer_interval(p_config_param->instance,p_config_param->port_number);
            break;
        }
        case index_initial_log_pdelay_req_interval:
        {
            g_domains[0].per_port[p_config_param->port_number].\
                    global_port_parameters->initial_log_pdelay_req_interval = p_config_param->log_message_interval;
            break;
        }
        case index_use_mgt_settable_pdelay_req_interval:
        {
            if (USE == p_config_param->enable_disable)
            {
                g_domains[0].per_port[p_config_param->port_number].\
                        global_port_parameters->current_log_pdelay_req_interval = \
                        s_port_ds[p_config_param->instance][p_config_param->port_number].\
                        mgt_settable_log_pdelay_req_interval;
            }
            if (UNUSE == p_config_param->enable_disable)
            {
                g_domains[0].per_port[p_config_param->port_number].\
                        global_port_parameters->current_log_pdelay_req_interval = \
                        g_domains[0].per_port[p_config_param->port_number].\
                        global_port_parameters->initial_log_pdelay_req_interval;
                s_port_ds[0][p_config_param->port_number].\
                        mgt_settable_log_pdelay_req_interval = g_domains[0].\
                        per_port[p_config_param->port_number].global_port_parameters->current_log_pdelay_req_interval;
            }
            change_pdelay_req_tx_timer_interval(p_config_param->port_number, g_domains[0].\
                    per_port[p_config_param->port_number].global_port_parameters->current_log_pdelay_req_interval);
            break;
        }
        case index_mgt_settable_pdelay_req_interval:
        {
            bool use_mgt_settable_log_pdelay_req_interval = false;
            read_use_mgt_settable_log_pdelay_req_interval(0,p_config_param->port_number,&use_mgt_settable_log_pdelay_req_interval);
            if(USE==use_mgt_settable_log_pdelay_req_interval)
            {
                if(0==change_pdelay_req_tx_timer_interval(p_config_param->port_number,p_config_param->log_message_interval));
                g_domains[0].per_port[p_config_param->port_number].global_port_parameters->current_log_pdelay_req_interval = p_config_param->log_message_interval;
            }
            break;
        }
        case index_initial_log_gptp_capable_message_interval:
        {
            g_domains[p_config_param->instance].per_port[p_config_param->port_number].initial_log_gptp_capable_message_interval = \
            p_config_param->log_message_interval;
            break;
        }
        case index_use_mgt_settable_log_gptp_capable_message_interval:
        {
            if(USE == p_config_param->enable_disable)
            {
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_gptp_capable_message_interval =\
                    s_port_ds[p_config_param->instance][p_config_param->port_number].mgt_settable_gptp_capable_message_interval;
            }
            if(UNUSE == p_config_param->enable_disable)
            {
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_gptp_capable_message_interval =\
                    s_port_ds[p_config_param->instance][p_config_param->port_number].initial_log_gptp_capable_message_interval;
            }
            change_gptp_capable_tx_timer(p_config_param->instance,p_config_param->port_number,\
                g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_gptp_capable_message_interval);
            break;
        }
        case index_mgt_settable_log_gptp_capable_message_interval:
        {
            bool use_unuse = false;
            read_use_mgt_settable_log_gptp_capable_message_interval(p_config_param->instance,p_config_param->port_number,&use_unuse);
            if(USE == use_unuse)
            {
                if(0==change_gptp_capable_tx_timer(p_config_param->instance,p_config_param->port_number,p_config_param->log_message_interval))
                {
                    g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_gptp_capable_message_interval =\
                        p_config_param->log_message_interval;
                }
            }
            break;
        }
        case index_allowed_lost_responses:
        {
            g_domains[0].per_port[p_config_param->port_number].global_port_parameters->allowed_lost_responses = p_config_param->limit;

            break;
        }
        case index_allowed_faults:
        {
            g_domains[0].per_port[p_config_param->port_number].global_port_parameters->allowed_faults = p_config_param->limit;
            break;
        }
        case index_desired_port_state:
        {
            g_domains[p_config_param->instance].selected_state[p_config_param->port_number] = \
                    p_config_param->port_state;
                    update_sync_role_external_port_configuration(p_config_param);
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
 * Function Name: initialize_default_data_set
 * Description  : Initializ the default data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_default_data_set(uint8_t instance)
{

        /*ToDo: Add function to set clock identifier depending on the domain number*/
        /*Correct Instance*/
        get_clock_identity(instance, &s_default_ds[instance].clock_identity);
        s_default_ds[instance].number_ports                             = NUMBER_OF_ETHERNET_PORTS;
        s_default_ds[instance].clock_quality.clock_class                = DEFAULT_CLOCK_CLASS;
        s_default_ds[instance].clock_quality.clock_accuracy             = DEFAULT_CLOCK_ACCURACY;
        s_default_ds[instance].clock_quality.offset_scaled_log_variance = DEFAULT_OFFSET_SCALED_LOG_VARIANCE;
        s_default_ds[instance].priority1                                = DEFAULT_PRIORITY1;
        s_default_ds[instance].priority2                                = DEFAULT_PRIORITY2;
        if ((s_default_ds[instance].priority1 < NOT_GM_CAPABLE)) // 10.1.3 IEEE 802.1AS-2020
        {
            s_default_ds[instance].gm_capable                           = true;
        }
        else
        {
            s_default_ds[instance].gm_capable                           = false;
            s_default_ds[instance].clock_quality.clock_class            = NOT_GM_CAPABLE;
        }
        s_default_ds[instance].current_utc_offset                       = CURRENT_UTC_OFFSET;
        s_default_ds[instance].current_utc_offset_valid                 = false;
        s_default_ds[instance].leap59                                   = false;
        s_default_ds[instance].leap61                                   = false;
        s_default_ds[instance].time_traceable                           = false;
        s_default_ds[instance].frequence_traceable                      = false;
        s_default_ds[instance].ptp_timescale                            = false;
        s_default_ds[instance].time_source                              = internal_oscillator;
        s_default_ds[instance].sdo_id                                   = SDOID_GPTP;
        s_default_ds[instance].external_port_configuration_enabled      = DEFAULT_EXTERNAL_PORT_CONFIGURATION;
        s_default_ds[instance].instance_enabled                         = true;

        switch(instance)
        {
            case WORKING_CLOCK_INSTANCE:
            {
                s_default_ds[instance].domain_number                     = DEFAULT_WORKING_CLOCK_DOMAIN_NUMBER;
                break;
            }

            case WORKING_CLOCK_REDUNDANT_INSTANCE:
            {
                s_default_ds[instance].domain_number                     = DEFAULT_WORKING_CLOCK_REDUNDANT_DOMAIN_NUMBER;
                break;
            }

            case GLOBAL_TIME_INSTANCE:
            {
                s_default_ds[instance].domain_number                     = DEFAULT_GLOBAL_TIME_DOMAIN_NUMBER;
                break;
            }

            case GLOBAL_TIME_REDUNDANT_INSTANCE:
            {
                s_default_ds[instance].domain_number                     = DEFAULT_GLOBAL_TIME_REDUNDANT_DOMAIN_NUMBER;
                break;
            }

            case 4:
            {
                s_default_ds[instance].domain_number                     = 0x30;
                break;
            }

            case 5:
            {
                s_default_ds[instance].domain_number                     = 0x31;
                break;
            }

            case 6:
            {
                s_default_ds[instance].domain_number                     = 0x32;
                break;
            }

            case 7:
            {
                s_default_ds[instance].domain_number                     = 0x33;
                break;
            }

            case 8:
            {
                s_default_ds[instance].domain_number                     = 0x34;
                break;
            }

            case 9:
            {
                s_default_ds[instance].domain_number                     = 0x35;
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
 * End of function initialize_default_data_set
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_default_data_set
 * Description  : Initializ the default data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_current_data_set(uint8_t instance)
{

    s_current_ds[instance].steps_removed                                  = 0;
    s_current_ds[instance].offset_from_master                             = 0;
    s_current_ds[instance].last_gm_phase_change.nanoseconds_msb           = 0;
    s_current_ds[instance].last_gm_phase_change.nanoseconds_lsb           = 0;
    s_current_ds[instance].last_gm_phase_change.fractional_nanoseconds    = 0;
    s_current_ds[instance].last_gm_freq_change                            = 0;
    s_current_ds[instance].gm_time_base_indicator                         = 0;
    s_current_ds[instance].time_of_last_gm_change_event                   = 0;
    s_current_ds[instance].time_of_last_gm_phase_change_event             = 0;
    s_current_ds[instance].time_of_last_gm_freq_change_event              = 0;
    return;
}

/**********************************************************************************************************************
 * Function Name: initialize_parent_ds
 * Description  : Initializ the parent data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_parent_data_set(uint8_t instance)
{

     memcpy(&s_parent_ds[instance].parent_port_identity.clock_identity, &s_default_ds[instance].\
            clock_identity, sizeof(st_clock_identity_t));
    s_parent_ds[instance].parent_port_identity.port_number = 0;
    memcpy(&s_parent_ds[instance].grand_master_identity, &s_default_ds[instance].clock_identity, \
            sizeof(st_clock_identity_t));
    memcpy(&s_parent_ds[instance].grandmaster_clock_quality, &s_default_ds[instance].clock_quality, \
            sizeof(st_clock_quality_t));
    s_parent_ds[instance].grandmaster_priority_1 = s_default_ds->priority1;
    s_parent_ds[instance].grandmaster_priority_2 = s_default_ds->priority2;
    return;
}

/**********************************************************************************************************************
 * Function Name: initialize_port_data_set
 * Description  : Initializ the port data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_port_data_set(uint8_t instance)
{
    uint8_t domain_number = 0;
    read_domain_number(instance,&domain_number);
    for (uint8_t port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
    {
        get_clock_identity(instance, &s_port_ds[instance][port_cnt].port_identity.clock_identity);
        s_port_ds[instance][port_cnt].port_identity.port_number                                   = port_cnt + 1;
        s_port_ds[instance][port_cnt].port_state                                                  = disabled_port;
        s_port_ds[instance][port_cnt].ptp_port_enabled                                            = true;
        s_port_ds[instance][port_cnt].delay_mechanism                                             = \
            DEFAULT_DELAY_MECHANISM;
        s_port_ds[instance][port_cnt].is_measuring_delay                                          = false;
        s_port_ds[instance][port_cnt].as_capable                                                  = false;
        s_port_ds[instance][port_cnt].mean_link_delay                                             = 0;
        s_port_ds[instance][port_cnt].mean_link_delay_thresh                                      = \
            DEFAULT_MEAN_LINK_DELAY_THRESHOLD;
        s_port_ds[instance][port_cnt].delay_asymmetry                                             = 0;
        s_port_ds[instance][port_cnt].neighbor_rate_ratio                                         = 0;
        s_port_ds[instance][port_cnt].initial_log_announce_interval                               = \
            DEFAULT_LOG_ANNOUNCE_INTERVAL;
        s_port_ds[instance][port_cnt].current_log_announce_interval                               = \
            DEFAULT_LOG_ANNOUNCE_INTERVAL;
        s_port_ds[instance][port_cnt].mgt_settable_log_announce_interval                          = \
            DEFAULT_LOG_ANNOUNCE_INTERVAL;
        s_port_ds[instance][port_cnt].announce_receipt_timeout                                    = \
             DEFAULT_ANNOUNCE_RECEIPT_TIMEOUT;
        s_port_ds[instance][port_cnt].initial_log_sync_interval                                   = \
            DEFAULT_LOG_SYNC_INTERVAL;
        s_port_ds[instance][port_cnt].current_log_sync_interval                                   = \
            DEFAULT_LOG_SYNC_INTERVAL;
        s_port_ds[instance][port_cnt].mgt_settable_log_sync_interval                              = \
            DEFAULT_LOG_SYNC_INTERVAL;
        s_port_ds[instance][port_cnt].sync_receipt_timeout                                        = \
            DEFAULT_SYNC_RECEIPT_TIMEOUT;
        s_port_ds[instance][port_cnt].sync_receipt_timeout_time_interval                          = 0;
        s_port_ds[instance][port_cnt].initial_log_pdelay_req_interval                             = \
            DEFAULT_LOG_PDELAY_INTERVAL;
        s_port_ds[instance][port_cnt].current_log_pdelay_req_interval                             = \
            DEFAULT_LOG_PDELAY_INTERVAL;
        s_port_ds[instance][port_cnt].use_mgt_settable_log_pdelay_req_interval                    = false;
        s_port_ds[instance][port_cnt].mgt_settable_log_pdelay_req_interval                        = 0;
        s_port_ds[instance][port_cnt].initial_log_gptp_capable_message_interval                   = \
            DEFAULT_LOG_GPTP_CAPABLE_INTERVAL;
        s_port_ds[instance][port_cnt].current_log_gptp_capable_message_interval                   = \
            DEFAULT_LOG_GPTP_CAPABLE_INTERVAL;
        s_port_ds[instance][port_cnt].use_mgt_settable_log_gptp_capable_message_interval          = false;
        s_port_ds[instance][port_cnt].mgt_settable_gptp_capable_message_interval                  = \
            DEFAULT_LOG_GPTP_CAPABLE_INTERVAL;
        s_port_ds[instance][port_cnt].initial_compute_neighbor_rate_ratio                         = true;
        s_port_ds[instance][port_cnt].current_compute_neighbor_rate_ratio                         = false;
        s_port_ds[instance][port_cnt].use_mgt_settable_compute_neighbor_rate_ratio                = false;
        s_port_ds[instance][port_cnt].use_mgt_settable_compute_neighbor_rate_ratio                = false;
        s_port_ds[instance][port_cnt].initial_compute_mean_link_delay                             = \
            DEFAULT_COMPUTE_MEAN_LINK_DELAY;
        s_port_ds[instance][port_cnt].current_compute_mean_link_delay                             = false;
        s_port_ds[instance][port_cnt].use_mgt_settable_compute_mean_link_delay                    = false;
        s_port_ds[instance][port_cnt].mgt_settable_compute_mean_link_delay                        = false;
        s_port_ds[instance][port_cnt].allowed_lost_responses                                      = \
            DEFAULT_ALLOWED_LOST_RESPONSES;
        s_port_ds[instance][port_cnt].allowed_faults                                              = \
            DEFAULT_ALLOWED_FAULTS;
        s_port_ds[instance][port_cnt].gptp_capable_receipt_timeout                                = \
            DEFAULT_GPTP_CAPABLE_RECEIPT_TIMEOUT;
        s_port_ds[instance][port_cnt].version_number                                              = VERSION_PTPV2;
        s_port_ds[instance][port_cnt].one_step_tx_oper                                            = false;
        s_port_ds[instance][port_cnt].one_step_receive                                            = false;
        s_port_ds[instance][port_cnt].one_step_transmit                                           = false;
        s_port_ds[instance][port_cnt].initial_one_step_tx_oper                                    = false;
        s_port_ds[instance][port_cnt].current_one_step_tx_oper                                    = false;
        s_port_ds[instance][port_cnt].use_mgt_settable_one_step_tx_oper                           = false;
        s_port_ds[instance][port_cnt].mgt_settable_one_step_tx_oper                               = false;
        s_port_ds[instance][port_cnt].sync_locked                                                 = true;
        /*pDelayTruncatedTimestampsArray*/
        s_port_ds[instance][port_cnt].minorVersionNumber                                          = \
            MINOR_VERSION_PTP;
        // Set use_mgt_settable in accordance to 14.8.14 and 14.8.19
        if (0==domain_number)
        {
            s_port_ds[instance][port_cnt].use_mgt_settable_log_sync_interval                      = false;
            s_port_ds[instance][port_cnt].use_mgt_settable_log_announce_interval                  = false;
        }
        else
        {
            s_port_ds[instance][port_cnt].use_mgt_settable_log_sync_interval                      = true;
            s_port_ds[instance][port_cnt].use_mgt_settable_log_announce_interval                  = true;
        }
    }
    return;
}
/**********************************************************************************************************************
 * End of function initialize_port_data_set
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_port_statistics
 * Description  : Initializ the port statistics data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_port_statistics(uint8_t instance)
{

    for (uint8_t port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
    {
        memset(&s_port_statistics_ds[instance][port_count],0,sizeof(st_port_statistics_t));
    }


    return;
}
/**********************************************************************************************************************
 * End of function initialize_port_statistics
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_external_port_configuration_ds
 * Description  : Initializ the external port configuration data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_external_port_configuration_ds(uint8_t instance)
{

    for (uint8_t port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
    {
        s_external_port_configuration_ds[instance][port_cnt].desired_state = passive_port;
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_external_port_configuration_ds
 *********************************************************************************************************************/

static void initialize_cmlds_default_ds(void)
{

    memcpy(&s_cmlds_default_ds.clock_identity, &s_default_ds[0].clock_identity, sizeof(st_clock_identity_t));
    s_cmlds_default_ds.number_link_ports = NUMBER_OF_ETHERNET_PORTS;

    return;
}

/**********************************************************************************************************************
 * Function Name: initialize_cmlds_link_port_ds
 * Description  : Initializ the cmlds link port data set structures
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_cmlds_link_port_ds(void)
{
    for (uint8_t port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
    {
        s_cmlds_link_port_ds[port_cnt].cmlds_link_port_enabled = true;
    }

    return;
}
/**********************************************************************************************************************
 * End of function initialize_cmlds_link_port_ds
 *********************************************************************************************************************/

static void initialize_cmlds_link_port_statistics_ds(void)
{
    for (uint8_t port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
    {
        memset(&s_cmlds_link_port_statistics_ds, 0, sizeof(st_cmlds_link_port_statistics_ds_t));
    }
    return;
}

/**********************************************************************************************************************
 * Function Name: initialize_port_statistics
 * Description  : Initializ the port statistics data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
static void initialize_ptp_instance_sync_ds(uint8_t instance)
{
    s_ptp_instance_sync_ds[instance].is_synced = false;
    s_ptp_instance_sync_ds[instance].offset_from_time_transmitter_max = 0;
    s_ptp_instance_sync_ds[instance].rx_sync_count_time_receiver_p_thresh = 0;
    s_ptp_instance_sync_ds[instance].offset_max_exceeded_count_thresh = 0;
    s_ptp_instance_sync_ds[instance].offset_max_met_count_thresh = 0;

    return;
}

/**********************************************************************************************************************
 * Function Name: initialize_data_sets
 * Description  : Initializ the data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_data_sets(uint8_t instance)
{
    initialize_default_data_set(instance);
    initialize_current_data_set(instance);
    initialize_parent_data_set(instance);
    initialize_port_data_set(instance);
    initialize_port_statistics(instance);
    initialize_external_port_configuration_ds(instance);
    initialize_cmlds_default_ds();
    initialize_cmlds_link_port_ds();
    initialize_cmlds_link_port_statistics_ds();
    initialize_ptp_instance_sync_ds(instance);
}

/**********************************************************************************************************************
 * End of function initialize_data_sets
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_sync_role_external_port_configuration
 * Description  : Update the sync role when external port coniguration is used
 * Arguments    : p_config_param    -   Parameters to setup the sync role
 * Return Value : None
 *********************************************************************************************************************/
static void update_sync_role_external_port_configuration(st_configuration_parameters_t * p_config_param)
{
    if (p_config_param->port_state == slave_port)
    {
        if (g_sync_state[p_config_param->instance] == SYNC_MASTER)
        {
            for (uint8_t port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS; port_count++)
            {
                if (g_domains[p_config_param->instance].selected_state[port_count] == master_port)
                {
                    stop_tx_sync_timer(p_config_param->instance, port_count);
                }
            }
        }
        g_sync_state[p_config_param->instance] = SYNC_SLAVE;
        if ((p_config_param->instance == WORKING_CLOCK_REDUNDANT_INSTANCE) && (true == g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation))
        {
            g_ptp_clock_timer[p_config_param->instance].in_operation = false;
        }
        else
        {
            g_ptp_clock_timer[p_config_param->instance].in_operation = true;
        }
        initialize_sync_timeout_timer(p_config_param->instance, p_config_param->port_number, \
            g_domains[p_config_param->instance].per_port[p_config_param->port_number].current_log_sync_interval);
        start_sync_timeout_timer(p_config_param->instance);
    }
    if (p_config_param->port_state == master_port)
    {
        if (!check_for_slave_port(p_config_param->instance))
        {
            g_sync_state[p_config_param->instance] = SYNC_MASTER;
            if ((p_config_param->instance == WORKING_CLOCK_REDUNDANT_INSTANCE) && (true == g_ptp_clock_timer[WORKING_CLOCK_INSTANCE].in_operation))
            {
                g_ptp_clock_timer[p_config_param->instance].in_operation = false;
            }
            else
            {
                g_ptp_clock_timer[p_config_param->instance].in_operation = true;
            }
            start_tx_sync_timer(p_config_param->instance, p_config_param->port_number);
            start_tx_announce_timer(p_config_param->instance, p_config_param->port_number);
        }

    }

    map_instance_to_hardware_clock_timer();

    return;
}
/**********************************************************************************************************************
 * End of function update_sync_role_external_port_configuration
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: check_for_slave_port
 * Description  : Check if a slave port is configured when external port configration is used
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
static uint8_t check_for_slave_port(uint8_t instance)
{
    uint8_t is_slave_port = 0;

    for (uint8_t port_count = 0; port_count < NUMBER_OF_ETHERNET_PORTS;port_count++)
    {
        if (g_domains[instance].selected_state[port_count] == slave_port)
        {
            is_slave_port = 1;
        }
    }

    return is_slave_port;
}
/**********************************************************************************************************************
 * End of function check_for_slave_port
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_number_ports
 * Description  : Read the number of ports from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_number_ports            -   Pointer to read the number opf ports
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 **********************************************************************************************************************/
uint8_t read_number_ports(uint8_t instance, uint8_t* p_number_ports)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_number_ports = s_default_ds[instance].number_ports;
    }

    return err;
}

/**********************************************************************************************************************
 * Function Name: read_clock_class
 * Description  : Read the current clock class value from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_clock_class             -   Pointer to read the clock class value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_clock_class(uint8_t instance, uint8_t* p_clock_class)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_clock_class = s_default_ds[instance].clock_quality.clock_class;
    }
    return err;
}

/**********************************************************************************************************************
 * Function Name: read_clock_accuracy
 * Description  : Read the current clock accuracy value from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_clock_accuracy          -   Pointer to read the clock accuracy value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_clock_accuracy(uint8_t instance, uint8_t* p_clock_accuracy)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_clock_accuracy = s_default_ds[instance].clock_quality.clock_accuracy;
    }
    return err;
}

/**********************************************************************************************************************
 * Function Name: read_offset_scaled_log_variance
 * Description  : Read the current offset scaled log variance value from the default data set (defaultDS)
 * Arguments    : instance                      -   The ptp instance
 *                p_offset_scaled_log_variance  -   Pointer to read the offset scaled log variance value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_offset_scaled_log_variance(uint8_t instance, uint16_t * p_offset_scaled_log_variance)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_offset_scaled_log_variance = s_default_ds[instance].clock_quality.offset_scaled_log_variance;
    }
    return err;
}

/**********************************************************************************************************************
 * Function Name: update_priority1
 * Description  : Set the priority1 value
 * Arguments    : instance                  -   The ptp instance
 *                priority1                 -   The priority 1 value that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_priority1(uint8_t instance, uint8_t priority1)
{
    uint8_t err = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].priority1 == priority1))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_default_ds[instance].priority1    = priority1;
        config_params.instance              = instance;
        config_params.priority              = priority1;
        process_configuration_change(index_priority1, &config_params);
    }

    return err;
}

/**********************************************************************************************************************
 * Function Name: read_priority1
 * Description  : Read the current priority1 value from the default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_priority1               -   Pointer to read the priority1 value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_priority1(uint8_t instance, uint8_t * p_priority1)
{
 uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_priority1 = s_default_ds[instance].priority1;
    }
    return err;
}

/**********************************************************************************************************************
 * Function Name: update_priority2
 * Description  : Set the priority2 value
 * Arguments    : instance                  -   The ptp instance
 *                priority2                 -   The priority 2 value that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_priority2(uint8_t instance, uint8_t priority2)
{
    uint8_t err = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].priority2 == priority2))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_default_ds[instance].priority2    = priority2;
        config_params.instance              = instance;
        config_params.priority              = priority2;
        process_configuration_change(index_priority2, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_priority2
 * Description  : Read the current priority2 value from the default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_priority2               -   Pointer to read the priority2 value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_priority2(uint8_t instance, uint8_t * p_priority2)
{
 uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_priority2 = s_default_ds[instance].priority2;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_domain_number
 * Description  : Set a domain number for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                domain_number             -   The domain number that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_domain_number (uint8_t instance, uint8_t domain_number)
{
    uint8_t err = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].domain_number == domain_number))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_default_ds[instance].domain_number    = domain_number;
        config_params.instance                  = instance;
        config_params.domain_number             = domain_number;
        process_configuration_change(index_domain_number, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_domain_number
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_domain_number
 * Description  : Read the domain number value for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                p_domain_number           -   Pointer to read the domain number value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_domain_number(uint8_t instance, uint8_t* p_domain_number)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_domain_number = s_default_ds[instance].domain_number;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_domain_number
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: refresh_domain_number
 * Description  : Refresh the domain number after configuration change from BMCA to external port configuration and
 *                vice versa
 * Arguments    : instance          -   The ptp instance
 *                domain_number     -   The domain humber value that should be refreshed
 * Return Value : None
 *********************************************************************************************************************/
void refresh_domain_number(uint8_t instance, uint8_t domain_number)
{
    s_default_ds[instance].domain_number = domain_number;

    return;
}
/**********************************************************************************************************************
 * End of function refresh_domain_number
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_external_port_configuration
 * Description  : Update external port configuration enable in default data set
 * Arguments    : instance                      -   The ptp instance
 *                domain_number                 -   The domain number for which external port configuration sould be set
 *                enable_disable                -   Enable or disable external port configuration
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_value_already_set         -   The parameter that should be set is currently set
 *                err_domain_number_not_allowed -   The domain number for the external port configuration is domain 0
 *********************************************************************************************************************/
uint8_t update_external_port_configuration(uint8_t instance, uint8_t domain_number, bool enable_disable)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].external_port_configuration_enabled == enable_disable))
    {
        err = err_parameter_already_set;
    }
    /*if ((err == err_successful) && (true == enable_disable) &&(domain_number == 0))
    {
        err = err_domain_number_not_allowed;
    }
    if ((err == err_successful) && (s_default_ds[instance].domain_number == domain_number))
    {
        err = err_domain_number_already_set;
    }*/
    if (err == err_successful)
    {
        s_default_ds[instance].external_port_configuration_enabled      = enable_disable;
        config_params.instance                                          = instance;
        config_params.domain_number                                     = domain_number;
        config_params.enable_disable                                    = enable_disable;
        process_configuration_change(index_external_port_configuration,&config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_external_port_configuration
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_external_port_configuration_enabled
 * Description  : Read the external port configuration enabled value for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                p_enabled_disabled        -   Pointer to read if the external port configuration is enabled or not
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_external_port_configuration_enabled(uint8_t instance, bool * p_enabled_disabled)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *p_enabled_disabled = s_default_ds[instance].external_port_configuration_enabled;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_external_port_configuration
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: refresh_external_port_configuration_change
 * Description  : Refresh the configured value after a configuration change between BMCA and external port
 *                configuration
 * Arguments    : instance                  -   The ptp instance
 *                enable_disable            -   The value that was configured
 * Return Value : none
 *********************************************************************************************************************/
void refresh_external_port_configuration_change(uint8_t instance, bool enable_disable)
{
    s_default_ds[instance].external_port_configuration_enabled = enable_disable;

    g_master_selection[instance].external_port_configuration_enabled = enable_disable;

    return;
}
/**********************************************************************************************************************
 * End of function refresh_external_port_configuration_change
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_instance_enable
 * Description  : Update instance enable in default data set
 * Arguments    : instance                  -   The ptp instance
 *                enable_disable            -   Enable or disable the instance
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_instance_enable(uint8_t instance, bool enable_disable)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == enable_disable))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_default_ds[instance].instance_enabled     = enable_disable;
        config_params.instance                      = instance;
        config_params.enable_disable                = enable_disable;
        process_configuration_change(index_instance_enable, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_instance_enable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_instance_enable
 * Description  : Read instance enable in default data set
 * Arguments    : instance                  -   The ptp instance
 *                enable_disable            -   Pointer to store enable_disable
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_instance_enable(uint8_t instance, bool *enable_disable)
{
    uint8_t                         err             = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if (err == err_successful)
    {
        *enable_disable = s_default_ds[instance].instance_enabled;

    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_instance_enable
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: update_offset_from_master
 * Description  : Update the offset from master in the current data set (currentDS)
 * Arguments    : instance                  -   The ptp instance
 *                offset_from_master        -   The current master offset
 * Warning      : OffsetFromMaster is an read only value. update_offset_from_master() is only called from inside the
 *                synchronization software
 * Return Value : none
 *********************************************************************************************************************/
void update_offset_from_master(uint8_t instance, int64_t offset_from_master)
{
    /*cast is needed when using pow to get representation of data type*/
    s_current_ds[instance].offset_from_master = (int64_t)(offset_from_master / pow(2,-16));

    return;
}
/**********************************************************************************************************************
 * End of function update_offset_from_master
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_offset_from_master
 * Description  : Read the current offset from master value from the current data set (currentDS)
 * Arguments    : instance                  -   The ptp instance
 *                offset                    -   Pointer to read the current offset from master
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_offset_from_master(uint8_t instance, time_interval_t* offset)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *offset = s_current_ds[instance].offset_from_master;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_offset_from_master
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_parent_port_identity
 * Description  : Update the parent port identity
 * Warning      : Parent port identity is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                p_parent_port_identity    -   The parent port identity of the device connected to the slave port
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_parent_port_identity(uint8_t instance, st_port_identity_t * p_parent_port_identity)
{
    uint8_t err = err_successful;

    memcpy(&s_parent_ds->parent_port_identity, p_parent_port_identity, sizeof(st_port_identity_t));

    return err;
}
/**********************************************************************************************************************
 * End of function update_parent_port_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_parent_port_identity
 * Description  : Read the parent port identity value of the parent parameter dats set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_parent_port_identity    -   Pointer to read the parent port identity
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_parent_port_identity(uint8_t instance, st_port_identity_t * p_parent_port_identity)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        memcpy(p_parent_port_identity, &s_parent_ds[instance].parent_port_identity, sizeof(st_port_identity_t));
    }

    return err;

}
/**********************************************************************************************************************
 * End of function read_parent_port_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cumulative_rate_ratio
 * Description  : Update the cumulative rate ratio
 * Warning      : Cumulative rate ratio is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                cumulative_rate_reatio    -   The cumulative rate ratio measured on the slave port
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_cumulative_rate_ratio(uint8_t instance, int32_t cumulative_rate_ratio)
{
    uint8_t err = err_successful;

    s_parent_ds[instance].cumulative_rate_ratio = cumulative_rate_ratio;

    return err;
}
/**********************************************************************************************************************
 * End of function update_cumulative_rate_ratio
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cumulative_rate_ratio
 * Description  : Read the cumulative rate ratio in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_cumulative_rate_ratio   -   Pointer to read the cumulative rate ratio
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_cumulative_rate_ratio(uint8_t instance, int32_t * p_cumulative_rate_ratio)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_cumulative_rate_ratio = s_parent_ds[instance].cumulative_rate_ratio;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cumulative_rate_ratio
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_grand_master_identity
 * Description  : Update the grandmaster identity
 * Warning      : grandmaster identity is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_identity    -   The grandmaster identity
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_identity(uint8_t instance, st_clock_identity_t * p_grand_master_identity)
{
    uint8_t err = err_successful;

    memcpy(&s_parent_ds[instance].grand_master_identity, p_grand_master_identity, sizeof(st_clock_identity_t));

    return err;
}
/**********************************************************************************************************************
 * End of function update_grand_master_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_identity
 * Description  : Read the grandmaster identity in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_cumulative_rate_ratio   -   Pointer to read the cumulative rate ratio
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_identity(uint8_t instance, st_clock_identity_t * p_grand_master_identity)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        memcpy(p_grand_master_identity, &s_parent_ds[instance].grand_master_identity, sizeof(st_clock_identity_t));
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grand_master_identity
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: update_grandmaster_clock_quality
 * Description  : Update the grandmaster clock quality
 * Warning      : grandmaster clock quality is read only. These function is only used from inside the stack.
 * Arguments    : instance                      -   The ptp instance
 *                p_grandmaster_clock_quality   -   The grandmaster clock quality
 * Return Value : err_successful                -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_clock_quality(uint8_t instance, st_clock_quality_t * p_grandmaster_clock_quality)
{
    uint8_t err = err_successful;

    memcpy(&s_parent_ds[instance].grandmaster_clock_quality, p_grandmaster_clock_quality, sizeof(st_clock_quality_t));

    return err;
}
/**********************************************************************************************************************
 * End of function update_grandmaster_clock_quality
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_clock_class
 * Description  : Read the grandmaster clock class value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_clock_class(uint8_t instance, uint8_t * p_grandmaster_clock_class)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_grandmaster_clock_class = s_parent_ds[instance].grandmaster_clock_quality.clock_class;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grandmaster_clock_class
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_clock_accuracy
 * Description  : Read the grandmaster clock accuracy value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_clock_accuracy(uint8_t instance, uint8_t * p_grandmaster_clock_accuracy)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_grandmaster_clock_accuracy = s_parent_ds[instance].grandmaster_clock_quality.clock_accuracy;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grandmaster_clock_accuracy
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_offset_scaled_log_variance
 * Description  : Read the grandmaster offset scaled log variance value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_offset_scaled_log_variance(uint8_t instance, \
        uint16_t * p_grandmaster_offset_scaled_log_variance)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_grandmaster_offset_scaled_log_variance = s_parent_ds[instance].grandmaster_clock_quality.\
                offset_scaled_log_variance;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grandmaster_offset_scaled_log_variance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_grandmaster_priority1
 * Description  : Update the grandmaster priority 1 value
 * Warning      : Grandmaster priority 1 is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                priority1         -   The grandmaster clock quality
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_priority1(uint8_t instance, uint8_t priority1)
{
    uint8_t err = err_successful;

    s_parent_ds[instance].grandmaster_priority_1 = priority1;

    return err;
}
/**********************************************************************************************************************
 * End of function update_grandmaster_priority1
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_priority1
 * Description  : Read the grandmaster priority 1 value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority1   -   Pointer to read the grandmaster priority 1
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_priority1(uint8_t instance, uint8_t * p_grandmaster_priority1)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_grandmaster_priority1 = s_parent_ds[instance].grandmaster_priority_1;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grandmaster_priority1
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_grandmaster_priority2
 * Description  : Update the grandmaster priority 2 value
 * Warning      : Grandmaster priority 2 is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                priority2         -   The grandmaster clock quality
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_priority2(uint8_t instance, uint8_t priority2)
{
    uint8_t err = err_successful;

    s_parent_ds[instance].grandmaster_priority_2 = priority2;

    return err;
}
/**********************************************************************************************************************
 * End of function update_grandmaster_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_grandmaster_priority2
 * Description  : Read the grandmaster priority 2 value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority2   -   Pointer to read the grandmaster priority 2
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_priority2(uint8_t instance, uint8_t * p_grandmaster_priority2)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        *p_grandmaster_priority2 = s_parent_ds[instance].grandmaster_priority_2;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_grandmaster_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_ptp_port_enable
 * Description  : Update ptp port enable for the associated port and instance in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                port_state                    -   The port state that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_enable_ptp_port(uint8_t instance, uint16_t port_number, bool enable_disable)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].ptp_port_enabled == enable_disable))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].ptp_port_enabled   = enable_disable;
        config_params.instance                              = instance;
        config_params.port_number                           = port_number;
        config_params.enable_disable                        = enable_disable;
        process_configuration_change(index_enable_ptp_port, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_ptp_port_enable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_enable_ptp_port
 * Description  : Read the value if a ptp port is enabled in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_enabled_disabled            -   Pointer to read the ptp enabled status
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_enable_ptp_port(uint8_t instance, uint16_t port_number, bool * p_enable_disable)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_enable_disable = s_port_ds[instance][port_number].ptp_port_enabled;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_enable_ptp_port
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_delay_mechanism
 * Description  : Update the delay mechanism in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                delay_mechanism               -   The delay_mechanism that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_input_parameter_not_valid -   The input parameter is not valid
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_delay_mechanism(uint8_t instance, uint16_t port_number, e_delay_mechanism_t delay_mechanism)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (delay_mechanism != p2p) && (delay_mechanism != common_p2p) && \
            (delay_mechanism != special))
    {
        err = err_input_parameter_not_valid;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].delay_mechanism == delay_mechanism))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].delay_mechanism    = delay_mechanism;
        config_params.instance                              = instance;
        config_params.port_number                           = port_number;
        config_params.delay_mechanism                       = delay_mechanism;
        process_configuration_change(index_delay_mechanism, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_delay_mechanism
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_delay_mechanism
 * Description  : Read the delay mechanism in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_delay_mechanism             -   Pointer to read the delay mechanism
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_delay_mechanism(uint8_t instance, uint16_t port_number, e_delay_mechanism_t * p_delay_mechanism)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_delay_mechanism = s_port_ds[instance][port_number].delay_mechanism;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_delay_mechanism
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_mean_link_delay_thresh
 * Description  : Update the mean link delay threshold in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                mean_link_delay_thresh        -   The mean link delay threshold that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mean_link_delay_thresh (uint8_t instance, uint16_t port_number, uint32_t mean_link_delay_thresh)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].mean_link_delay_thresh == mean_link_delay_thresh))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].mean_link_delay_thresh = mean_link_delay_thresh;
        config_params.instance                  = instance;
        config_params.port_number               = port_number;
        config_params.mean_link_delay_thresh    = mean_link_delay_thresh;
        process_configuration_change(index_mean_link_delay_threshold, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_mean_link_delay_thresh
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_mean_link_delay_thresh
 * Description  : Read the delay mechanism in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_delay_mechanism             -   Pointer to read the delay mechanism
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mean_link_delay_thresh (uint8_t instance, uint16_t port_number, \
        uint32_t * p_mean_link_delay_thresh)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_mean_link_delay_thresh = s_port_ds[instance][port_number].mean_link_delay_thresh;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_mean_link_delay_thresh
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_initial_log_announce_interval
 * Description  : Update the intital log announce interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log sync interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t log_announce_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            initial_log_announce_interval == log_announce_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].initial_log_announce_interval      = log_announce_interval;
        config_params.instance                                              = instance;
        config_params.port_number                                           = port_number;
        config_params.log_message_interval                                  = log_announce_interval;
        process_configuration_change(index_initial_log_announce_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_initial_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_initial_log_announce_interval
 * Description  : Read the initial log announce inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_announce_interval       -   The read initial log announce interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t* p_log_announce_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_announce_interval = s_port_ds[instance][port_number].initial_log_announce_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_initial_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_current_log_announce_interval
 * Description  : Update the current log announce interval
 * Warning      : Current log announce interval is read only. These function is only used from inside the stack.
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                log_announce_interval -   The current log announce interval
 * Return Value : err_successful        -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t log_announce_interval)
{
    uint8_t err = err_successful;

    s_port_ds[instance][port_number].current_log_announce_interval = log_announce_interval;

    return err;
}
/**********************************************************************************************************************
 * End of function update_current_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_current_log_announce_interval
 * Description  : Read the current log announce interval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_announce_interval       -   The read current log announce interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_announce_interval = s_port_ds[instance][port_number].current_log_announce_interval;
    }
    return err;

}
/**********************************************************************************************************************
 * End of function read_current_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_announce_interval
 * Description  : Set or unset if a management settable log announce interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, bool use_unuse)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            use_mgt_settable_log_announce_interval == use_unuse))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].use_mgt_settable_log_announce_interval     = use_unuse;
        config_params.instance                                                      = instance;
        config_params.port_number                                                   = port_number;
        config_params.enable_disable                                                = use_unuse;
        process_configuration_change(index_use_mgt_settable_log_announce_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_use_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_announce_interval
 * Description  : Read the use mgt settable log announce interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log announce interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_announce_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_used_unused = s_port_ds[instance][port_number].use_mgt_settable_log_announce_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_use_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_announce_interval
 * Description  : Set a management log announce interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_announce_interval                 -   Log Announce Interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_announce_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            mgt_settable_log_announce_interval == log_announce_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].mgt_settable_log_announce_interval     = log_announce_interval;
        config_params.instance                                                  = instance;
        config_params.port_number                                               = port_number;
        config_params.log_message_interval                                      = log_announce_interval;
        process_configuration_change(index_mgt_settable_log_announce_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_announce_interval
 * Description  : Read the mgt settable log announce interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read mgt settable log announce interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_announce_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_announce_interval = s_port_ds[instance][port_number].mgt_settable_log_announce_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_announce_receipt_timeout
 * Description  : Update the announce receipt timeout in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                announce_receipt_timeout      -   The announce receipt timeout value that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_announce_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t announce_receipt_timeout)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            announce_receipt_timeout == announce_receipt_timeout))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].announce_receipt_timeout   = announce_receipt_timeout;
        config_params.instance                                      = instance;
        config_params.port_number                                   = port_number;
        config_params.timeout_value                                 = announce_receipt_timeout;
        process_configuration_change(index_announce_receipt_timeout, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_announce_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_announce_receipt_timeout
 * Description  : Read the announce receipt timeout value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_announce_receipt_timeout    -   Pointer to read announce receipt timeout
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_announce_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t* p_announce_receipt_timeout)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_announce_receipt_timeout = s_port_ds[instance][port_number].announce_receipt_timeout;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_announce_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_initial_log_sync_interval
 * Description  : Update the intital log sync interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log sync interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t log_sync_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            initial_log_sync_interval == log_sync_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].initial_log_sync_interval      = log_sync_interval;
        config_params.instance                                          = instance;
        config_params.port_number                                       = port_number;
        config_params.log_message_interval                              = log_sync_interval;
        process_configuration_change(index_initial_log_sync_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_initial_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_initial_log_sync_interval
 * Description  : Read the initial log sync inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_sync_interval           -   The read initial log sync interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_sync_interval = s_port_ds[instance][port_number].initial_log_sync_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_initial_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_current_log_sync_interval
 * Description  : Update the current log sync interval
 * Warning      : Current log sync interval is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                log_sync_interval -   The current log announce interval
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t log_sync_interval)
{
    uint8_t err = err_successful;

    s_port_ds[instance][port_number].current_log_sync_interval = log_sync_interval;
    return err;
}
/**********************************************************************************************************************
 * End of function update_current_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_current_log_sync_interval
 * Description  : Read the current log sync inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_sync_interval           -   The read current log sync interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_sync_interval    = s_port_ds[instance][port_number].current_log_sync_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_current_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_sync_interval
 * Description  : Set or unset if a management settable log sync interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            use_mgt_settable_log_sync_interval == use_unuse))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].use_mgt_settable_log_sync_interval             = use_unuse;
        config_params.instance                                                          = instance;
        config_params.port_number                                                       = port_number;
        config_params.enable_disable                                                    = use_unuse;
        process_configuration_change(index_use_mgt_settable_log_sync_interval, &config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_use_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_sync_interval
 * Description  : read the use mgt settable log sync interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log sync interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_used_unused = s_port_ds[instance][port_number].use_mgt_settable_log_sync_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_use_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_sync_interval
 * Description  : Set a management log sync interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_sync_interval                     -   Log Sync Interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_use_mgt_settable_value_not_set    -   If the associated use value is not set to use
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t log_sync_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            mgt_settable_log_sync_interval == log_sync_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].mgt_settable_log_sync_interval     = log_sync_interval;
        config_params.instance                                              = instance;
        config_params.port_number                                           = port_number;
        config_params.log_message_interval                                  = log_sync_interval;
        process_configuration_change(index_mgt_settable_log_sync_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_sync_interval
 * Description  : Read the mgt settable log sync interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_log_sync_interal            -   Pointer to read mgt settable log sync interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_sync_interval = s_port_ds[instance][port_number].mgt_settable_log_sync_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_sync_receipt_timeout
 * Description  : Update the sync receipt timeout in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                announce_receipt_timeout      -   The sync receipt timeout value that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_sync_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t sync_receipt_timeout)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            sync_receipt_timeout == sync_receipt_timeout))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].sync_receipt_timeout   = sync_receipt_timeout;
        config_params.instance                                  = instance;
        config_params.port_number                               = port_number;
        config_params.timeout_value                             = sync_receipt_timeout;
        process_configuration_change(index_sync_receipt_timeout, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_sync_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_sync_receipt_timeout
 * Description  : Read the sync receipt timeout value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_sync_receipt_timeout        -   Pointer to read sync receipt timeout
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_sync_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t* p_sync_receipt_timeout)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_sync_receipt_timeout = s_port_ds[instance][port_number].sync_receipt_timeout;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_sync_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_initial_log_pdelay_req_interval
 * Description  : Update the intital log pdelay request interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log pdelay request interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_request_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            initial_log_pdelay_req_interval == log_pdelay_request_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].initial_log_pdelay_req_interval    = log_pdelay_request_interval;
        config_params.instance                                              = instance;
        config_params.port_number                                           = port_number;
        config_params.log_message_interval                                  = log_pdelay_request_interval;
        process_configuration_change(index_initial_log_pdelay_req_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_initial_log_pdelay_request_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_initial_log_pdelay_req_interval
 * Description  : Read the initial log pdelay request inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                    -  The ethernet port number
 *                p_log_pdelay_req_interval     -   The read initial log pdelay request interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t* p_log_pdelay_req_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_pdelay_req_interval = s_port_ds[instance][port_number].initial_log_pdelay_req_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_initial_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_current_log_pdelay_req_interval
 * Description  : Update the current log pdelay request interval
 * Warning      : current log pdelay request interval is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                log_pdelay_req_interval   -   The current log pdelay request interval
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t log_pdelay_req_interval)
{
    uint8_t err = err_successful;

    s_port_ds[instance][port_number].current_log_pdelay_req_interval = log_pdelay_req_interval;

    return err;
}
/**********************************************************************************************************************
 * End of function update_current_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_current_log_pdelay_req_interval
 * Description  : Read the initial log pdelay request inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_pdelay_req_interval     -   The read current log pdelay request interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t* p_log_pdelay_req_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_pdelay_req_interval = s_port_ds[instance][port_number].current_log_pdelay_req_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_current_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_pdelay_req_interval
 * Description  : Set or unset if a management settable log pdelay request interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            use_mgt_settable_log_pdelay_req_interval == use_unuse))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].use_mgt_settable_log_pdelay_req_interval       = use_unuse;
        config_params.instance                                                          = instance;
        config_params.port_number                                                       = port_number;
        config_params.enable_disable                                                    = use_unuse;
        process_configuration_change(index_use_mgt_settable_pdelay_req_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_use_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_pdelay_req_interval
 * Description  : Read the use mgt settable log pdelay request interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log pdelay request interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_used_unused = s_port_ds[instance][port_number].use_mgt_settable_log_pdelay_req_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_use_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_pdelay_req_interval
 * Description  : Set a management log pdelay request interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_pdelay_req_interval               -   Log pdelay request interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_use_mgt_settable_value_not_set    -   If the associated use value is not set to use
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_req_interval)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            mgt_settable_log_pdelay_req_interval == log_pdelay_req_interval))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].mgt_settable_log_pdelay_req_interval   = log_pdelay_req_interval;
        config_params.instance                                                  = instance;
        config_params.port_number                                               = port_number;
        config_params.log_message_interval                                      = log_pdelay_req_interval;
        process_configuration_change(index_mgt_settable_pdelay_req_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_pdelay_req_interval
 * Description  : Read the mgt settable log pdelay request interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_log_pdelay_req_interval     -   Pointer to read mgt settable log pdelay request interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, \
        int8_t * p_log_pdelay_req_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_pdelay_req_interval = s_port_ds[instance][port_number].mgt_settable_log_pdelay_req_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_initial_log_gptp_capable_message_interval
 * Description  : Read the initial log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptp_capable_message_interval   -   Pointer to read the initial current log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptp_capable_message_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_log_gptp_capable_message_interval = s_port_ds[instance][port_number].\
            initial_log_gptp_capable_message_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_initial_log_gptp_capable_message_interval
 *********************************************************************************************************************/

 /**********************************************************************************************************************
 * Function Name: update_initial_log_gptp_capable_message_interval
 * Description  : Update the initial log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                          -   The ptp instance
 *                port_number                       -   The ehternet port number
 *                log_ptp_capable_message_interval  -   New intial gptp capable message interval
 * Return Value : err_successful                    -   Value is updated
 *                err_instance_not_valid            -   The selected instance is not valid
 *                err_port_number_out_of_range      -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t update_initial_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t log_gptp_capable_message_interval)
{
    uint8_t err = err_successful;
    st_configuration_parameters_t   config_params   = {0};
    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        config_params.instance                                                              = instance;
        config_params.port_number                                                           = port_number;
        config_params.log_message_interval                                                  = log_gptp_capable_message_interval;
        s_port_ds[instance][port_number].initial_log_gptp_capable_message_interval = log_gptp_capable_message_interval;
        process_configuration_change(index_initial_log_gptp_capable_message_interval, &config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_initial_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_gptp_capable_message_interval
 * Description  : Set or unset if a management settable log gptp_capable message interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            use_mgt_settable_log_gptp_capable_message_interval == use_unuse))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].use_mgt_settable_log_gptp_capable_message_interval = use_unuse;
        config_params.instance                                                              = instance;
        config_params.port_number                                                           = port_number;
        config_params.enable_disable                                                        = use_unuse;
        process_configuration_change(index_use_mgt_settable_log_gptp_capable_message_interval, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_use_mgt_settable_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_current_log_gptp_capable_message_interval
 * Description  : Update the current log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                          -   The ptp instance
 *                port_number                       -   The ehternet port number
 *                log_ptp_capable_message_interval  -   New current gptp capable message interval
 * Return Value : err_successful                    -   Value is read
 *********************************************************************************************************************/
uint8_t update_current_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t log_gptp_capable_message_interval)
{
    uint8_t err = err_successful;

    s_port_ds[instance][port_number].current_log_gptp_capable_message_interval = log_gptp_capable_message_interval;

    return err;
}
/**********************************************************************************************************************
 * End of function update_current_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_gptp_capable_message_interval
 * Description  : Update the mgt settable log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                          -   The ptp instance
 *                port_number                       -   The ehternet port number
 *                log_ptp_capable_message_interval  -   New mgt settable gptp capable message interval
 * Return Value : err_successful                    -   Value is updated
 *                err_instance_not_valid            -   The selected instance is not valid
 *                err_port_number_out_of_range      -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t log_gptp_capable_message_interval)
{
    uint8_t err = err_successful;
    st_configuration_parameters_t   config_params   = {0};
    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].mgt_settable_gptp_capable_message_interval         = log_gptp_capable_message_interval;
        config_params.instance                                                              = instance;
        config_params.port_number                                                           = port_number;
        config_params.log_message_interval                                                  = log_gptp_capable_message_interval;
        process_configuration_change(index_mgt_settable_log_gptp_capable_message_interval, &config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: read_current_log_gptp_capable_message_interval
 * Description  : Read the current log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptpcapable_message_interval    -   Pointer to read the current log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptpcapable_message_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
    *p_log_gptpcapable_message_interval = s_port_ds[instance][port_number].current_log_gptp_capable_message_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_current_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_gptp_capable_message_interval
 * Description  : Read the mgt settable log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptpcapable_message_interval    -   Pointer to read the mgt settable log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptpcapable_message_interval)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
    *p_log_gptpcapable_message_interval = s_port_ds[instance][port_number].mgt_settable_gptp_capable_message_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_gptp_capable_message_interval
 * Description  : Read the use mgt settable log gptp capable interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log gptp capable interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_used_unused = s_port_ds[instance][port_number].use_mgt_settable_log_gptp_capable_message_interval;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_use_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_allowed_lost_responses
 * Description  : Update the limit of allowed lost pdelay responses
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                allowed_lost_responses        -   The value for allowed lost pdelay responses
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_allowed_lost_responses(uint8_t instance, uint16_t port_number, uint8_t allowed_lost_responses)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            allowed_lost_responses == allowed_lost_responses))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].allowed_lost_responses     = allowed_lost_responses;
        config_params.instance                                      = instance;
        config_params.port_number                                   = port_number;
        config_params.limit                                         = allowed_lost_responses;
        process_configuration_change(index_allowed_lost_responses, &config_params);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_allowed_lost_responses
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_allowed_lost_responses
 * Description  : Read the allowed lost pdelay responses value in the port data set (portDS)
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ehternet port number
 *                p_allowed_lost_responses  -   Pointer to read the allowed lost pdelay responses value
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_allowed_lost_responses(uint8_t instance, uint16_t port_number, uint8_t * p_allowed_lost_responses)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_allowed_lost_responses = s_port_ds[instance][port_number].allowed_lost_responses;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_allowed_lost_responses
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_allowed_faults
 * Description  : Update the limit of allowed faults that idicates that a port is no longer asCapable
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                allowed_faults    -   The number of allowed faults
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_allowed_faults(uint8_t instance, uint16_t port_number, uint8_t allowed_faults)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].\
            allowed_faults == allowed_faults))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_port_ds[instance][port_number].allowed_faults     = allowed_faults;
        config_params.instance                              = instance;
        config_params.port_number                           = port_number;
        config_params.limit                                 = allowed_faults;
        process_configuration_change(index_allowed_faults, &config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_allowed_faults
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_allowed_faults
 * Description  : Read the allowed faults value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_allowed_faults              -   Pointer to read the allowed faults value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_allowed_faults(uint8_t instance, uint16_t port_number, uint8_t * p_allowed_faults)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_allowed_faults = s_port_ds[instance][port_number].allowed_faults;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_allowed_faults
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_gptp_capable_receipt_timeout
 * Description  : Read the allowed faults value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_allowed_faults              -   Pointer to read the allowed faults value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_gptp_capable_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t * p_gptp_capable_receipt_timeout)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_gptp_capable_receipt_timeout = s_port_ds[instance][port_number].gptp_capable_receipt_timeout;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_gptp_capable_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_sync_count
 * Description  : Update the rx sync count value of the port statistics data set (portStatisticsDS) and increment the
 *                value by 1
 * Warning      : Rx sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_sync_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_sync_count)
    {
        s_port_statistics_ds[instance][port_number].rx_sync_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_sync_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_sync_count
 * Description  : Read the rx sync count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_allowed_faults              -   Pointer to read the rx sync count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_sync_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_sync_count = s_port_statistics_ds[instance][port_number].rx_sync_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_one_step_sync_count
 * Description  : Update the rx one step sync count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx one step sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_one_step_sync_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_one_step_sync_count)
    {
        s_port_statistics_ds[instance][port_number].rx_one_step_sync_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_one_step_sync_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_one_step_sync_count
 * Description  : read the rx one step sync value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_one_step_sync_count      -   Pointer to read the rx one step sync count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_one_step_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_one_step_sync_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_one_step_sync_count = s_port_statistics_ds[instance][port_number].rx_one_step_sync_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_follow_up_count
 * Description  : Update the rx follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_follow_up_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_follow_up_count)
    {
        s_port_statistics_ds[instance][port_number].rx_follow_up_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_follow_up_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_follow_up_count
 * Description  : Read the rx follow up count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_follow_up_count          -   Pointer to read the tx follow up count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_follow_up_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_follow_up_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_follow_up_count = s_port_statistics_ds[instance][port_number].rx_follow_up_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_request_count
 * Description  : Update the rx pdelay request count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_request_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_pdelay_request_count)
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_request_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_request_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_pdelay_request_count
 * Description  : Read the rx pdelay request count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_pdelay_request_count     -   Pointer to read the tx pdelay request count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_pdelay_request_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_request_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_request_count = s_port_statistics_ds[instance][port_number].rx_pdelay_request_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_response_count
 * Description  : Update the rx pdelay response count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_response_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_pdelay_response_count)
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_response_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_response_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_pdelay_response_count
 * Description  : Read the rx pdelay response count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_pdelay_request_count     -   Pointer to read the rx pdelay response count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_pdelay_response_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_response_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_response_count = s_port_statistics_ds[instance][port_number].rx_pdelay_response_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_response_fu_count
 * Description  : Update the rx pdelay response follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay response follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_response_fu_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_pdelay_response_fu_count)
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_response_fu_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_pdelay_response_fu_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_pdelay_response_fu_count
 * Description  : Read the rx pdelay response follow up count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_fu_count -   Pointer to read the rx pdelay response follow up count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_pdelay_response_fu_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_pdelay_response_fu_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_response_fu_count = s_port_statistics_ds[instance][port_number].rx_pdelay_response_fu_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_announce_count
 * Description  : Update the rx announce count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx announce count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_announce_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_announce_count)
    {
        s_port_statistics_ds[instance][port_number].rx_announce_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_announce_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_announce_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_announce_count
 * Description  : Read the rx announce count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_fu_count -   Pointer to read the rx announce count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_announce_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_announce_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_announce_count = s_port_statistics_ds[instance][port_number].rx_announce_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_rx_ptp_packet_discard_count
 * Description  : Update the rx ptp packet discard count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx ptp packet discard count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_ptp_packet_discard_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].rx_ptp_packet_discard_count)
    {
        s_port_statistics_ds[instance][port_number].rx_ptp_packet_discard_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].rx_ptp_packet_discard_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_rx_ptp_packet_discard_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_rx_ptp_packet_discard_count
 * Description  : Read the rx ptp packet discard count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_ptp_packet_discard_count -   Pointer to read the rx ptp packet discard count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_ptp_packet_discard_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_ptp_packet_discard_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_ptp_packet_discard_count = s_port_statistics_ds[instance][port_number].rx_ptp_packet_discard_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_rx_ptp_packet_discard_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_sync_receipt_timeout_count
 * Description  : Update the sync receipt timeout count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : sync receipt timeout count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_sync_receipt_timeout_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].sync_receipt_timeout_count)
    {
        s_port_statistics_ds[instance][port_number].sync_receipt_timeout_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].sync_receipt_timeout_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_sync_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_sync_receipt_timeout_count
 * Description  : Read the sync receipt timeout count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_sync_receipt_timeout_count  -   Pointer to read the sync receipt timeout count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_sync_receipt_timeout_count(uint8_t instance, uint16_t port_number, uint32_t * p_sync_receipt_timeout_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_sync_receipt_timeout_count = s_port_statistics_ds[instance][port_number].sync_receipt_timeout_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_sync_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_announce_receipt_timeout_count
 * Description  : Update the announce receipt timeout count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Announce receipt timeout count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_announce_receipt_timeout_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].announce_receipt_timeout_count)
    {
        s_port_statistics_ds[instance][port_number].announce_receipt_timeout_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].announce_receipt_timeout_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_announce_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_announce_receipt_timeout_count
 * Description  : Read the announce receipt timeout count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_sync_receipt_timeout_count  -   Pointer to read the announce receipt timeout count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_announce_receipt_timeout_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_announce_receipt_timeout_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_announce_receipt_timeout_count = s_port_statistics_ds[instance][port_number].announce_receipt_timeout_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_announce_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_pdelay_allowed_lost_responses_excceded_count
 * Description  : Update the pdelay allowed lost responses excceded count value of the port statistics data set
 *                (portStatisticsDS) and increment the value by 1
 * Warning      : Pdelay allowed lost responses excceded count is read only. These function is only used from inside
 *                the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_pdelay_allowed_lost_responses_excceded_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].pdelay_allowed_lost_responses_excceded_count)
    {
        s_port_statistics_ds[instance][port_number].pdelay_allowed_lost_responses_excceded_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].pdelay_allowed_lost_responses_excceded_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_pdelay_allowed_lost_responses_excceded_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_pdelay_allowed_lost_responses_exceeded_count
 * Description  : Read the pdelay allowed lost responses exceeded count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                                          -   The ptp instance
 *                port_number                                       -   The ehternet port number
 *                p_pdelay_allowed_lost_responses_exceeded_count    -   Pointer to read the pdelay allowed lost
 *                responses exceeded count value
 * Return Value : err_successful                                    -   Value is read
 *                err_instance_not_valid                            -   Invalid instance value
 *                err_instance_not_active                           -   The Instance is not active
 *                err_port_number_of_of_range                       -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_pdelay_allowed_lost_responses_exceeded_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_pdelay_allowed_lost_responses_exceeded_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_pdelay_allowed_lost_responses_exceeded_count = s_port_statistics_ds[instance][port_number].\
            pdelay_allowed_lost_responses_excceded_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_pdelay_allowed_lost_responses_exceeded_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_sync_count
 * Description  : Update the tx sync count value of the port statistics data set (portStatisticsDS) and increment the
 *                value by 1
 * Warning      : Tx sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_sync_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_sync_count)
    {
        s_port_statistics_ds[instance][port_number].tx_sync_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_sync_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_sync_count
 * Description  : Read the tx sync count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_sync_count               -   Pointer to read the tx sync count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_sync_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_sync_count = s_port_statistics_ds[instance][port_number].tx_sync_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_one_step_sync_count
 * Description  : Update the tx one step sync count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : Tx one step sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_one_step_sync_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_one_step_sync_count)
    {
        s_port_statistics_ds[instance][port_number].tx_one_step_sync_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_one_step_sync_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_one_step_sync_count
 * Description  : Read the tx one step sync count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_sync_count               -   Pointer to read the tx one step sync count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_one_step_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_one_step_sync_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_one_step_sync_count = s_port_statistics_ds[instance][port_number].tx_one_step_sync_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_follow_up_count
 * Description  : Update the tx follow up count value of the port statistics data set (portStatisticsDS) and increment
 *                the value by 1
 * Warning      : Tx follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_follow_up_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_follow_up_count)
    {
        s_port_statistics_ds[instance][port_number].tx_follow_up_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_follow_up_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_follow_up_count
 * Description  : Read the tx follow up count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_follow_up_count          -   Pointer to read the tx follow up count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_follow_up_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_follow_up_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_follow_up_count = s_port_statistics_ds[instance][port_number].tx_follow_up_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_request_count
 * Description  : Update the tx pdelay request count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : Tx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_request_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_pdelay_request_count)
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_request_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_request_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_pdelay_request_count
 * Description  : Read the tx pdelay request count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_pdelay_request_count     -   Pointer to read the tx pdelay request count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_pdelay_request_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_request_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_request_count = s_port_statistics_ds[instance][port_number].tx_pdelay_request_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_response_count
 * Description  : Update the tx pdelay response count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : Tx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_response_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_pdelay_response_count)
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_response_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_response_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_pdelay_response_count
 * Description  : Read the tx pdelay response count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_count    -   Pointer to read the tx pdelay response count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_pdelay_response_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_response_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_response_count = s_port_statistics_ds[instance][port_number].tx_pdelay_response_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_response_fu_count
 * Description  : Update the tx pdelay response follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Tx pdelay response follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_response_fu_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_pdelay_response_fu_count)
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_response_fu_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_pdelay_response_fu_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_pdelay_response_fu_count
 * Description  : Read the tx pdelay response follow up count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_fu_count -   Pointer to read the tx pdelay response follow up count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_pdelay_response_fu_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_tx_pdelay_response_fu_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_response_fu_count = s_port_statistics_ds[instance][port_number].tx_pdelay_response_fu_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_tx_announce_count
 * Description  : Update the tx announce count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Tx announce count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_announce_count(uint8_t instance, uint32_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_port_statistics_ds[instance][port_number].tx_announce_count)
    {
        s_port_statistics_ds[instance][port_number].tx_announce_count = 0;
    }
    else
    {
        s_port_statistics_ds[instance][port_number].tx_announce_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_tx_announce_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_tx_announce_count
 * Description  : Read the tx announce count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_announce_count           -   Pointer to read the tx announce count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_announce_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_announce_count)
{
    uint8_t err = err_successful;

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_announce_count = s_port_statistics_ds[instance][port_number].tx_announce_count;
    }
    return err;
}
/**********************************************************************************************************************
 * End of function read_tx_announce_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_desired_port_state
 * Description  : Update the desired port state if external port configuration is used
 * Arguments    : instance                                  -   The ptp instance
 *                port_number                               -   The ethernet port number
 *                port_state                                -   The port state that should be set
 * Return Value : err_successful                            -   Value is set
 *                err_instance_not_valid                    -   Invalid instance value
 *                err_external_port_configuration_disabled  -   The function external port configuration is disabled
 *                err_port_number_of_of_range               -   A port number out of range is used
 *                err_ptp_port_not_enabled                  -   PTP is not enabled for the port
 *                err_ptp_port_state_not valid              -   An invalid port state should be set
 *                err_parameter_already_set                 -   The parameter is already set
 *
 *********************************************************************************************************************/
uint8_t update_desired_port_state(uint8_t instance, uint16_t port_number, e_port_state_t port_state)
{
    uint8_t                         err             = err_successful;
    st_configuration_parameters_t   config_params   = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].external_port_configuration_enabled == false))
    {
        err = err_external_port_configuration_disabled;
    }
    if ((err == err_successful) && ((port_number > (NUMBER_OF_ETHERNET_PORTS - 1))))
    {
        err = err_port_number_out_of_range;
    }
    if ((err == err_successful) && (s_port_ds[instance][port_number].ptp_port_enabled == false))
    {
        err = err_ptp_port_not_enabled;
    }
    if ((err == err_successful) && ((disabled_port != port_state) && (master_port != port_state) && \
            (passive_port != port_state) && (slave_port != port_state)))
    {
        err = err_ptp_port_state_not_valid;
    }
    if ((err == err_successful) && (slave_port == port_state))
    {
        for (uint8_t port_cnt = 0; port_cnt < NUMBER_OF_ETHERNET_PORTS; port_cnt++)
        {
            if ((port_cnt != port_number) && (s_external_port_configuration_ds[instance][port_cnt].\
                    desired_state == slave_port))
            {
                err = err_slave_port_already_set;
            }
        }
    }
    if ((err == err_successful) && (s_external_port_configuration_ds[instance][port_number].\
            desired_state == port_state))
    {
        err = err_parameter_already_set;
    }
    if (err == err_successful)
    {
        s_external_port_configuration_ds[instance][port_number].desired_state   = port_state;
        config_params.instance                                                  = instance;
        config_params.port_number                                               = port_number;
        config_params.port_state                                                = port_state;
        process_configuration_change(index_desired_port_state, &config_params);
    }
    return err;
}
/**********************************************************************************************************************
 * End of function update_desired_port_state
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_default_ds_clock_identity
 * Description  : read the clock identity for cmlds
 * Arguments    : p_enable_disable  -   pointer to read the clock identity
 * Return Value : err_successful    -   value is read
 *********************************************************************************************************************/
uint8_t read_cmlds_default_ds_clock_identity(st_clock_identity_t * p_clock_identity)
{
    uint8_t err = err_successful;

    memcpy(p_clock_identity, &s_cmlds_default_ds.clock_identity, sizeof(st_clock_identity_t));

    return err;
}

/**********************************************************************************************************************
 * Function Name: read_cmlds_default_ds_number_link_ports
 * Description  : Read the number of ports that can use cmlds
 * Arguments    : p_number_link_ports   -   pointer to read the number of link ports
 * Return Value : err_successful        -   value is read
 *********************************************************************************************************************/
uint8_t read_cmlds_default_ds_number_link_ports(uint16_t * p_number_link_ports)
{
    uint8_t err = err_successful;

    *p_number_link_ports = s_cmlds_default_ds.number_link_ports;

    return err;
}

/**********************************************************************************************************************
 * Function Name: update_cmlds_link_port_enable
 * Description  : Update the limit of allowed faults that idicates that a port is no longer asCapable
 * Warning      : Cmlds link port enable is read only. These function is only used from inside the stack.
 * Arguments    : port_number                   -   The ethernet port number
 *                enable_disable                -   Enable or disable cmlds for the port
 * Return Value : err_successful                -   Set value
 *********************************************************************************************************************/
uint8_t update_cmlds_link_port_enable(uint16_t port_number, bool enable_disable)
{
    uint8_t err = err_successful;

    s_cmlds_link_port_ds[port_number].cmlds_link_port_enabled = enable_disable;

    return err;

}
/**********************************************************************************************************************
 * End of function update_cmlds_link_port_enable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_link_port_enable
 * Description  : Read the cmlds link port enable value in the port data set (portDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_enable_disable              -   Pointer to read the cmlds link port enable value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_out_of_range  -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_link_port_enable(uint16_t port_number, bool * p_enable_disable)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_enable_disable = s_cmlds_link_port_ds[port_number].cmlds_link_port_enabled;
    }


    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_link_port_enable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_request_count
 * Description  : Update the rx cmlds pdelay request count
 * Warning      : Cmlds rx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : port_number                   -   The ehternet port number
 * Return Value : err_successful                -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_request_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_request_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_request_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_request_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_rx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_request_count
 * Description  : Read the cmlds rx pdelay request count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_request_count     -   Pointer to read the rx pdelay request count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_request_count(uint16_t port_number, uint32_t * p_rx_pdelay_request_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_request_count = s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_request_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_rx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_response_count
 * Description  : Update the rx cmlds pdelay response count
 * Warning      : Cmlds rx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_response_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_response_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_response_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_response_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_rx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_response_count
 * Description  : Read the cmlds rx pdelay response count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_count    -   Pointer to read the rx pdelay response count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_response_count(uint16_t port_number, uint32_t * p_rx_pdelay_response_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_response_count = s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_response_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_rx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_response_fu_count
 * Description  : Update the rx cmlds pdelay response follow up count
 * Warning      : Cmlds rx pdelay response fu count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_response_fu_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_respose_fu_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_respose_fu_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_respose_fu_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_response_fu_count
 * Description  : Read the cmlds rx pdelay response follow up count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_count    -   Pointer to read the rx pdelay response follow up count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_response_fu_count(uint16_t port_number, uint32_t * p_rx_pdelay_response_fu_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_response_fu_count = s_cmlds_link_port_statistics_ds[port_number].rx_pdelay_respose_fu_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_ptp_packet_discard_count
 * Description  : Update the cmlds rx ptp packet dicard count
 * Warning      : Cmlds rx ptp packed discard count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_ptp_packet_discard_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].rx_ptp_packet_discard_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_ptp_packet_discard_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].rx_ptp_packet_discard_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_rx_ptp_packet_discard_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_ptp_packet_discard_count
 * Description  : Read the cmlds rx ptp packet discard count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_ptp_packet_discard_count -   Pointer to read the rx ptp packet discard count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_ptp_packet_discard_count(uint16_t port_number, uint32_t * p_rx_ptp_packet_discard_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_ptp_packet_discard_count = s_cmlds_link_port_statistics_ds[port_number].rx_ptp_packet_discard_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_rx_ptp_packet_discard_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_pdelay_allowed_lost_responses_exceeded_count
 * Description  : Update the cmldspdelay allowed lost responses excceded count
 * Warning      : Cmlds pdelay allowed lost responses exceeded count is read only. These function is only used from
 *                inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_pdelay_allowed_lost_responses_exceeded_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].\
            pdelay_allowed_lost_responses_exceeded_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].pdelay_allowed_lost_responses_exceeded_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].pdelay_allowed_lost_responses_exceeded_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_pdelay_allowed_lost_responses_exceeded_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_pdelay_allowed_lost_responses_exceeded_count
 * Description  : Read the cmlds pdelay allowed lost responses excceded count value of the cmlds link port statistics
 *                dats set (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                                       -   The ehternet port number
 *                p_rx_pdelay_allowed_lost_responses_excceded_count -   Pointer to read the pdelay allowed lost
 *                responses excceded count value
 * Return Value : err_successful                                    -   Value is read
 *                err_port_number_of_of_range                       -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_pdelay_allowed_lost_responses_exceeded_count(uint16_t port_number, \
        uint32_t * p_rx_pdelay_allowed_lost_responses_excceded_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_rx_pdelay_allowed_lost_responses_excceded_count = s_cmlds_link_port_statistics_ds[port_number].\
                pdelay_allowed_lost_responses_exceeded_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_pdelay_allowed_lost_responses_exceeded_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_request_count
 * Description  : update the tx cmlds pdelay request count
 * Warning      : Cmlds tx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_request_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_request_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_request_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_request_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_tx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_request_count
 * Description  : Read the cmlds tx pdelay request count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_request_count     -   Pointer to read the tx pdelay request count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_request_count(uint16_t port_number, uint32_t * p_tx_pdelay_request_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_request_count = s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_request_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_tx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_response_count
 * Description  : Update the tx cmlds pdelay response count
 * Warning      : Cmlds tx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_response_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_tx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_response_count
 * Description  : Read the cmlds tx pdelay response count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_count     -  Pointer to read the tx pdelay response count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_response_count(uint16_t port_number, uint32_t * p_tx_pdelay_response_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_response_count = s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_tx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_response_fu_count
 * Description  : Update the tx cmlds pdelay response follow up count
 * Warning      : Cmlds tx pdelay response fu count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_response_fu_count(uint16_t port_number)
{
    uint8_t err = err_successful;

    if (STATISTICS_OVERFLOW == s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_fu_count)
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_fu_count = 0;
    }
    else
    {
        s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_fu_count++;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_cmlds_tx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_response_fu_count
 * Description  : Read the cmlds tx pdelay response count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_fu_count -   Pointer to read the tx pdelay response follow up count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_response_fu_count(uint16_t port_number, uint32_t * p_tx_pdelay_response_fu_count)
{
    uint8_t err = err_successful;

    if (port_number > (NUMBER_OF_ETHERNET_PORTS - 1))
    {
        err = err_port_number_out_of_range;
    }
    if (err == err_successful)
    {
        *p_tx_pdelay_response_fu_count = s_cmlds_link_port_statistics_ds[port_number].tx_pdelay_response_fu_count;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_cmlds_tx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: update_time_value
 * Description  : Update the time value
 * Arguments    : instance      -   The instance for what the parameter should be changed
 *                seconds       -   The seconds value that should be set
 *                nanoseconds   -   The nanoseconds value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t update_time_value(uint8_t instance, uint32_t seconds, uint32_t nanoseconds)
{
    uint8_t         err             = err_successful;
    st_timestamp_t  new_time_value  = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (SYNC_SLAVE == g_sync_state[instance]))
    {
        err = err_instance_is_in_slave_state;
    }
    if (err == err_successful)
    {
        new_time_value.seconds_msb = 0;
        new_time_value.seconds_lsb = seconds;
        new_time_value.nanoseconds = nanoseconds;

        set_clock_value(SYNCRHONIZED_CLOCK_TIMER, &new_time_value);
    }

    return err;
}
/**********************************************************************************************************************
 * End of function update_time_value
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: read_time_value
 * Description  : Read the time value
 * Arguments    : instance      -   The instance for what the parameter should be read
 *                seconds       -   Pointer to read the seconds value
 *                nanoseconds   -   Pointer to read the nanoseconds value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t read_time_value(uint8_t instance, uint32_t* seconds, uint32_t* nanoseconds)
{
    uint8_t         err         = err_successful;
    st_timestamp_t  time_value  = {0};

    if (!((NUMBER_OF_INSTANCES -1) >= instance))
    {
        err = err_instance_not_valid;
    }
    if ((err == err_successful) && (s_default_ds[instance].instance_enabled == false))
    {
        err = err_instance_not_active;
    }
    if (err == err_successful)
    {
        get_clock_value(SYNCRHONIZED_CLOCK_TIMER, &time_value);

        *seconds     = time_value.seconds_lsb;
        *nanoseconds = time_value.nanoseconds;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function read_time_value
 *********************************************************************************************************************/
