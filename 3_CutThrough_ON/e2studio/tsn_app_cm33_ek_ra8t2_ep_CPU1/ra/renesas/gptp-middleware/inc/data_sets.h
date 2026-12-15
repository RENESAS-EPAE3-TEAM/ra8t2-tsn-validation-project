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
#include <stdint.h>
#include "types.h"
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef DATA_SETS_H_
#define DATA_SETS_H_

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/*Enum for configuration error types*/
typedef enum e_configuration_error_code_t
{
    err_successful = 0,
    err_instance_not_valid,
    err_instance_not_active,
    err_input_parameter_not_valid,
    err_parameter_already_set,
    err_port_number_out_of_range,
    err_ptp_port_not_enabled,
    err_ptp_port_state_not_valid,
    err_external_port_configuration_disabled,
    err_slave_port_already_set,
    err_domain_number_not_allowed,
    err_domain_number_already_set,
    err_use_mgt_settable_value_not_set,
    err_instance_is_in_slave_state,
    err_no_instance_match
}e_configuration_error_code_t;


/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: initialize_data_sets
 * Description  : Initializ the data set structures
 * Arguments    : instance  - The number of the ptp instance
 * Return Value : None
 *********************************************************************************************************************/
void initialize_data_sets (uint8_t instance);

/**********************************************************************************************************************
 * Function Name: read_number_ports
 * Description  : Read the number of ports from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_number_ports            -   Pointer to read the number opf ports
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 **********************************************************************************************************************/
uint8_t read_number_ports (uint8_t instance, uint8_t* p_number_ports);

/**********************************************************************************************************************
 * Function Name: read_clock_class
 * Description  : Read the current clock class value from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_clock_class             -   Pointer to read the clock class value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_clock_class (uint8_t instance, uint8_t* p_clock_class);

/**********************************************************************************************************************
 * Function Name: read_clock_accuracy
 * Description  : Read the current clock accuracy value from default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_clock_accuracy          -   Pointer to read the clock accuracy value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_clock_accuracy (uint8_t instance, uint8_t* p_clock_accuracy);

/**********************************************************************************************************************
 * Function Name: read_offset_scaled_log_variance
 * Description  : Read the current offset scaled log variance value from the default data set (defaultDS)
 * Arguments    : instance                      -   The ptp instance
 *                p_offset_scaled_log_variance  -   Pointer to read the offset scaled log variance value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_offset_scaled_log_variance (uint8_t instance, uint16_t * p_offset_scaled_log_variance);

/**********************************************************************************************************************
 * Function Name: update_priority1
 * Description  : Set the priority1 value
 * Arguments    : instance                  -   The ptp instance
 *                priority1                 -   The priority 1 value that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not activ
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_priority1 (uint8_t instance, uint8_t priority1);

/**********************************************************************************************************************
 * Function Name: read_priority1
 * Description  : Read the current priority1 value from the default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_priority1               -   Pointer to read the priority1 value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_priority1 (uint8_t instance, uint8_t * p_priority1);

/**********************************************************************************************************************
 * Function Name: update_priority2
 * Description  : Set the priority2 value
 * Arguments    : instance                  -   The ptp instance
 *                priority2                 -   The priority 2 value that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not activ
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_priority2 (uint8_t instance, uint8_t priority2);

/**********************************************************************************************************************
 * Function Name: read_priority2
 * Description  : Read the current priority2 value from the default data set (defaultDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_priority2               -   Pointer to read the priority2 value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_priority2 (uint8_t instance, uint8_t * p_priority2);

/**********************************************************************************************************************
 * Function Name: update_domain_number
 * Description  : Set a domain number for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                domain_number             -   The domain number that should be set
 * Return Value : err_successful            -   Value is set
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not activ
 *                err_value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_domain_number (uint8_t instance, uint8_t domain_number);

/**********************************************************************************************************************
 * Function Name: read_domain_number
 * Description  : Read the domain number value for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                p_domain_number           -   Pointer to read the domain number value
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_domain_number (uint8_t instance, uint8_t* p_domain_number);

/**********************************************************************************************************************
 * Function Name: refresh_domain_number
 * Description  : Refresh the domain number after configuration change from BMCA to external port configuration and
 *                vice versa
 * Arguments    : instance      -   The ptp instance
 *                domain_number -   The domain humber value that should be refreshed
 * Return Value : none
 *********************************************************************************************************************/
void refresh_domain_number (uint8_t instance, uint8_t domain_number);

/**********************************************************************************************************************
 * Function Name: update_external_port_configuration
 * Description  : Update external port configuration enable in default data set
 * Arguments    : instance              -   The ptp instance
 *                domain_number         -   The domain number for which external port configuration sould be set
 *                enable_disable        -   Enable or disable external port configuration
 * Return Value : successful            -   Value is set
 *                instance_not_valid    -   The selected instance is not valid
 *                instance_not_active   -   The selected instance is not activ
 *                value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_external_port_configuration (uint8_t instance, uint8_t domain_number, bool enable_disable);

/**********************************************************************************************************************
 * Function Name: read_external_port_configuration_enabled
 * Description  : Read the external port configuration enabled value for a ptp instance
 * Arguments    : instance                  -   The ptp instance
 *                p_enabled_disabled        -   Pointer to read if the external port configuration is enabled or not
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_external_port_configuration_enabled (uint8_t instance, bool * p_enabled_disabled);

/**********************************************************************************************************************
 * Function Name: refresh_external_port_configuration_change
 * Description  : Refresh the configured value after a configuration change between BMCA and external port
 *                configuration
 * Arguments    : instance          -   The ptp instance
 *                enable_disable    -   The value that was configured
 * Return Value : none
 *********************************************************************************************************************/
void refresh_external_port_configuration_change (uint8_t instance, bool enable_disable);

/**********************************************************************************************************************
 * Function Name: update_instance_enable
 * Description  : update insatance enable in default data set
 * Arguments    : instance              -   The ptp instance
 *                enable_disable        -   Enable or disable the instance
 * Return Value : successful            -   Value is set
 *                instance_not_valid    -   The selected instance is not valid
 *                instance_not_active   -   The selected instance is not activ
 *                value_already_set     -   The parameter that should be set is currently set
 *********************************************************************************************************************/
uint8_t update_instance_enable (uint8_t instance, bool enable_disable);

/**********************************************************************************************************************
 * Function Name: read_instance_enable
 * Description  : Read instance enable in default data set
 * Arguments    : instance                  -   The ptp instance
 *                enable_disable            -   Pointer to store enable_disable
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *********************************************************************************************************************/
uint8_t read_instance_enable(uint8_t instance, bool *enable_disable);

/**********************************************************************************************************************
 * Function Name: update_offset_from_master
 * Description  : Update the offset from master in the current data set (currentDS)
 * Warning      : OffsetFromMaster is an read only value. update_offset_from_master() is only called from inside the
 *                synchronization software
 * Arguments    : instance              -   The ptp instance
 *                offset_from_master    -   The current master offset
 * Return Value : none
 *********************************************************************************************************************/
void update_offset_from_master (uint8_t instance, int64_t offset_from_master);

/**********************************************************************************************************************
 * Function Name: read_offset_from_master
 * Description  : read the current offset from master value from the current data set (currentDS)
 * Arguments    : instance                  -   The ptp instance
 *                offset                    -   Pointer to read the current offset from master
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   The selected instance is not valid
 *                err_instance_not_active   -   The selected instance is not active
 *********************************************************************************************************************/
uint8_t read_offset_from_master (uint8_t instance, time_interval_t* offset);

/**********************************************************************************************************************
 * Function Name: update_parent_port_identity
 * Description  : Update the parent port identity
 * Warning      : Parent port identity is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                p_parent_port_identity    -   The parent port identity of the device connected to the slave port
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_parent_port_identity (uint8_t instance, st_port_identity_t * p_parent_port_identity);

/**********************************************************************************************************************
 * Function Name: read_parent_port_identity
 * Description  : read the parent port identity value of the parent parameter dats set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_parent_port_identity    -   Pointer to read the parent port identity
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_parent_port_identity (uint8_t instance, st_port_identity_t * p_parent_port_identity);

/**********************************************************************************************************************
 * Function Name: update_cumulative_rate_ratio
 * Description  : Update the cumulative rate ratio
 * Warning      : Cumulative rate ratio is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                cumulative_rate_reatio    -   The cumulative rate ratio measured on the slave port
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_cumulative_rate_ratio (uint8_t instance, int32_t cumulative_rate_ratio);

/**********************************************************************************************************************
 * Function Name: read_cumulative_rate_ratio
 * Description  : Read the cumulative rate ratio in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_cumulative_rate_ratio   -   Pointer to read the cumulative rate ratio
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_cumulative_rate_ratio (uint8_t instance, int32_t * p_cumulative_rate_ratio);

/**********************************************************************************************************************
 * Function Name: update_grand_master_identity
 * Description  : Update the grandmaster identity
 * Warning      : Grandmaster identity is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                cumulative_rate_reatio    -   The cumulative rate ratio measured on the slave port
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_identity (uint8_t instance, st_clock_identity_t * p_grand_master_identity);

/**********************************************************************************************************************
 * Function Name: read_grand_master_identity
 * Description  : Read the grandmaster identity in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_cumulative_rate_ratio   -   Pointer to read the cumulative rate ratio
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_identity (uint8_t instance, st_clock_identity_t * p_grand_master_identity);

/**********************************************************************************************************************
 * Function Name: update_grandmaster_clock_quality
 * Description  : Update the grandmaster clock quality
 * Warning      : Grandmaster clock quality is read only. These function is only used from inside the stack.
 * Arguments    : instance                      -   The ptp instance
 *                p_grandmaster_clock_quality   -   The grandmaster clock quality
 * Return Value : err_successful                -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_clock_quality (uint8_t instance, st_clock_quality_t * p_grandmaster_clock_quality);

/**********************************************************************************************************************
 * Function Name: read_grandmaster_clock_class
 * Description  : Read the grandmaster clock class value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_clock_class (uint8_t instance, uint8_t * p_grandmaster_clock_class);

/**********************************************************************************************************************
 * Function Name: read_grandmaster_clock_accuracy
 * Description  : Read the grandmaster clock accuracy value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_clock_accuracy (uint8_t instance, uint8_t * p_grandmaster_clock_accuracy);

/**********************************************************************************************************************
 * Function Name: read_grandmaster_offset_scaled_log_variance
 * Description  : Read the grandmaster offset scaled log variance value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_clock_class -   Pointer to read the grandmaster clock class
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_offset_scaled_log_variance (uint8_t instance, \
        uint16_t * p_grandmaster_offset_scaled_log_variance);

/**********************************************************************************************************************
 * Function Name: update_grandmaster_priority1
 * Description  : Update the grandmaster priority 1
 * Warning      : Grandmaster priority 1 is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                priority1         -   The grandmasterpriority 1 value
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_priority1 (uint8_t instance, uint8_t priority1);

/**********************************************************************************************************************
 * Function Name: update_grandmaster_priority2
 * Description  : Update the grandmaster priority 2
 * Warning      : Grandmaster priority 2 is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                priority2         -   The grandmasterpriority 2 value
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_grandmaster_priority2 (uint8_t instance, uint8_t priority2);

/**********************************************************************************************************************
 * Function Name: read_grandmaster_priority1
 * Description  : Read the grandmaster priority 1 value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority1   -   Pointer to read the grandmaster priority 1
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_priority1 (uint8_t instance, uint8_t * p_grandmaster_priority1);

/**********************************************************************************************************************
 * Function Name: read_grandmaster_priority2
 * Description  : Read the grandmaster priority 2 value in the parent parameter data set (parentDS)
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority2   -   Pointer to read the grandmaster priority 2
 * Return Value : err_successful            -   Value is read
 *                err_instance_not_valid    -   Invalid instance value
 *                err_instance_not_active   -   The Instance is not active
 *********************************************************************************************************************/
uint8_t read_grandmaster_priority2 (uint8_t instance, uint8_t * p_grandmaster_priority2);

/**********************************************************************************************************************
 * Function Name: update_ptp_port_enable
 * Description  : Update ptp port enable for the associated port and instance
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                port_state                    -   The port state that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_enable_ptp_port (uint8_t instance, uint16_t port_number, bool enable_disable);

/**********************************************************************************************************************
 * Function Name: read_enable_ptp_port
 * Description  : Read the value if a ptp port is enabled in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_enabled_disabled            -   Pointer to read the ptp enabled status
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_enable_ptp_port (uint8_t instance, uint16_t port_number, bool * p_enable_disable);

/**********************************************************************************************************************
 * Function Name: update_delay_mechanism
 * Description  : Update the delay mechanism in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                delay_mechanism               -   The delay_mechanism that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_input_parameter_not_valid -   The input parameter is not valid
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_delay_mechanism (uint8_t instance, uint16_t port_number, e_delay_mechanism_t delay_mechanism);

/**********************************************************************************************************************
 * Function Name: read_delay_mechanism
 * Description  : Read the delay mechanism in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_delay_mechanism             -   Pointer to read the delay mechanism
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_delay_mechanism (uint8_t instance, uint16_t port_number, e_delay_mechanism_t * p_delay_mechanism);

/**********************************************************************************************************************
 * Function Name: update_mean_link_delay_thresh
 * Description  : Update the mean link delay threshold in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                mean_link_delay_thresh        -   The mean link delay threshold that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mean_link_delay_thresh (uint8_t instance, uint16_t port_number, uint32_t mean_link_delay_thresh);

/**********************************************************************************************************************
 * Function Name: read_mean_link_delay_thresh
 * Description  : Read the delay mechanism in the port data set (portDS)
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ehternet port number
 *                p_delay_mechanism     -   Pointer to read the delay mechanism
 * Return Value : err_successful        -   Value is read
 *********************************************************************************************************************/
uint8_t read_mean_link_delay_thresh (uint8_t instance, uint16_t port_number, \
        uint32_t * p_mean_link_delay_thresh);

/**********************************************************************************************************************
 * Function Name: update_initial_log_announce_interval
 * Description  : Update the intital log announce interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log sync interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t log_announce_interval);

/**********************************************************************************************************************
 * Function Name: read_initial_log_announce_interval
 * Description  : Read the initial log announce inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_announce_interval       -   The read initial log announce interval
 * Return Value : err_successful                -   Read value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t* p_log_announce_interval);

/**********************************************************************************************************************
 * Function Name: update_current_log_announce_interval
 * Description  : Update the current log announce interval
 * Warning      : Current log announce interval is read only. These function is only used from inside the stack.
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_announce_interval       -   The current log announce interval
 * Return Value : err_successful                -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t log_announce_interval);

/**********************************************************************************************************************
 * Function Name: read_current_log_announce_interval
 * Description  : Read the current log announce interval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_announce_interval       -   The read current log announce interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t* p_log_announce_interval);

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_announce_interval
 * Description  : Set or unset if a management settable log announce interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_announce_interval
 * Description  : Read the use mgt settable log announce interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log announce interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused);

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_announce_interval
 * Description  : Set a management log announce interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_announce_interval                 -   Log Announce Interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_instance_not_active               -   The Instance is not active
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_use_mgt_settable_value_not_set    -   If the associated use value is not set to use
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_announce_interval);

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_announce_interval
 * Description  : Read the mgt settable log announce interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read mgt settable log announce interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_announce_interval);

/**********************************************************************************************************************
 * Function Name: update_announce_receipt_timeout
 * Description  : Update the announce receipt timeout in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                announce_receipt_timeout      -   The announce receipt timeout value that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_announce_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t announce_receipt_timeout);

/**********************************************************************************************************************
 * Function Name: read_announce_receipt_timeout
 * Description  : Read the announce receipt timeout value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read announce receipt timeout
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_announce_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t* p_announce_receipt_timeout);

/**********************************************************************************************************************
 * Function Name: update_initial_log_sync_interval
 * Description  : Update the intital log sync interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log sync interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval);

/**********************************************************************************************************************
 * Function Name: read_initial_log_sync_interval
 * Description  : Read the initial log sync inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_sync_interval           -   The read initial log sync interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);

/**********************************************************************************************************************
 * Function Name: update_current_log_sync_interval
 * Description  : Update the current log sync interval
 * Warning      : Current log sync interval is read only. These function is only used from inside the stack.
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                log_sync_interval -   The current log announce interval
 * Return Value : err_successful    -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval);

/**********************************************************************************************************************
 * Function Name: read_current_log_sync_interval
 * Description  : Read the current log sync inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_sync_interval           -   The read current log sync interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_sync_interval
 * Description  : Set or unset if a management settable log sync interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_sync_interval
 * Description  : Read the use mgt settable log sync interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log sync interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused);

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_sync_interval
 * Description  : Set a management log sync interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_sync_interval                     -   Log Sync Interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_instance_not_active               -   The Instance is not active
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_use_mgt_settable_value_not_set    -   If the associated use value is not set to use
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval);

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_sync_interval
 * Description  : Read the mgt settable log sync interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_log_sync_interal            -   Pointer to read mgt settable log sync interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/

uint8_t read_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);
/**********************************************************************************************************************
 * Function Name: update_sync_receipt_timeout
 * Description  : Update the sync receipt timeout in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                announce_receipt_timeout      -   The sync receipt timeout value that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_sync_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t sync_receipt_timeout);

/**********************************************************************************************************************
 * Function Name: read_sync_receipt_timeout
 * Description  : Read the sync receipt timeout value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_sync_receipt_timeout        -   Pointer to read sync receipt timeout
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_sync_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t* p_sync_receipt_timeout);

/**********************************************************************************************************************
 * Function Name: update_initial_log_pdelay_req_interval
 * Description  : Update the intital log pdelay request interval for the associated instance and port
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                log_sync_interval             -   The log pdelay request interval that should be set
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_request_interval);

/**********************************************************************************************************************
 * Function Name: read_initial_log_pdelay_req_interval
 * Description  : Read the initial log pdelay request inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_pdelay_req_interval     -   The read initial log pdelay request interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t* p_log_pdelay_req_interval);

/**********************************************************************************************************************
 * Function Name: update_current_log_pdelay_req_interval
 * Description  : Update the current log pdelay request interval
 * Warning      : Current log pdelay request interval is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                log_pdelay_req_interval   -   The current log pdelay request interval
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_current_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_req_interval);

/**********************************************************************************************************************
 * Function Name: read_current_log_pdelay_req_interval
 * Description  : Read the initial log pdelay request inerval
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_log_pdelay_req_interval     -   The read current log pdelay request interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t* p_log_pdelay_req_interval);

/**********************************************************************************************************************
 * Function Name: update_use_mgt_settable_log_pdelay_req_interval
 * Description  : Set or unset if a management settable log pdelay request interval should be used
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                use_unuse                     -   If a management settable value should be used or not
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_use_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/**********************************************************************************************************************
 * Function Name: read_use_mgt_settable_log_pdelay_req_interval
 * Description  : Read the use mgt settable log pdelay request interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_used_unused                 -   Pointer to read use mgt settable log pdelay request interval
 * Return Value : err_successful                -   Set value
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_use_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused);

/**********************************************************************************************************************
 * Function Name: update_mgt_settable_log_pdelay_req_interval
 * Description  : Set a management log pdelay request interval
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ethernet port number
 *                log_sync_interval                     -   Log pdelay request interval
 * Return Value : err_successful                        -   Value is set
 *                err_instance_not_valid                -   Invalid instance value
 *                err_instance_not_active               -   The Instance is not active
 *                err_port_number_of_of_range           -   A port number out of range is used
 *                err_use_mgt_settable_value_not_set    -   If the associated use value is not set to use
 *                err_parameter_already_set             -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_req_interval);

/**********************************************************************************************************************
 * Function Name: read_mgt_settable_log_pdelay_req_interval
 * Description  : Read the mgt settable log pdelay request interval value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_log_pdelay_req_interval     -   Pointer to read mgt settable log pdelay request interval
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   The selected instance is not valid
 *                err_instance_not_active       -   The selected instance is not active
 *                err_port_number_out_of_range  -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_pdelay_req_interval);

/**********************************************************************************************************************
 * Function Name: read_initial_log_gptp_capable_message_interval
 * Description  : Read the initial log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptp_capable_message_interval   -   Pointer to read the initial current log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_instance_not_active               -   The selected instance is not active
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptp_capable_message_interval);

/**********************************************************************************************************************
 * Function Name: read_initial_log_gptp_capable_message_interval
 * Description  : Read the initial log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptp_capable_message_interval   -   Pointer to read the initial current log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_instance_not_active               -   The selected instance is not active
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_initial_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptp_capable_message_interval);

/**********************************************************************************************************************
 * Function Name: update_current_log_gptp_capable_message_interval
 * Description  : Update the current log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                          -   The ptp instance
 *                port_number                       -   The ehternet port number
 *                log_ptp_capable_message_interval  -   New current gptp capable message interval
 * Return Value : err_successful                    -   Value is read
 *                err_instance_not_valid            -   The selected instance is not valid
 *                err_instance_not_active           -   The selected instance is not active
 *                err_port_number_out_of_range      -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t update_current_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t log_gptp_capable_message_interval);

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
    int8_t log_gptp_capable_message_interval);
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
uint8_t update_use_mgt_settable_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, bool use_unuse);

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
    int8_t log_gptp_capable_message_interval);

/**********************************************************************************************************************
 * Function Name: read_current_log_gptp_capable_message_interval
 * Description  : Read the current log gptp capable message interval in the port parameter data set (portDS)
 * Arguments    : instance                              -   The ptp instance
 *                port_number                           -   The ehternet port number
 *                p_log_gptpcapable_message_interval    -   Pointer to read the current current log gptp capable
 *                                                          message interval
 * Return Value : err_successful                        -   Value is read
 *                err_instance_not_valid                -   The selected instance is not valid
 *                err_instance_not_active               -   The selected instance is not active
 *                err_port_number_out_of_range          -   The selected port number is out of range
 *********************************************************************************************************************/
uint8_t read_current_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptpcapable_message_interval);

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
    int8_t * p_log_gptpcapable_message_interval);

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
uint8_t read_use_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused);


/**********************************************************************************************************************
 * Function Name: update_allowed_lost_responses
 * Description  : Update the limit of allowed lost pdelay responses
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                allowed_lost_responses        -   The value for allowed lost pdelay responses
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_allowed_lost_responses (uint8_t instance, uint16_t port_number, uint8_t allowed_lost_responses);

/**********************************************************************************************************************
 * Function Name: read_allowed_lost_responses
 * Description  : Read the allowed lost pdelay responses value in the port data set (portDS)
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ehternet port number
 *                p_allowed_lost_responses  -   Pointer to read the allowed lost pdelay responses value
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_allowed_lost_responses (uint8_t instance, uint16_t port_number, uint8_t * p_allowed_lost_responses);

/**********************************************************************************************************************
 * Function Name: update_allowed_lost_responses
 * Description  : Update the limit of allowed lost pdelay responses
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                allowed_lost_responses        -   The value for allowed lost pdelay responses
 * Return Value : err_successful                -   Value is set
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *                err_parameter_already_set     -   The parameter is already set
 *********************************************************************************************************************/
uint8_t update_allowed_faults (uint8_t instance, uint16_t port_number, uint8_t allowed_faults);

/**********************************************************************************************************************
 * Function Name: read_allowed_faults
 * Description  : Read the allowed faults value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_allowed_faults              -   Pointer to read the allowed faults value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_allowed_faults (uint8_t instance, uint16_t port_number, uint8_t * p_allowed_faults);

/**********************************************************************************************************************
 * Function Name: read_gptp_capable_receipt_timeout
 * Description  : Read the allowed faults value in the port data set (portDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_allowed_faults              -   Pointer to read the allowed faults value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_gptp_capable_receipt_timeout(uint8_t instance, uint16_t port_number, \
    uint8_t * p_gptp_capable_receipt_timeout);

/**********************************************************************************************************************
 * Function Name: update_rx_sync_count
 * Description  : Update the rx sync count value of the port statistics data set (portStatisticsDS) and increment the
 *                value by 1
 * Warning      : Rx sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_sync_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_rx_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_sync_count);

/**********************************************************************************************************************
 * Function Name: update_rx_one_step_sync_count
 * Description  : Update the rx one step sync count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx one step sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_one_step_sync_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_rx_one_step_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_one_step_sync_count);

/**********************************************************************************************************************
 * Function Name: update_rx_follow_up_count
 * Description  : Update the rx follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_follow_up_count (uint8_t instance, uint32_t port_number);

/**********************************************************************************************************************
 * Function Name: read_rx_follow_up_count
 * Description  : Read the rx follow up count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_follow_up_count          -   Pointer to read the rx follow up count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_follow_up_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_follow_up_count);

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_request_count
 * Description  : Update the rx pdelay request count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_request_count (uint8_t instance, uint32_t port_number);

/**********************************************************************************************************************
 * Function Name: read_rx_pdelay_request_count
 * Description  : Read the rx pdelay request count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_pdelay_request_count     -   Pointer to read the rx pdelay request count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_pdelay_request_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_request_count);

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_response_count
 * Description  : Update the rx pdelay response count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_response_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_rx_pdelay_response_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_response_count);

/**********************************************************************************************************************
 * Function Name: update_rx_pdelay_response_fu_count
 * Description  : Update the rx pdelay response follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx pdelay response follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_pdelay_response_fu_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_rx_pdelay_response_fu_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_pdelay_response_fu_count);

/**********************************************************************************************************************
 * Function Name: update_rx_announce_count
 * Description  : Update the rx announce count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx announce count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_announce_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_rx_announce_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_announce_count);

/**********************************************************************************************************************
 * Function Name: update_rx_ptp_packet_discard_count
 * Description  : Update the rx ptp packet discard count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Rx ptp packet discard count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_rx_ptp_packet_discard_count (uint8_t instance, uint32_t port_number);

/**********************************************************************************************************************
 * Function Name: read_rx_ptp_packet_discard_count
 * Description  : read the rx ptp packet discard count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_rx_ptp_packet_discard_count -   Pointer to read the rx ptp packet discard count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_rx_ptp_packet_discard_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_ptp_packet_discard_count);

/**********************************************************************************************************************
 * Function Name: update_sync_receipt_timeout_count
 * Description  : Update the sync receipt timeout count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Sync receipt timeout count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_sync_receipt_timeout_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_sync_receipt_timeout_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_sync_receipt_timeout_count);

/**********************************************************************************************************************
 * Function Name: update_announce_receipt_timeout_count
 * Description  : Update the announce receipt timeout count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Announce receipt timeout count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_announce_receipt_timeout_count (uint8_t instance, uint32_t port_number);

/**********************************************************************************************************************
 * Function Name: read_announce_receipt_timeout_count
 * Description  : read the announce receipt timeout count value of the statistics port dats set (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_sync_receipt_timeout_count  -   Pointer to read the announce receipt timeout count value
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_announce_receipt_timeout_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_announce_receipt_timeout_count);

/**********************************************************************************************************************
 * Function Name: update_pdelay_allowed_lost_responses_excceded_count
 * Description  : Update the pdelay allowed lost responses excceded count value of the port statistics data set
 *                (portStatisticsDS) and increment the value by 1
 * Warning      : Announce receipt timeout count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_pdelay_allowed_lost_responses_excceded_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_pdelay_allowed_lost_responses_exceeded_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_pdelay_allowed_lost_responses_exceeded_count);

/**********************************************************************************************************************
 * Function Name: update_tx_sync_count
 * Description  : Update the tx sync count value of the port statistics data set (portStatisticsDS) and increment the
 *                value by 1
 * Warning      : Sync tx count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_sync_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_sync_count);

/**********************************************************************************************************************
 * Function Name: update_tx_one_step_sync_count
 * Description  : Update the tx one step sync count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : Tx one step sync count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_one_step_sync_count (uint8_t instance, uint32_t port_number);

/**********************************************************************************************************************
 * Function Name: read_tx_one_step_sync_count
 * Description  : read the tx one step sync count value of the statistics port dats set
 *                (portStatisticsDS)
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ehternet port number
 *                p_tx_sync_count               -   Pointer to read the tx one step sync count
 * Return Value : err_successful                -   Value is read
 *                err_instance_not_valid        -   Invalid instance value
 *                err_instance_not_active       -   The Instance is not active
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_tx_one_step_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_one_step_sync_count);

/**********************************************************************************************************************
 * Function Name: update_tx_follow_up_count
 * Description  : Update the tx follow up count value of the port statistics data set (portStatisticsDS) and increment
 *                the value by 1
 * Warning      : Tx follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_follow_up_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_follow_up_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_follow_up_count);

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_request_count
 * Description  : Update the tx pdelay request count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : tx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_request_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_pdelay_request_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_request_count);

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_response_count
 * Description  : Update the tx pdelay response count value of the port statistics data set (portStatisticsDS) and
 *                increment the value by 1
 * Warning      : Tx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_response_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_pdelay_response_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_response_count);

/**********************************************************************************************************************
 * Function Name: update_tx_pdelay_response_fu_count
 * Description  : Update the tx pdelay response follow up count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Tx pdelay response follow up count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_pdelay_response_fu_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_pdelay_response_fu_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_tx_pdelay_response_fu_count);

/**********************************************************************************************************************
 * Function Name: update_tx_announce_count
 * Description  : Update the tx announce count value of the port statistics data set (portStatisticsDS)
 *                and increment the value by 1
 * Warning      : Tx announce count is read only. These function is only used from inside the stack.
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 * Return Value : err_successful            -   Set value
 *********************************************************************************************************************/
uint8_t update_tx_announce_count (uint8_t instance, uint32_t port_number);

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
uint8_t read_tx_announce_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_announce_count);

/**********************************************************************************************************************
 * Function Name: update_desired_port_state
 * Description  : Update the desired port state if external port configuration is used
 * Arguments    : instance                                  -   The ptp instance
 *                port_number                               -   The ethernet port number
 *                port_state                                -   The port state that should be set
 * Return Value : err_successful                            -   Value is set
 *                err_instance_not_valid                    -   Invalid instance value
 *                err_instance_not_active                   -   The Instance is not active
 *                err_external_port_configuration_disabled  -   The function external port configuration is disabled
 *                err_port_number_of_of_range               -   A port number out of range is used
 *                err_ptp_port_not_enabled                  -   PTP is not enabled for the port
 *                err_ptp_port_state_not valid              -   An invalid port state should be set
 *                err_parameter_already_set                 -   The parameter is already set
 *
 *********************************************************************************************************************/
uint8_t update_desired_port_state (uint8_t instance, uint16_t port_number, e_port_state_t port_state);

/**********************************************************************************************************************
 * Function Name: read_cmlds_default_ds_number_link_ports
 * Description  : Read the number of ports that can use cmlds
 * Arguments    : p_number_link_ports   -   pointer to read the number of link ports
 * Return Value : err_successful        -   value is read
 *********************************************************************************************************************/
uint8_t read_cmlds_default_ds_number_link_ports (uint16_t * p_number_link_ports);

/**********************************************************************************************************************
 * Function Name: update_cmlds_link_port_enable
 * Description  : Update the limit of allowed faults that idicates that a port is no longer asCapable
 * Warning      : Cmlds link port enable is read only. These function is only used from inside the stack.
 * Arguments    : port_number                   -   The ethernet port number
 *                enable_disable                -   Enable or disable cmlds for the port
 * Return Value : err_successful                -   Set value
 *********************************************************************************************************************/
uint8_t update_cmlds_link_port_enable (uint16_t port_number, bool enable_disable);

/**********************************************************************************************************************
 * Function Name: read_cmlds_link_port_enable
 * Description  : Read the cmlds link port enable value in the port data set (portDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_enable_disable              -   Pointer to read the cmlds link port enable value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_out_of_range  -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_link_port_enable (uint16_t port_number, bool * p_enable_disable);

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_request_count
 * Description  : Update the rx cmlds pdelay request count
 * Warning      : Cmlds rx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_request_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_request_count
 * Description  : Read the cmlds rx pdelay request count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_request_count     -   Pointer to read the rx pdelay request count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_request_count (uint16_t port_number, uint32_t * p_rx_pdelay_request_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_response_count
 * Description  : Update the rx cmlds pdelay response count
 * Warning      : Cmlds rx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_response_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_response_count
 * Description  : Read the cmlds rx pdelay response count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_count    -   Pointer to read the rx pdelay response count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_response_count (uint16_t port_number, uint32_t * p_rx_pdelay_response_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_pdelay_response_fu_count
 * Description  : Update the rx cmlds pdelay response follow up count
 * Warning      : Cmlds rx pdelay response follow up count is read only. These function is only used from inside the
 *                stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_pdelay_response_fu_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_pdelay_response_fu_count
 * Description  : Read the cmlds rx pdelay response follow up count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_pdelay_response_count    -   Pointer to read the rx pdelay response follow up count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_pdelay_response_fu_count (uint16_t port_number, uint32_t * p_rx_pdelay_response_fu_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_rx_ptp_packet_discard_count
 * Description  : Update the cmlds ptp packet dicard count
 * Warning      : Cmlds rx ptp packet discard count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_rx_ptp_packet_discard_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_rx_ptp_packet_discard_count
 * Description  : Read the cmlds rx pdelay response follow up count value of the cmlds link port statistics dats set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_rx_ptp_packet_discard_count -   Pointer to read the rx ptp packet discard count value
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_rx_ptp_packet_discard_count (uint16_t port_number, uint32_t * p_rx_ptp_packet_discard_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_pdelay_allowed_lost_responses_exceeded_count
 * Description  : Update the cmlds pdelay allowed lost responses excceded count
 * Warning      : Cmlds pdelay allowed lost responses exceeded count is read only. These function is only used from
 *                inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_pdelay_allowed_lost_responses_exceeded_count (uint16_t port_number);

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
uint8_t read_cmlds_pdelay_allowed_lost_responses_exceeded_count (uint16_t port_number, \
        uint32_t * p_rx_pdelay_allowed_lost_responses_excceded_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_request_count
 * Description  : Update the tx cmlds pdelay request count
 * Warning      : Cmlds tx pdelay request count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_request_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_rsquest_count
 * Description  : Read the cmlds tx pdelay request count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_request_count     -   Pointer to read the tx pdelay request count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_request_count (uint16_t port_number, uint32_t * p_tx_pdelay_request_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_response_count
 * Description  : Update the tx cmlds pdelay response count
 * Warning      : Cmlds tx pdelay response count is read only. These function is only used from inside the stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_response_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_response_count
 * Description  : Read the cmlds tx pdelay response count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_count    -   Pointer to read the tx pdelay response count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_response_count (uint16_t port_number, uint32_t * p_tx_pdelay_response_count);

/**********************************************************************************************************************
 * Function Name: update_cmlds_tx_pdelay_response_fu_count
 * Description  : Update the tx cmlds pdelay response follow up count
 * Warning      : Cmlds tx pdelay response follow up count is read only. These function is only used from inside the
 *                stack.
 * Arguments    : port_number       -   The ehternet port number
 * Return Value : err_successful    -   Value is updated
 *********************************************************************************************************************/
uint8_t update_cmlds_tx_pdelay_response_fu_count (uint16_t port_number);

/**********************************************************************************************************************
 * Function Name: read_cmlds_tx_pdelay_response_fu_count
 * Description  : Read the cmlds tx pdelay response count value of the cmlds link port statistics data set
 *                (cmldsLinkPortStatisticsDS)
 * Arguments    : port_number                   -   The ehternet port number
 *                p_tx_pdelay_response_fu_count -   Pointer to read the tx pdelay response follow up count
 * Return Value : err_successful                -   Value is read
 *                err_port_number_of_of_range   -   A port number out of range is used
 *********************************************************************************************************************/
uint8_t read_cmlds_tx_pdelay_response_fu_count (uint16_t port_number, uint32_t * p_tx_pdelay_response_fu_count);

/**********************************************************************************************************************
 * Function Name: update_time_value
 * Description  : Update the time value
 * Arguments    : instance      -   The instance for what the parameter should be changed
 *                seconds       -   The seconds value that should be set
 *                nanoseconds   -   The nanoseconds value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t update_time_value ( uint8_t instance, uint32_t seconds, uint32_t nanoseconds);


/**********************************************************************************************************************
 * Function Name: read_time_value
 * Description  : Read the time value
 * Arguments    : instance      -   The instance for what the parameter should be read
 *                seconds       -   Pointer to read the seconds value
 *                nanoseconds   -   Pointer to read the nanoseconds value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t read_time_value (uint8_t instance, uint32_t* seconds, uint32_t* nanoseconds);

#endif /*DATA_SETS_H_*/
