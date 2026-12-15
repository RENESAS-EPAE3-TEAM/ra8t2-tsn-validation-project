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
 * File Name    : r_ptp_configuration_api.c
 * Version      : 0.01
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "r_ptp_configuration_api.h"
#include "data_sets.h"
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Local Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Private (static) variables and functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * End of function set_instance_enable
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_priority_1
 * Description  : Set the priority 1 value
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                priority1         -   The priority1 value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_priority_1(uint8_t instance, uint8_t priority1)
{
    return update_priority1(instance - 1, priority1);
}
/**********************************************************************************************************************
 * End of function set_priority_1
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_priority_2
 * Description  : Set the priority 2 value
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                priority2         -   The priority2 value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_priority_2(uint8_t instance, uint8_t priority2)
{
    return update_priority2(instance - 1, priority2);
}
/**********************************************************************************************************************
 * End of function set_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_domain_number
 * Description  : Set the domain number value
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                priority2         -   The domain number value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_domain_number(uint8_t instance, uint8_t domain_number)
{
    return update_domain_number(instance - 1, domain_number);
}
/**********************************************************************************************************************
 * End of function set_domain_number
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_external_port_configuration_enabled
 * Description  : Enable or disable the external port configuration mode
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                enable_disable    -   Enable or disable the external port configuration
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_external_port_configuration_enabled(uint8_t instance, uint8_t domain_number, bool enable_disable)
{
    return update_external_port_configuration(instance - 1, domain_number, enable_disable);
}
/**********************************************************************************************************************
 * End of function set_external_port_configuration_enabled
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_instance_enable
 * Description  : Enable or disable the external port configuration mode
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                enable_disable    -   Enable or disable the external port configuration
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_instance_enable(uint8_t instance, bool enable_disable)
{
    return update_instance_enable(instance - 1, enable_disable);
}

/**********************************************************************************************************************
 * Function Name: set_enable_ptp_port
 * Description  : Enable or disable a ethernet port for ptp
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                port_number       -   The port number of the ethernet port that should be enabled for ptp
 *                enable_disable    -   Enable or disable the ptp for the associated ethernet port
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_enable_ptp_port(uint8_t instance, uint16_t port_number, bool enable_disable)
{
    return update_enable_ptp_port(instance - 1, port_number - 1, enable_disable);
}
/**********************************************************************************************************************
 * End of function set_enable_ptp_port
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_delay_mechanism
 * Description  : Set the delay mechanism
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                port_number       -   The port number of the ethernet port that should be enabled for ptp
 *                delay_mechanism   -   The delay mechanism that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_delay_mechanism (uint8_t instance, uint16_t port_number, uint8_t delay_mechanism)
{
    /*Cast from uint8_t to enumeration. Is okay, because value is checked within the function*/
    return update_delay_mechanism( instance - 1, port_number - 1, (e_delay_mechanism_t)delay_mechanism);
}

/**********************************************************************************************************************
 * Function Name: set_mean_link_delay_threshold
 * Description  : Set the mean link delay threshold
 * Arguments    : instance                  -   The instance for what the parameter should be changed
 *                port_number               -   The port number of the ethernet port that should be enabled for ptp
 *                mean_link_delay_thresh    -   The mean link delay threshold that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_mean_link_delay_threshold (uint8_t instance, uint16_t port_number, uint32_t mean_link_delay_thresh)
{
    return update_mean_link_delay_thresh(instance - 1, port_number - 1, mean_link_delay_thresh);
}

/**********************************************************************************************************************
 * Function Name: set_initial_log_announce_interval
 * Description  : Set the initial log announce interval
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                enable_disable    -   The value for the log announce interavl
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_initial_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t log_announce_interval)
{
    return update_initial_log_announce_interval(instance - 1, port_number - 1, log_announce_interval);
}
/**********************************************************************************************************************
 * End of function set_initial_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_use_mgt_settable_log_announce_interval
 * Description  : Set if the managment settable log announce interval should be used or not
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                use_unuse         -   Use ur unuse the management settable log announce interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_use_mgt_settable_log_announce_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    return update_use_mgt_settable_log_announce_interval(instance - 1, port_number - 1, use_unuse);
}
/**********************************************************************************************************************
 * End of function set_use_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_mgt_settable_log_announce_interval
 * Description  : Set a log announce interval
 * Arguments    : instance              -   The instance for what the parameter should be set
 *                port_number           -   The port number of the ethernet port
 *                log_announce_interval -   The log announce interval that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_mgt_settable_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t log_announce_interval)
{
    return update_mgt_settable_log_announce_interval(instance - 1, port_number - 1, log_announce_interval);
}
/**********************************************************************************************************************
 * End of function set_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_announce_receipt_timeout
 * Description  : Set the announce receipt timeout
 * Arguments    : instance           -   The instance for what the parameter should be set
 *                port_number        -   The port number of the ethernet port
 *                receipt_timeout    -   The announce receipt timeout factor that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_announce_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t receipt_timeout)
{
    return update_announce_receipt_timeout(instance - 1, port_number - 1, receipt_timeout);
}
/**********************************************************************************************************************
 * End of function set_announce_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_sync_receipt_timeout
 * Description  : Set the announce receipt timeout
 * Arguments    : instance           -   The instance for what the parameter should be set
 *                port_number        -   The port number of the ethernet port
 *                receipt_timeout    -   The sync receipt timeout factor that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_sync_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t receipt_timeout)
{
    return update_sync_receipt_timeout(instance - 1, port_number - 1, receipt_timeout);
}
/**********************************************************************************************************************
 * End of function set_announce_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_initial_log_sync_interval
 * Description  : Set the initial log sync interval
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port to set the log sync interval
 *                enable_disable    -   The value for the log sync interavl
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_initial_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval)
{
    return update_initial_log_sync_interval(instance - 1, port_number - 1, log_sync_interval);
}
/**********************************************************************************************************************
 * End of function set_initial_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_use_mgt_settable_log_sync_interval
 * Description  : Set if the managment settable log sync interval should be used or not
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                use_unuse         -   Use ur unuse the management settable log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_use_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    return update_use_mgt_settable_log_sync_interval(instance - 1, port_number - 1, use_unuse);
}
/**********************************************************************************************************************
 * End of function set_use_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_mgt_settable_log_sync_interval
 * Description  : Set a log sync interval
 * Arguments    : instance              -   The instance for what the parameter should be set
 *                port_number           -   The port number of the ethernet port
 *                log_sync_interval -   The log sync interval that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t log_sync_interval)
{
    return update_mgt_settable_log_sync_interval(instance - 1, port_number - 1, log_sync_interval);
}
/**********************************************************************************************************************
 * End of function set_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_initial_log_pdelay_req_interval
 * Description  : Set the initial log pdelay request interval
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port to set the log pdelay request interval
 *                enable_disable    -   The value for the log pdelay request interavl
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, int8_t log_pdelay_req_interval)
{
    return update_initial_log_pdelay_req_interval(instance - 1, port_number - 1, log_pdelay_req_interval);
}
/**********************************************************************************************************************
 * End of function set_initial_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_use_mgt_settable_log_pdelay_req_interval
 * Description  : Set if the managment settable log pdelay request interval should be used or not
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                use_unuse         -   Use ur unuse the management settable log pdelay request interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_use_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    return update_use_mgt_settable_log_pdelay_req_interval(instance - 1, port_number - 1, use_unuse);
}
/**********************************************************************************************************************
 * End of function set_use_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_mgt_settable_log_pdelay_req_interval
 * Description  : Set a log pdelay request interval
 * Arguments    : instance                  -   The instance for what the parameter should be set
 *                port_number               -   The port number of the ethernet port
 *                log_pdelay_req_interval   -   The log pdelay request interval that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t log_pdelay_req_interval)
{
    return update_mgt_settable_log_pdelay_req_interval(instance - 1, port_number - 1, log_pdelay_req_interval);
}
/**********************************************************************************************************************
 * End of function set_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_initial_log_gptp_capable_message_interval
 * Description  : Set the initial log gptp capable message interval
 * Arguments    : instance                           -   The instance for what the parameter should be set
 *                port_number                        -   The port number of the ethernet port to set the log gptp capable message interval
 *                log_gptp_capable_message_interval  -   The value for the log gptp capable message interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_initial_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, int8_t log_gptp_capable_message_interval)
{
    return update_initial_log_gptp_capable_message_interval(instance - 1, port_number - 1, log_gptp_capable_message_interval);
}
/**********************************************************************************************************************
 * End of function set_initial_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_use_mgt_settable_log_gptp_capable_message_interval
 * Description  : Set if the managment settable log gptp capable message interval should be used or not
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                use_unuse         -   Use ur unuse the management settable log gptp capable message interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_use_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, bool use_unuse)
{
    return update_use_mgt_settable_gptp_capable_message_interval(instance - 1, port_number - 1, use_unuse);
}
/**********************************************************************************************************************
 * End of function set_use_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_mgt_settable_log_gptp_capable_message_interval
 * Description  : Set a log gptp capable message interval
 * Arguments    : instance                           -   The instance for what the parameter should be set
 *                port_number                        -   The port number of the ethernet port
 *                log_gptp_capable_message_interval  -   The log gptp capable message interval that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, int8_t log_gptp_capable_message_interval)
{
    return update_mgt_settable_log_gptp_capable_message_interval(instance - 1, port_number - 1, log_gptp_capable_message_interval);
}
/**********************************************************************************************************************
 * End of function set_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_allowed_lost_responses
 * Description  : Set the allowed lost responses value
 * Arguments    : instance                  -   The instance for what the parameter should be set
 *                port_number               -   The port number of the ethernet port
 *                allowed_lost_responses    -   The allowed lost responses that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_allowed_lost_responses(uint8_t instance, uint16_t port_number, uint8_t allowed_lost_responses)
{
 return update_allowed_lost_responses(instance - 1, port_number - 1, allowed_lost_responses);
}
/**********************************************************************************************************************
 * End of function set_allowed_lost_responses
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_allowed_faults
 * Description  : Set the allowed faults value
 * Arguments    : instance          -   The instance for what the parameter should be set
 *                port_number       -   The port number of the ethernet port
 *                allowed_faults    -   The allowed faults value that should be used
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_allowed_faults(uint8_t instance, uint16_t port_number, uint8_t allowed_faults)
{
    return update_allowed_faults(instance - 1, port_number - 1, allowed_faults);
}
/**********************************************************************************************************************
 * End of function set_allowed_faults
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_desired_port_state
 * Description  : Set the desired port state for the associated port, if external port configuration is enabled
 * Arguments    : instance          -   The instance for what the parameter should be changed
 *                port_number       -   The port number of the ethernet port for what the port state should be set
 *                port_state        -   The port state that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_desired_port_state(uint8_t instance, uint16_t port_number, uint8_t port_state)
{
    /*Cast from uint8_t to port state to avoid that the user need to know the internal enumeration*/
    return update_desired_port_state(instance - 1, port_number - 1, (e_port_state_t)port_state);
}
/**********************************************************************************************************************
 * End of function set_desired_port_state
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: set_time_value
 * Description  : Set a time value
 * Arguments    : instance      -   The instance for what the parameter should be changed
 *                seconds       -   The seconds value that should be set
 *                nanoseconds   -   The nanoseconds value that should be set
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t set_time_value(uint8_t instance, uint32_t seconds, uint32_t nanoseconds)
{
    return update_time_value(instance - 1, seconds, nanoseconds);
}
/**********************************************************************************************************************
 * End of function set_time_value
 *********************************************************************************************************************/
