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
 * File Name    : r_ptp_configuration_api.h
 * Version      : 0.1
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <stdint.h>
#include <stdbool.h>
/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef R_PTP_CONFIGURATION_H_
#define R_PTP_CONFIGURATION_H_

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/*****************************************************************************
 * Function Name: set_priority_1
 * @brief Set the priority1 value for a ptp instance

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] priority1         -   The priority1 value that should be set
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_priority_1 (uint8_t instance, uint8_t priority1);

/*****************************************************************************
 * Function Name: set_priority_2
 * @brief Set the priority2 value for a ptp instance

 * @param[in] instance          -   The instance for what the parameter should be enabled or disabled
                                    1  instance 1
 * @param[in] priority2         -   The priority2 value that should be set
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_priority_2 (uint8_t instance, uint8_t priority2);

/*****************************************************************************
 * Function Name: set_domain_number
 * @brief Set a domain number for a ptp instance

 * @param[in] instance          -   The instance for what the parameter should be enabled or disabled
                                    1  instance 1
 * @param[in] domain_number     -   The domain number that should be set
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_domain_number (uint8_t instance, uint8_t domain_number);

/*****************************************************************************
 * Function Name: set_external_port_configuration_enabled
 * @brief Enable or disable the external port configuration mode

 * @param[in] instance          -   The instance for what the parameter should be changed
                                    1  instance 1
 * @param[in] domain_number         The domain number of the domain that sould use the external port configuraiton
 * @param[in] enable_disable    -   Enable or disable the external port configuration
                                    true to enable
                                    false to disable
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_external_port_configuration_enabled (uint8_t instance, uint8_t domain_number, bool enable_disable);

/*****************************************************************************
 * Function Name: set_instance_enable
 * @brief Enable or disable a ptp instance

 * @param[in] instance          -   The instance for what the parameter should be enabled or disabled
                                    1  instance 1
 * @param[in] enable_disable    -   Enable or disable the external port configuration
                                    true to enable
                                    false to disable
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_instance_enable (uint8_t instance, bool enable_disable);

/*****************************************************************************
 * Function Name: set_enable_ptp_port
 * @brief Enable or disable a ethernet port for ptp

 * @param[in] instance          -   The instance for what the parameter should be changed
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port that should be enabled for ptp
 * @param[in] enable_disable    -   Enable or disable the external port configuration
                                    true to enable
                                    false to disable
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t set_enable_ptp_port (uint8_t instance, uint16_t port_number, bool enable_disable);

/*****************************************************************************
 * Function Name: set_delay_mechanism
 * @brief Set the delay mechanism

 * @param[in] instance          -   The instance for what the parameter should be changed
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port that should be enabled for ptp
 * @param[in] delay_mechanism   -   The delay mechanism that should be set
                                    2  p2p
                                    3  common_p2p
                                    4  special
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 3    The input parameter is not valid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_delay_mechanism (uint8_t instance, uint16_t port_number, uint8_t delay_mechanism);

/*****************************************************************************
 * Function Name: set_mean_link_delay_threshold
 * @brief Set the delay mechanism

 * @param[in] instance          -   The instance for what the parameter should be changed
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port that should be enabled for ptp
 * @param[in] delay_mechanism   -   The value of the mean link delay threshold in the format "Time_interval"
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_mean_link_delay_threshold (uint8_t instance, uint16_t port_number, uint32_t mean_link_delay_thresh);

/*****************************************************************************
 * Function Name: set_initial_log_announce_interval
 * @brief Set the initial log announce interval

 * @param[in] instance                  -   The instance for what the parameter should be set
                                            1   instance 1
 * @param[in] port_number               -   The port number of the ethernet port to set the log announce interval
 * @param[in] log_announce_interval     -   The value for the log announce interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_initial_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t log_announce_interval);

/*****************************************************************************
 * Function Name: set_use_mgt_settable_log_announce_interval
 * @brief Set or unset if a management settable log announce interval should be used

 * @param[in] instance      -   The instance for what the parameter should be set
                                1  instance 1
 * @param[in] port_number   -   The port number of the ethernet port
 * @param[in] use_unuse     -   Use or do not use the management settable log announce inteval

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_use_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/*****************************************************************************
 * Function Name: set_mgt_settable_log_announce_interval
 * @brief Set a management log announce interval

 * @param[in] instance              -   The instance for what the parameter should be set
                                        1  instance 1
 * @param[in] port_number           -   The port number of the ethernet port to set the log announce interval
 * @param[in] log_announce_interval -   The value for the log announce interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 * @retval 12   The associated use value is not set to use
 *****************************************************************************/
uint8_t set_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t log_announce_interval);

/*****************************************************************************
 * Function Name: set_announce_receipt_timeout
 * @brief Set the announce receipt timeout

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port to set the log sync interval
 * @param[in] receipt_timeout   -   The value for the announce receipt timeout factor

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_announce_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t receipt_timeout);

/*****************************************************************************
 * Function Name: set_sync_receipt_timeout
 * @brief Set the announce receipt timeout

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port to set the log sync interval
 * @param[in] receipt_timeout   -   The value for the sync receipt timeout factor

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_sync_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t receipt_timeout);

/*****************************************************************************
 * Function Name: set_initial_log_sync_interval
 * @brief Set the initial log sync interval

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port to set the log sync interval
 * @param[in] log_sync_interval -   The value for the log sync interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_initial_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval);

/*****************************************************************************
 * Function Name: set_use_mgt_settable_log_sync_interval
 * @brief Set or unset if a management settable log sync interval should be used

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port
 * @param[in] log_sync_interval -   The value for the log sync interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_use_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/*****************************************************************************
 * Function Name: set_mgt_settable_log_announce_interval
 * @brief Set a management log sync interval

 * @param[in] instance              -   The instance for what the parameter should be set
                                        1  instance 1
 * @param[in] port_number           -   The port number of the ethernet port to set the log sync interval
 * @param[in] log_announce_interval -   The value for the log sync interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 * @retval 12   The associated use value is not set to use
 *****************************************************************************/
uint8_t set_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t log_sync_interval);

/*****************************************************************************
 * Function Name: set_initial_log_pdelay_req_interval
 * @brief Set the initial log pdelay request interval

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port to set the log pdelay request interval
 * @param[in] log_sync_interval -   The value for the log sync interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, int8_t log_pdelay_req_interval);

/*****************************************************************************
 * Function Name: set_use_mgt_settable_log_pdelay_req_interval
 * @brief Set or unset if a management settable log pdelay request interval should be used

 * @param[in] instance              -   The instance for what the parameter should be set
                                        1  instance 1
 * @param[in] port_number           -   The port number of the ethernet port
 * @param[in] log_sync_interval     -   The value for the log pdelay request interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_use_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/*****************************************************************************
 * Function Name: set_mgt_settable_log_pdelay_req_interval
 * @brief Set a management log pdelay request interval

 * @param[in] instance                      -   The instance for what the parameter should be set
                                                1  instance 1
 * @param[in] port_number                   -   The port number of the ethernet port to set the log pdelay request
                                                interval
 * @param[in] log_pdelay_request_interval   -   The value for the log announce interavl

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 * @retval 12   The associated use value is not set to use
 *****************************************************************************/
uint8_t set_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_pdelay_req_interval);

/*****************************************************************************
 * Function Name: set_initial_log_gptp_capable_message_interval
 * @brief Set the initial log gptp capable message interval

 * @param[in] instance                           -   The instance for what the parameter should be set
                                                      1  instance 1
 * @param[in] port_number                        -   The port number of the ethernet port to set the log gptp capable message interval
 * @param[in] log_gptp_capable_message_interval  -   The value for the log gptp capable message interval

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_initial_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, int8_t log_gptp_capable_message_interval);

/*****************************************************************************
 * Function Name: set_use_mgt_settable_log_gptp_capable_message_interval
 * @brief Set or unset if a management settable log gptp capable message interval should be used

 * @param[in] instance              -   The instance for what the parameter should be set
                                        1  instance 1
 * @param[in] port_number           -   The port number of the ethernet port
 * @param[in] use_unuse             -   Use or unuse the management settable log gptp capable message interval

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 5    Port number is out of range
 * @retval 4    The parameter is already set
 *****************************************************************************/
uint8_t set_use_mgt_settable_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, bool use_unuse);

/*****************************************************************************
 * Function Name: set_mgt_settable_log_gptp_capable_message_interval
 * @brief Set a management log gptp capable message interval

 * @param[in] instance                           -   The instance for what the parameter should be set
                                                      1  instance 1
 * @param[in] port_number                        -   The port number of the ethernet port to set the log gptp capable message
                                                      interval
 * @param[in] log_gptp_capable_message_interval  -   The value for the log gptp capable message interval

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 * @retval 12   The associated use value is not set to use
 *****************************************************************************/
uint8_t set_mgt_settable_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
        int8_t log_gptp_capable_message_interval);

/*****************************************************************************
 * Function Name: set_allowed_lost_responses
 * @brief Set the limit for allowed lost pdelay responses

 * @param[in] instance                  -   The instance for what the parameter should be set
                                            1  instance 1
 * @param[in] port_number               -   The port number of the ethernet port to set the log pdelay request
                                            interval
 * @param[in] allowed_lost_responses    -   The value for allowed lost pdelay responses

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t set_allowed_lost_responses (uint8_t instance, uint16_t port_number, uint8_t allowed_lost_responses);

/*****************************************************************************
 * Function Name: set_allowed_faults
 * @brief Set the limit for allowed faults that indicates if a port is no longer asCapable

 * @param[in] instance          -   The instance for what the parameter should be set
                                    1  instance 1
 * @param[in] port_number       -   The port number of the ethernet port to set the log pdelay request
                                    interval
 * @param[in] allowed_faults    -   The value for allowed faults

 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t set_allowed_faults (uint8_t instance, uint16_t port_number, uint8_t allowed_faults);

/*****************************************************************************
 * Function Name: set_desired_port_state
 * @brief Set the desired port_state for the associated port, if external port configuration is enabled

 * @param[in] instance          -   The instance for what the parameter should be changed
                                    1   instance 1
 * @param[in] port_number       -   The port number of the ethernet port for what the port state should be set
 * @param[in] port_state        -   The port state that should be set
 *                                  3   disabled port
 *                                  6   master port
 *                                  7   passive port
 *                                  9   slave port
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 3    Input parameter is not valid
 * @retval 4    The parameter is already set
 * @retval 5    Port number is out of range
 * @retval 6    Ptp port is not enabled
 * @retval 7    Ptp port state is not a valid parameter
 * @retval 8    External port configuration is diabled
 * @retval 9    Slave port is already set for the selected ptp instance
 *****************************************************************************/
uint8_t set_desired_port_state (uint8_t instance, uint16_t port_number, uint8_t port_state);

/*****************************************************************************
 * Function Name: set_time_value
 * @brief Set a time value

 * @param[in] instance      -   The instance for what the parameter should be changed
                                1   instance 1
 * @param[in] seconds       -   The seconds value that should be set
 * @param[in] nanoseconds   -   The nanoseconds value that should be set
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 13   If the ptp instance is in the slave state
 *****************************************************************************/
uint8_t set_time_value(uint8_t instance, uint32_t seconds, uint32_t nanoseconds);

#endif /*R_PTP_CONFIGURATION_H_*/
