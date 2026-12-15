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
 * File Name    : r_ptp_diagnosis_api.h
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
#ifndef R_PTP_DIAGNOSIS_H_
#define R_PTP_DIAGNOSIS_H_

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/
#endif /*R_PTP_DIAGNOSIS_H_*/

/*****************************************************************************
 * Function Name: get_number_ports
 * @brief Get the number of ports for the ptp instance

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out] p_number_ports    -  Pointer to read the number of ports
 * @retval 0   Successful
 * @retval 1   Instance is invalid
 *****************************************************************************/
uint8_t get_number_ports (uint8_t instance, uint8_t * p_number_ports);

/*****************************************************************************
 * Function Name: get_clock_class
 * @brief Get the clock class value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out] p_clock_class    -   Pointer to read the clock class value
 * @retval 0   Successful
 * @retval 1   Instance is invalid
 *****************************************************************************/
uint8_t get_clock_class (uint8_t instance, uint8_t * p_clock_class);

/*****************************************************************************
 * Function Name: get_clock_accuracy
 * @brief Get the clock accuracy value

 * @param[in] instance          -   The ptp instance
                                    1  instance 1
 * @param[out] p_clock_accuracy -   Pointer to read the clock accuracy value
 * @retval 0   Successful
 * @retval 1   Instance is invalid
 *****************************************************************************/
uint8_t get_clock_accuracy (uint8_t instance, uint8_t * p_clock_accuracy);

/*****************************************************************************
 * Function Name: get_offset_scaled_log_variance
 * @brief Get the offset scaled log variance value

 * @param[in] instance                      -   The ptp instance
                                                1  instance 1
 * @param[out] p_offset_scaled_log_variance -   Pointer to read the clock accuracy value
 * @retval 0   Successful
 * @retval 1   Instance is invalid
 *****************************************************************************/
uint8_t get_offset_scaled_log_variance (uint8_t instance, uint16_t * p_offset_scaled_log_variance);

/*****************************************************************************
 * Function Name: get_priority1
 * @brief Get the priority1 value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out]  p_priority1     -   Pointer to read the priority1 value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 *****************************************************************************/
uint8_t get_priority1 (uint8_t instance, uint8_t * p_priority1);

/*****************************************************************************
 * Function Name: get_priority2
 * @brief Get the priority2 value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out]  p_priority2     -   Pointer to read the priority2 value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 *****************************************************************************/
uint8_t get_priority2 (uint8_t instance, uint8_t * p_priority2);

/*****************************************************************************
 * Function Name: get_domain_number
 * @brief Get the domain number value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out]  p_domain_number -   Pointer to read the priority1 value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 *****************************************************************************/
uint8_t get_domain_number (uint8_t instance, uint8_t * p_domain_number);

/*****************************************************************************
 * Function Name: get_external_port_configuration_enabled
 * @brief Get the external port configuration enabled value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[out]  p_enabled_disabled  -   Pointer to read the external port configuration enabled value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 *****************************************************************************/
uint8_t get_external_port_configuration_enabled (uint8_t instance, bool * p_enabled_disabled);

/*****************************************************************************
 * Function Name: get_offset_from_master
 * @brief Get the offset from master value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[out]  p_offset_from_master    -   Pointer to read the offset from master value
 * @warning     The read value is in the ptp format TimeInterval. That means that the value is represented
 *              in units of 2^-16 ns
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 *****************************************************************************/
uint8_t get_offset_from_master (uint8_t instance, int64_t * p_offset);

/*uint8_t get_parent_port_identity()*/

/*****************************************************************************
 * Function Name: get_cumulative_rate_ratio
 * @brief Get the cumulative rate ratio

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[out]  p_cumulative_rate_ratio -   Pointer to read the cumulative rate ratio value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cumulative_rate_ratio (uint8_t instance, int32_t * p_cumulative_rate_ratio);

/*uint8_t get_grandmaster_identity()*/

/*****************************************************************************
 * Function Name: get_grandmaster_clock_class
 * @brief Get the grandmaster clock quality attribute clock class

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[out]  p_clock_class   -   Pointer to read the clock class
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_grandmaster_clock_class (uint8_t instance, uint8_t * p_clock_class);

/*****************************************************************************
 * Function Name: get_grandmaster_clock_accuracy
 * @brief Get the grandmaster clock quality attribute clock accuracy

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[out]  p_clock_accuracy    -   Pointer to read the clock accuracy
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_grandmaster_clock_accuracy (uint8_t instance, uint8_t * p_clock_accuracy);

/*****************************************************************************
 * Function Name: get_grandmaster_offset_scaled_log_variance
 * @brief Get the grandmaster clock quality attribute offset scaled log variance

 * @param[in]   instance                        -   The ptp instance
                                                    1  instance 1
 * @param[out]  p_offset_scaled_log_variance    -   Pointer to read the offset scaled log variance
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_grandmaster_offset_scaled_log_variance (uint8_t instance, uint16_t * p_offset_scaled_log_variance);

/*****************************************************************************
 * Function Name: get_grandmaster_priority1
 * @brief Get the grandmaster priority 1 value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[out]  p_grandmaster_priority1 -   Pointer to read the grandmaster prioirty 1 value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_grandmaster_priority1 (uint8_t instance, uint8_t * p_grandmaster_priority1);

/*****************************************************************************
 * Function Name: get_grandmaster_priority2
 * @brief Get the grandmaster priority 2 value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[out]  p_grandmaster_priority2 -   Pointer to read the grandmaster prioirty 2 value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_grandmaster_priority2 (uint8_t instance, uint8_t * p_grandmaster_priority2);

/*****************************************************************************
 * Function Name: get_ptp_port_enabled
 * @brief Get the ptp port enabled status

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_enabled_disabled  -   Pointer to read the ptp port enabled value
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_ptp_port_enabled (uint8_t instance, uint16_t port_number, bool * p_enabled_disabled);

/*****************************************************************************
 * Function Name: get_delay_mechanism
 * @brief Get the delay mechanism

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_delay_mechanism   -   Pointer to read the delay mechanism value
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_delay_mechanism (uint8_t instance, uint16_t port_number, uint8_t * p_delay_mechanism);

/*****************************************************************************
 * Function Name: get_mean_link_delay_thresh
 * @brief Get the mean link delay threshold

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_mean_link_delay_thresh    -   Pointer to read the mean link delay threshold value
 * @warning     The read value is in the ptp format TimeInterval. That means that the value is represented
 *              in units of 2^-16 ns
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_mean_link_delay_thresh (uint8_t instance, uint16_t port_number, uint32_t * p_mean_link_delay_thresh);

/*****************************************************************************
 * Function Name: get_initial_log_announce_interval
 * @brief Get the initial log announce interval

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_log_announce_interval -   Pointer to read the intial log announce interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_initial_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval);

/*****************************************************************************
 * Function Name: get_current_log_announce_interval
 * @brief Get the current log announce interval

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_log_announce_interval -   Pointer to read the current log announce interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_current_log_announce_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval);

/*****************************************************************************
 * Function Name: get_use_mgt_settable_log_announce_interval
 * @brief Get the use mgt settable log interval value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[in]   port_number     -   The ethernet port number
 * @param[out]  p_used_unused   -   Pointer to read if the mgt settable log annouce interval is used or not
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_use_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused);

/*****************************************************************************
 * Function Name: get_mgt_settable_log_announce_interval
 * @brief Get the mgt settable log interval value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_log_announce_interval -   Pointer to read the mgt settable log annouce interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_mgt_settable_log_announce_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_announce_interval);

/*****************************************************************************
 * Function Name: get_announce_receipt_timeout
 * @brief Get the announce receipt timeout

 * @param[in]   instance    -   The ptp instance
                                1  instance 1
 * @param[in]   port_number -   The ethernet port number
 * @param[out]  p_timeout   -   Pointer to read the announce receipt timeout interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_announce_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t * p_timeout);

/*****************************************************************************
 * Function Name: get_initial_log_sync_interval
 * @brief Get the initial log sync interval

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_log_sync_interval -   Pointer to read the intial log announce interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_initial_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);

/*****************************************************************************
 * Function Name: get_initial_log_sync_interval
 * @brief Get the initial log sync interval

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_log_sync_interval -   Pointer to read the intial log sync interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_current_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);

/*****************************************************************************
 * Function Name: get_use_mgt_settable_log_sync_interval
 * @brief Get the use mgt settable log interval value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[in]   port_number     -   The ethernet port number
 * @param[out]  p_used_unused   -   Pointer to read if the mgt settable log sync interval is used or not
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_use_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused);

/*****************************************************************************
 * Function Name: get_mgt_settable_log_sync_interval
 * @brief Get the mgt settable log interval value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_log_sync_interval -   Pointer to read the mgt settable log sync interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval);

/*****************************************************************************
 * Function Name: get_sync_receipt_timeout
 * @brief Get the sync receipt timeout

 * @param[in]   instance    -   The ptp instance
                                1  instance 1
 * @param[in]   port_number -   The ethernet port number
 * @param[out]  p_timeout   -   Pointer to read the sync receipt timeout interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_sync_receipt_timeout (uint8_t instance, uint16_t port_number, uint8_t * p_timeout);

/*****************************************************************************
 * Function Name: get_initial_log_pdelay_req_interval
 * @brief Get the initial log pdelay request interval

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_log_sync_interval -   Pointer to read the intial log pdelay request interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_initial_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_pdelay_req_interval);

/*****************************************************************************
 * Function Name: get_current_log_pdelay_req_interval
 * @brief Get the initial log pdelay request interval

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_log_pdelay_req_interval   -   Pointer to read the intial log pdelay_request interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_current_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, int8_t * p_log_pdelay_req_interval);

/*****************************************************************************
 * Function Name: get_use_mgt_settable_log_pdelay_req_interval
 * @brief Get the use mgt settable log interval value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[in]   port_number     -   The ethernet port number
 * @param[out]  p_used_unused   -   Pointer to read if the mgt settable log sync interval is used or not
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_use_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
        bool * p_used_unused);

/*****************************************************************************
 * Function Name: get_mgt_settable_log_pdelay_req_interval
 * @brief Get the mgt settable log pdelay request interval

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_log_pdelay_req_interval   -   Pointer to read the mgt settable log pdelay_request interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
    int8_t * p_log_pdelay_req_inteval);

/*****************************************************************************
 * Function Name: get_initial_log_gptp_capable_message_interval
 * @brief Get the initial log gptp capable message interval

 * @param[in]   instance                             -   The ptp instance
 * @param[in]   port_number                          -   The ethernet port number
 * @param[out]  p_log_gptp_capable_message_interval  -   Pointer to read the initial log gptp capable message interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_initial_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_gptp_capable_message_interval);

/*****************************************************************************
 * Function Name: get_current_log_gptp_capable_message_interval
 * @brief Get the current log gptp capable message interval

 * @param[in]   instance                             -   The ptp instance
 * @param[in]   port_number                          -   The ethernet port number
 * @param[out]  p_log_gptp_capable_message_interval  -   Pointer to read the current log gptp capable message interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_current_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_gptp_capable_message_interval);

/*****************************************************************************
 * Function Name: get_use_mgt_settable_log_gptp_capable_message_interval
 * @brief Get the use mgt settable log gptp capable message interval value

 * @param[in]   instance        -   The ptp instance
 * @param[in]   port_number     -   The ethernet port number
 * @param[out]  p_used_unused   -   Pointer to read if the mgt settable log gptp capable message interval is used or not
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_use_mgt_settable_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
        bool * p_used_unused);

/*****************************************************************************
 * Function Name: get_mgt_settable_log_gptp_capable_message_interval
 * @brief Get the mgt settable log gptp capable message interval

 * @param[in]   instance                             -   The ptp instance
 * @param[in]   port_number                          -   The ethernet port number
 * @param[out]  p_log_gptp_capable_message_interval  -   Pointer to read the mgt settable log gptp capable message interval
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_mgt_settable_log_gptp_capable_message_interval (uint8_t instance, uint16_t port_number, \
        int8_t * p_log_gptp_capable_message_interval);

/*****************************************************************************
 * Function Name: get_allowed_lost_responses
 * @brief Get the allowed lost pdelay responses value

 * @param[in]   instance                    -   The ptp instance
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_allowed_lost_responses    -   Pointer to read the allowed lost pdelay responses value
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_allowed_lost_responses (uint8_t instance, uint16_t port_number, uint8_t * p_allowed_lost_responses);

/*****************************************************************************
 * Function Name: get_allowed_faults
 * @brief Get the allowed faults value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_allowed_faults    -   Pointer to read the allowed faults value
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_allowed_faults (uint8_t instance, uint16_t port_number, uint8_t * p_allowed_faults);

/*****************************************************************************
 * Function Name: get_cmlds_link_port_enable
 * @brief Get the cmlds link port enable value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_enable_disable    -   Pointer to read the cmlds link port enable value
 * @retval 0    If successful
 * @retval 1    If instance is invalid
 * @retval 2    If instance is not active
 * @retval 5    If port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_link_port_enable (uint8_t instance, uint16_t port_number, bool* p_enable_disable);

/*****************************************************************************
 * Function Name: get_rx_sync_count
 * @brief Get the rx sync count value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_rx_sync_count     -   Pointer to read the rx sync count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_sync_count);

/*****************************************************************************
 * Function Name: get_rx_one_step_sync_count
 * @brief Get the rx one step sync count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_rx_one_step_sync_count    -   Pointer to read the rx one step sync count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_one_step_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_one_step_sync_count);

/*****************************************************************************
 * Function Name: get_rx_follow_up_count
 * @brief Get the rx follow up count value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_rx_follow_up_count    -   Pointer to read the rx follow up count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_follow_up_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_follow_up_count);

/*****************************************************************************
 * Function Name: get_rx_pdelay_request_count
 * @brief Get the rx pdelay request count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_rx_pdelay_request_count   -   Pointer to read the rx pdelay request count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_pdelay_request_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_request_count);

/*****************************************************************************
 * Function Name: get_rx_pdelay_response_count
 * @brief Get the rx pdelay response count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_rx_pdelay_response_count  -   Pointer to read the rx pdelay response count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_pdelay_response_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_response_count);

/*****************************************************************************
 * Function Name: get_rx_pdelay_response_fu_count
 * @brief Get the rx pdelay response follow up count value

 * @param[in]   instance                        -   The ptp instance
                                                    1  instance 1
 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_rx_pdelay_response_fu_count   -   Pointer to read the rx pdelay response follow up count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_pdelay_response_fu_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_pdelay_response_fu_count);

/*****************************************************************************
 * Function Name: get_rx_announce_count
 * @brief Get the rx announce count value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_rx_announce_count -   Pointer to read the rx announce count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_announce_count (uint8_t instance, uint16_t port_number, uint32_t * p_rx_announce_count);

/*****************************************************************************
 * Function Name: get_rx_ptp_packet_discard_count
 * @brief Get the rx ptp packet discard count value

 * @param[in]   instance                        -   The ptp instance
                                                    1  instance 1
 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_rx_ptp_packet_discard_count   -   Pointer to read the rx ptp packet dicard count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_rx_ptp_packet_discard_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_ptp_packet_discard_count);

/*****************************************************************************
 * Function Name: get_sync_receipt_timeout_count
 * @brief Get the sync receipt timeout count value

 * @param[in]   instance                        -   The ptp instance
                                                    1  instance 1
 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_sync_receipt_timeout_count    -   Pointer to read the sync receipt timeout count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_sync_receipt_timeout_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_sync_receipt_timeout_count);

/*****************************************************************************
 * Function Name: get_announce_receipt_timeout_count
 * @brief Get the announce receipt timeout count value

 * @param[in]   instance                            -   The ptp instance
                                                        1  instance 1
 * @param[in]   port_number                         -   The ethernet port number
 * @param[out]  p_announce_receipt_timeout_count    -   Pointer to read the announce receipt timeout count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_announce_receipt_timeout_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_announce_receipt_timeout_count);

/*****************************************************************************
 * Function Name: get_pdelay_allowed_lost_responses_exceeded_count
 * @brief Get the pdelay allowed lost responses exceeded count value

 * @param[in]   instance                            -   The ptp instance
                                                        1  instance 1
 * @param[in]   port_number                         -   The ethernet port number
 * @param[out]  p_pdelay_allowed_lost_responses_exceeded_count  -   Pointer to read the pdelay allowed lost responses
 *              exceeded count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_pdelay_allowed_lost_responses_exceeded_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_pdelay_allowed_lost_responses_exceeded_count);

/*****************************************************************************
 * Function Name: get_tx_sync_count
 * @brief Get the tx sync count value

 * @param[in]   instance        -   The ptp instance
                                    1  instance 1
 * @param[in]   port_number     -   The ethernet port number
 * @param[out]  p_tx_sync_count -   Pointer to read the pdelay allowed lost responses
 *              exceeded count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_sync_count);

/*****************************************************************************
 * Function Name: get_tx_one_step_sync_count
 * @brief Get the tx one step sync count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_one_step_sync_count    -   Pointer to read the tx one step sync count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_one_step_sync_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_one_step_sync_count);

/*****************************************************************************
 * Function Name: get_tx_follow_up_count
 * @brief Get the tx follow up count value

 * @param[in]   instance                -   The ptp instance
                                            1  instance 1
 * @param[in]   port_number             -   The ethernet port number
 * @param[out]  p_tx_follow_up_count    -   Pointer to read the tx follow up count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_follow_up_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_follow_up_count);

/*****************************************************************************
 * Function Name: get_tx_pdelay_request_count
 * @brief Get the tx pdelay request count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_pdelay_request_count   -   Pointer to read the tx pdelay request value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_pdelay_request_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_request_count);

/*****************************************************************************
 * Function Name: get_tx_pdelay_response_count
 * @brief Get the tx pdelay response count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_pdelay_request_count   -   Pointer to read the tx pdelay response value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_pdelay_response_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_pelay_response_count);

/*****************************************************************************
 * Function Name: get_tx_pdelay_response_fu_count
 * @brief Get the tx pdelay response follow up  count value

 * @param[in]   instance                    -   The ptp instance
                                                1  instance 1
 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_pdelay_request_count   -   Pointer to read the tx pdelay response follow up value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_pdelay_response_fu_count (uint8_t instance, uint16_t port_number, \
        uint32_t * p_tx_pelay_response_fu_count);

/*****************************************************************************
 * Function Name: get_tx_announce_count
 * @brief Get the tx announce  count value

 * @param[in]   instance            -   The ptp instance
                                        1  instance 1
 * @param[in]   port_number         -   The ethernet port number
 * @param[out]  p_tx_announce_count -   Pointer to read the tx announce count value
 * @retval 0    Successful
 * @retval 1    Instance is invalid
 * @retval 2    Instance is not active
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_tx_announce_count (uint8_t instance, uint16_t port_number, uint32_t * p_tx_announce_count);

/*****************************************************************************
 * Function Name: get_cmlds_rx_pdelay_request_count
 * @brief Get the cmlds rx pdelay request count value

 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_rx_pdelay_request_count   -   Pointer to read the rx pdelay request count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_rx_pdelay_request_count (uint16_t port_number, uint32_t * p_rx_pdelay_request_count);

/*****************************************************************************
 * Function Name: get_cmlds_rx_pdelay_response_count
 * @brief Get the cmlds rx pdelay response count value

 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_rx_pdelay_response_count  -   Pointer to read the rx pdelay response count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_rx_pdelay_response_count (uint16_t port_number, uint32_t * p_rx_pdelay_response_count);

/*****************************************************************************
 * Function Name: get_cmlds_rx_pdelay_response_fu_count
 * @brief Get the cmlds rx pdelay response follow up count value

 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_rx_pdelay_response_fu_count   -   Pointer to read the rx pdelay response follow up count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_rx_pdelay_response_fu_count (uint16_t port_number, uint32_t * p_rx_pdelay_response_fu_count);

/*****************************************************************************
 * Function Name: get_cmlds_rx_ptp_packet_discard_count
 * @brief Get the cmlds rx ptp patcket discard count value

 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_rx_ptp_packet_discard_count   -   Pointer to read the rx ptp packet discard count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_rx_ptp_packet_discard_count (uint16_t port_number, uint32_t * p_rx_ptp_packet_discard_count);

/*****************************************************************************
 * Function Name: get_cmlds_pdelay_allowed_lost_responses_exceeded_count
 * @brief Get the cmlds pdelay allowed lost responses exceeded count value

 * @param[in]   port_number                                     -   The ethernet port number
 * @param[out]  p_pdelay_allowed_lost_responeses_exceeded_count -   Pointer to read the pdelay allowed lost responses
 *              exceeded count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_pdelay_allowed_lost_responses_exceeded_count(uint16_t port_number, \
        uint32_t * p_pdelay_allowed_lost_responeses_exceeded_count);

/*****************************************************************************
 * Function Name: get_cmlds_tx_pdelay_request_count
 * @brief Get the cmlds tx pdelay request count value

 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_pdelay_request_count   -   Pointer to read the tx pdelay request count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_tx_pdelay_request_count(uint16_t port_number, uint32_t * p_tx_pdelay_request_count);

/*****************************************************************************
 * Function Name: get_cmlds_tx_pdelay_response_count
 * @brief Get the cmlds tx pdelay response count value

 * @param[in]   port_number                 -   The ethernet port number
 * @param[out]  p_tx_pdelay_response_count  -   Pointer to read the tx pdelay response count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_tx_pdelay_response_count(uint16_t port_number, uint32_t * p_tx_pdelay_response_count);

/*****************************************************************************
 * Function Name: get_cmlds_tx_pdelay_response_fu_count
 * @brief Get the cmlds tx pdelay response follow up count value

 * @param[in]   port_number                     -   The ethernet port number
 * @param[out]  p_tx_pdelay_response_fu_count   -   Pointer to read the tx pdelay response follow up count value
 * @retval 0    Successful
 * @retval 5    Port number is out of range
 *****************************************************************************/
uint8_t get_cmlds_tx_pdelay_response_fu_count(uint16_t port_number, uint32_t * p_tx_pdelay_response_fu_count);

/*****************************************************************************
 * Function Name: get_time_value
 * @brief Get the time value

 * @param[in]   instance        -   The number of the ptp instance
 * @param[out]  p_seconds       -   Pointer to read the seconds value
 * @param[out]  p_nanoseconds   -   Pointer to read the nanoseconds value
 * @retval 0    Successful
 * @retval 1    Instance is not valid
 * @retval 2    Instance is not active
 *****************************************************************************/
uint8_t get_time_value (uint8_t instance, uint32_t* p_seconds, uint32_t* p_nanoseconds);
