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
 * File Name    : r_ptp_diagnosis_api.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/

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
#include "r_ptp_diagnosis_api.h"
#include "data_sets.h"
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
 * Function Name: get_number_ports
 * Description  : Get the number of ports for the ptp instance
 * Arguments    : instance          -   The ptp instance
 *                p_number_ports    -  Pointer to read the number of ports
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_number_ports (uint8_t instance, uint8_t * p_number_ports)
{
    return read_number_ports(instance - 1, p_number_ports);
}

/**********************************************************************************************************************
 * Function Name: get_clock_class
 * Description  : Get the clock class value
 * Arguments    : instance          -   The ptp instance
 *                p_clock_class     -   Pointer to read the clock class value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_clock_class (uint8_t instance, uint8_t * p_clock_class)
{
    return read_clock_class(instance - 1, p_clock_class);
}
/**********************************************************************************************************************
 * End of function get_clock_class
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_clock_accuracy
 * Description  : Get the clock accuracy value
 * Arguments    : instance          -   The ptp instance
 *                p_clock_accuracy  -   Pointer to read the clock accuracy value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_clock_accuracy(uint8_t instance, uint8_t * p_clock_accuracy)
{
    return read_clock_accuracy(instance - 1, p_clock_accuracy);
}
/**********************************************************************************************************************
 * End of function get_clock_accuracy
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_offset_scaled_log_variance
 * Description  : Get the offset scaled log variance value
 * Arguments    : instance                      -   The ptp instance
 *                p_offset_scaled_log_variance  -   Pointer to read the offset scaled log variance value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_offset_scaled_log_variance (uint8_t instance, uint16_t * p_offset_scaled_log_variance)
{
    return read_offset_scaled_log_variance(instance - 1, p_offset_scaled_log_variance);
}
/**********************************************************************************************************************
 * End of function get_offset_scaled_log_variance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_priority1
 * Description  : Get the priority1 value
 * Arguments    : instance          -   The ptp instance
 *                p_priority1       -   Pointer to read the priority1 value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_priority1(uint8_t instance, uint8_t * p_priority1)
{
    return read_priority1(instance - 1, p_priority1);
}
/**********************************************************************************************************************
 * End of function get_priority1
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_priority2
 * Description  : Get the priority2 value
 * Arguments    : instance          -   The ptp instance
 *                p_priority2       -   Pointer to read the priority2 value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_priority2(uint8_t instance, uint8_t * p_priority2)
{
    return read_priority2(instance - 1, p_priority2);
}
/**********************************************************************************************************************
 * End of function get_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_domain_number
 * Description  : Get the domain number value
 * Arguments    : instance          -   The ptp instance
 *                p_domain_number   -   Pointer to read the domain number value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_domain_number(uint8_t instance, uint8_t * p_domain_number)
{
    return read_domain_number(instance - 1, p_domain_number);
}
/**********************************************************************************************************************
 * End of function get_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_external_port_configuration_enabled
 * Description  : Get the external port configuration enabled value
 * Arguments    : instance              -   The ptp instance
 *                p_enabled_disabled    -   Pointer to read the external port configuration enabled value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_external_port_configuration_enabled(uint8_t instance, bool * p_enabled_disabled)
{
    return read_external_port_configuration_enabled(instance - 1, p_enabled_disabled);
}
/**********************************************************************************************************************
 * End of function get_external_port_configuration_enabled
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_offset_from_master
 * Description  : Get the offset from master value
 * Arguments    : instance              -   The ptp instance
 *                p_offset_from_master  -   Pointer to read the offset from master value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_offset_from_master(uint8_t instance, int64_t * p_offset)
{
    /*cast is okay here, because time_interval_t is int64_t*/
    return read_offset_from_master(instance - 1, (time_interval_t*)p_offset);
}
/**********************************************************************************************************************
 * End of function get_offset_from_master
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_cumulative_rate_ratio
 * Description  : Get the cumulative rate ratio value
 * Arguments    : instance                  -   The ptp instance
 *                p_cumulative_rate_ratio   -   Pointer to read the cumulative rate ratio value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_cumulative_rate_ratio(uint8_t instance, int32_t * p_cumulative_rate_ratio)
{
    return read_cumulative_rate_ratio(instance - 1, p_cumulative_rate_ratio);
}
/**********************************************************************************************************************
 * End of function get_cumulative_rate_ratio
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_grandmaster_clock_class
 * Description  : Get the grandmaster clock class value
 * Arguments    : instance      -   The ptp instance
 *                p_clock_class -   Pointer to read the grandmaster clock class value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_grandmaster_clock_class(uint8_t instance, uint8_t * p_clock_class)
{
    return read_grandmaster_clock_class(instance - 1, p_clock_class);
}
/**********************************************************************************************************************
 * End of function get_grandmaster_clock_class
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_grandmaster_clock_accuracy
 * Description  : Get the grandmaster clock accuracy value
 * Arguments    : instance          -   The ptp instance
 *                p_clock_accuracy  -   Pointer to read the grandmaster clock accuracy value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_grandmaster_clock_accuracy(uint8_t instance, uint8_t * p_clock_accuracy)
{
    return read_grandmaster_clock_accuracy(instance - 1, p_clock_accuracy);
}
/**********************************************************************************************************************
 * End of function get_grandmaster_clock_accuracy
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_grandmaster_offset_scaled_log_variance
 * Description  : Get the grandmaster clock accuracy value
 * Arguments    : instance                      -   The ptp instance
 *                p_offset_scaled_log_variance  -   Pointer to read the grandmaster offset scaled log variance value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_grandmaster_offset_scaled_log_variance(uint8_t instance, uint16_t * p_offset_scaled_log_variance)
{
    return read_grandmaster_offset_scaled_log_variance(instance - 1, p_offset_scaled_log_variance);
}
/**********************************************************************************************************************
 * End of function get_grandmaster_offset_scaled_log_variance
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_grandmaster_priority1
 * Description  : Get the grandmaster priority 1 value
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority1   -   Pointer to read the grandmaster priority 1 value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_grandmaster_priority1(uint8_t instance, uint8_t * p_grandmaster_priority1)
{
    return read_grandmaster_priority1(instance - 1, p_grandmaster_priority1);
}
/**********************************************************************************************************************
 * End of function get_grandmaster_priority1
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_grandmaster_priority2
 * Description  : Get the grandmaster priority 2 value
 * Arguments    : instance                  -   The ptp instance
 *                p_grandmaster_priority2   -   Pointer to read the grandmaster priority 2 value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_grandmaster_priority2(uint8_t instance, uint8_t * p_grandmaster_priority2)
{
    return read_grandmaster_priority2(instance - 1, p_grandmaster_priority2);
}
/**********************************************************************************************************************
 * End of function get_grandmaster_priority2
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_ptp_port_enabled
 * Description  : Get the ptp port enabled status
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_enabled_disabled    -   Pointer to read the ptp port enabled value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_ptp_port_enabled(uint8_t instance, uint16_t port_number, bool * p_enabled_disabled)
{
    return read_enable_ptp_port(instance - 1, port_number - 1, p_enabled_disabled);
}
/**********************************************************************************************************************
 * End of function get_ptp_port_enabled
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_delay_mechanism
 * Description  : Get the delay mechanism
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_delay_mechanism     -   Pointer to read the delay mechanism value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_delay_mechanism(uint8_t instance, uint16_t port_number, uint8_t * p_delay_mechanism)
{
    /*Cast is okay because the value from the enumeration fits to uint8_t*/
    return read_delay_mechanism( instance - 1, port_number - 1, (e_delay_mechanism_t*)p_delay_mechanism);
}
/**********************************************************************************************************************
 * End of function get_delay_mechanism
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_mean_link_delay_thresh
 * Description  : Get the mean link delay threshold
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_delay_mechanism     -   Pointer to read the mean link delay threshold value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_mean_link_delay_thresh(uint8_t instance, uint16_t port_number, uint32_t * p_mean_link_delay_thresh)
{
    return read_mean_link_delay_thresh(instance - 1, port_number - 1, p_mean_link_delay_thresh);
}
/**********************************************************************************************************************
 * End of function get_mean_link_delay_thresh
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_initial_log_announce_interval
 * Description  : Get the initial log announce interval
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_log_announce_interval   -   Pointer to read the initial log announce interval value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_initial_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval)
{
    return read_initial_log_announce_interval(instance - 1, port_number - 1, p_log_announce_interval);
}
/**********************************************************************************************************************
 * End of function get_initial_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_current_log_announce_interval
 * Description  : Get the current log announce interval
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_delay_mechanism     -   Pointer to read the current log announce interval value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_current_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval)
{
    return read_current_log_announce_interval(instance - 1, port_number - 1, p_log_announce_interval);
}
/**********************************************************************************************************************
 * End of function get_current_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_use_mgt_settable_log_announce_interval
 * Description  : Get the use mgt settable log announce interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_used_unused         -   Pointer to read if mgt settable log announce interval is used or not
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_use_mgt_settable_log_announce_interval(uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    return read_use_mgt_settable_log_announce_interval(instance - 1, port_number - 1, p_used_unused);
}
/**********************************************************************************************************************
 * End of function get_initial_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_mgt_settable_log_announce_interval
 * Description  : Get the mgt settable log announce interval value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_log_announce_interval   -   Pointer to read the mgt settable log announce interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_mgt_settable_log_announce_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_announce_interval)
{
    return read_mgt_settable_log_announce_interval(instance - 1, port_number - 1, p_log_announce_interval);
}
/**********************************************************************************************************************
 * End of function get_mgt_settable_log_announce_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_announce_receipt_timeout
 * Description  : Get the announce receipt timeout value
 * Arguments    : instance      -   The ptp instance
 *                port_number   -   The ethernet port number
 *                p_timeout     -   Pointer to read the announce receipt timeout
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_announce_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t * p_timeout)
{
    return read_announce_receipt_timeout(instance - 1, port_number - 1, p_timeout);
}
/**********************************************************************************************************************
 * End of function get_announce_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_initial_log_sync_interval
 * Description  : Get the initial log sync interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_log_sync_interval   -   Pointer to read the initial log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_initial_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    return read_initial_log_sync_interval(instance - 1, port_number - 1, p_log_sync_interval);
}
/**********************************************************************************************************************
 * End of function get_initial_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_current_log_sync_interval
 * Description  : Get the current log sync interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_log_sync_interval   -   Pointer to read the current log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_current_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    return read_current_log_announce_interval(instance - 1, port_number - 1, p_log_sync_interval);
}
/**********************************************************************************************************************
 * End of function get_current_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_use_mgt_settable_log_sync_interval
 * Description  : Get the use mgt settable log sync interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_used_unused         -   Pointer to read if mgt settable log sync interval is used or not
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_use_mgt_settable_log_sync_interval (uint8_t instance, uint16_t port_number, bool * p_used_unused)
{
    return read_use_mgt_settable_log_sync_interval(instance - 1, port_number - 1, p_used_unused);
}
/**********************************************************************************************************************
 * End of function get_use_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_mgt_settable_log_sync_interval
 * Description  : Get the mgt settable log announce interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_log_sync_interval   -   Pointer to read the mgt settable log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_mgt_settable_log_sync_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_sync_interval)
{
    return read_mgt_settable_log_sync_interval(instance - 1, port_number - 1, p_log_sync_interval);
}
/**********************************************************************************************************************
 * End of function get_mgt_settable_log_sync_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_sync_receipt_timeout
 * Description  : Get the sync receipt timeout interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_log_sync_interval   -   Pointer to read the mgt settable log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_sync_receipt_timeout(uint8_t instance, uint16_t port_number, uint8_t * p_timeout)
{
    return read_sync_receipt_timeout(instance - 1, port_number - 1, p_timeout);
}
/**********************************************************************************************************************
 * End of function get_sync_receipt_timeout
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_initial_log_pdelay_req_interval
 * Description  : Get the initial log pdelay request interval value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_log_pdelay_req_interval -   Pointer to read the initial log sync interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_initial_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_pdelay_req_interval)
{
    return read_initial_log_pdelay_req_interval(instance - 1, port_number - 1, p_log_pdelay_req_interval);
}
/**********************************************************************************************************************
 * End of function get_initial_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_current_log_pdelay_req_interval
 * Description  : Get the current log pdelay request interval value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_log_pdelay_req_interval -   Pointer to read the current log pdelay request interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_current_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_pdelay_req_interval)
{
    return read_current_log_pdelay_req_interval(instance - 1, port_number - 1, p_log_pdelay_req_interval);
}
/**********************************************************************************************************************
 * End of function get_current_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_use_mgt_settable_log_pdelay_req_interval
 * Description  : Get the use mgt settable log pdelay request interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_used_unused         -   Pointer to read if mgt settable log pdelay request interval is used or not
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_use_mgt_settable_log_pdelay_req_interval(uint8_t instance, uint16_t port_number, \
        bool * p_used_unused)
{
    return read_use_mgt_settable_log_pdelay_req_interval(instance - 1, port_number - 1, p_used_unused);
}
/**********************************************************************************************************************
 * End of function get_use_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_mgt_settable_log_pdelay_req_interval
 * Description  : Get the mgt settable log pdelay request interval value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_log_pdelay_req_interval -   Pointer to read the current log pdelay request interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_mgt_settable_log_pdelay_req_interval (uint8_t instance, uint16_t port_number, \
    int8_t * p_log_pdelay_req_inteval)
{
    return read_mgt_settable_log_pdelay_req_interval(instance - 1, port_number - 1, p_log_pdelay_req_inteval);
}
/**********************************************************************************************************************
 * End of function get_mgt_settable_log_pdelay_req_interval
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * Function Name: get_initial_log_gptp_capable_message_interval
 * Description  : Get the initial log gptp capable message interval value
 * Arguments    : instance                             -   The ptp instance
 *                port_number                          -   The ethernet port number
 *                p_log_gptp_capable_message_interval  -   Pointer to read the initial log gptp capable message interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_initial_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_gptp_capable_message_interval)
{
    return read_initial_log_gptp_capable_message_interval(instance - 1, port_number - 1, p_log_gptp_capable_message_interval);
}
/**********************************************************************************************************************
 * End of function get_initial_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_current_log_gptp_capable_message_interval
 * Description  : Get the current log gptp capable message interval value
 * Arguments    : instance                             -   The ptp instance
 *                port_number                          -   The ethernet port number
 *                p_log_gptp_capable_message_interval  -   Pointer to read the current log gptp capable message interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_current_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, int8_t * p_log_gptp_capable_message_interval)
{
    return read_current_log_gptp_capable_message_interval(instance - 1, port_number - 1, p_log_gptp_capable_message_interval);
}
/**********************************************************************************************************************
 * End of function get_current_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_use_mgt_settable_log_gptp_capable_message_interval
 * Description  : Get the use mgt settable log gptp capable message interval value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_used_unused         -   Pointer to read if mgt settable log gptp capable message interval is used or not
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_use_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
        bool * p_used_unused)
{
    return read_use_mgt_settable_log_gptp_capable_message_interval(instance - 1, port_number - 1, p_used_unused);
}
/**********************************************************************************************************************
 * End of function get_use_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_mgt_settable_log_gptp_capable_message_interval
 * Description  : Get the mgt settable log gptp capable message interval value
 * Arguments    : instance                             -   The ptp instance
 *                port_number                          -   The ethernet port number
 *                p_log_gptp_capable_message_interval  -   Pointer to read the current log gptp capable message interval
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_mgt_settable_log_gptp_capable_message_interval(uint8_t instance, uint16_t port_number, \
    int8_t * p_log_gptp_capable_message_interval)
{
    return read_mgt_settable_log_gptp_capable_message_interval(instance - 1, port_number - 1, p_log_gptp_capable_message_interval);
}
/**********************************************************************************************************************
 * End of function get_mgt_settable_log_gptp_capable_message_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_allowed_lost_responses
 * Description  : Get the allowed lost pdelay responses value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_allowed_lost_responses  -   Pointer to read the allowed lost pdelay responses value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_allowed_lost_responses(uint8_t instance, uint16_t port_number, uint8_t * p_allowed_lost_responses)
{
    return read_allowed_lost_responses(instance - 1, port_number - 1, p_allowed_lost_responses);
}
/**********************************************************************************************************************
 * End of function get_allowed_lost_responses
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_allowed_lost_responses
 * Description  : Get the allowed lost pdelay responses value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_allowed_lost_responses  -   Pointer to read the allowed lost pdelay responses value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_allowed_faults(uint8_t instance, uint16_t port_number, uint8_t * p_allowed_faults)
{
    return read_allowed_faults(instance - 1, port_number - 1, p_allowed_faults);
}
/**********************************************************************************************************************
 * End of function get_allowed_faults
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_sync_count
 * Description  : Get the rx sync count value
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                p_rx_sync_count   -   Pointer to read the rx sync count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_sync_count)
{
    return read_rx_sync_count(instance - 1, port_number - 1, p_rx_sync_count);
}
/**********************************************************************************************************************
 * End of function get_rx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_one_step_sync_count
 * Description  : Get the rx one step sync count value
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                p_rx_sync_count   -   Pointer to read the rx one step sync count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_one_step_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_one_step_sync_count)
{
    return read_rx_one_step_sync_count(instance - 1, port_number - 1, p_rx_one_step_sync_count);
}
/**********************************************************************************************************************
 * End of function get_rx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_follow_up_count
 * Description  : Get the rx follow up count value
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                p_rx_sync_count   -   Pointer to read the rx follow up count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_follow_up_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_follow_up_count)
{
    return read_rx_follow_up_count(instance - 1, port_number - 1, p_rx_follow_up_count);
}
/**********************************************************************************************************************
 * End of function get_rx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_pdelay_request_count
 * Description  : Get the rx pdelay request count value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_rx_pdelay_request_count -   Pointer to read the rx pdelay request count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_pdelay_request_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_request_count)
{
    return read_rx_pdelay_request_count(instance - 1, port_number - 1, p_rx_pdelay_request_count);
}
/**********************************************************************************************************************
 * End of function get_rx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_pdelay_response_count
 * Description  : Get the rx pdelay response count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_rx_pdelay_response_count    -   Pointer to read the rx pdelay response count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_pdelay_response_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_pdelay_response_count)
{
    return read_rx_pdelay_response_count(instance - 1, port_number - 1, p_rx_pdelay_response_count);
}
/**********************************************************************************************************************
 * End of function get_rx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_pdelay_response_fu_count
 * Description  : Get the rx pdelay response follow up count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_rx_pdelay_response_fu_count -   Pointer to read the rx pdelay response follow up count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_pdelay_response_fu_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_pdelay_response_fu_count)
{
    return read_rx_pdelay_response_fu_count(instance - 1, port_number - 1, p_rx_pdelay_response_fu_count);
}
/**********************************************************************************************************************
 * End of function get_rx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_announce_count
 * Description  : Get the rx announce count value
 * Arguments    : instance              -   The ptp instance
 *                port_number           -   The ethernet port number
 *                p_rx_announce_count   -   Pointer to read the rx announce count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_announce_count(uint8_t instance, uint16_t port_number, uint32_t * p_rx_announce_count)
{
    return read_rx_pdelay_response_fu_count(instance - 1, port_number - 1, p_rx_announce_count);
}
/**********************************************************************************************************************
 * End of function get_rx_announce_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_rx_ptp_packet_discard_count
 * Description  : Get the rx ptp packet discard count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_rx_ptp_packet_discard_count -   Pointer to read the rx ptp packet discard count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_rx_ptp_packet_discard_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_rx_ptp_packet_discard_count)
{
    return read_rx_ptp_packet_discard_count(instance - 1, port_number - 1, p_rx_ptp_packet_discard_count);
}
/**********************************************************************************************************************
 * End of function get_rx_ptp_packet_discard_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_sync_receipt_timeout_count
 * Description  : Get the sync receipt timeout count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_sync_receipt_timeout_count  -   Pointer to read the sync receipt timeout count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_sync_receipt_timeout_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_sync_receipt_timeout_count)
{
    return read_sync_receipt_timeout_count(instance - 1, port_number - 1, p_sync_receipt_timeout_count);
}
/**********************************************************************************************************************
 * End of function get_sync_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_announce_receipt_timeout_count
 * Description  : Get the announce receipt timeout count value
 * Arguments    : instance                          -   The ptp instance
 *                port_number                       -   The ethernet port number
 *                p_announce_receipt_timeout_count  -   Pointer to read the announce receipt timeout count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_announce_receipt_timeout_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_sync_receipt_timeout_count)
{
    return read_announce_receipt_timeout_count(instance - 1, port_number - 1, p_sync_receipt_timeout_count);
}
/**********************************************************************************************************************
 * End of function get_announce_receipt_timeout_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_pdelay_allowed_lost_responses_exceeded_count
 * Description  : Get the announce receipt timeout count value
 * Arguments    : instance                                          -   The ptp instance
 *                port_number                                       -   The ethernet port number
 *                p_pdelay_allowed_lost_responses_exceeded_count    -  Pointer to read the pdelay allwoed lost
 *                responses exceeded count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_pdelay_allowed_lost_responses_exceeded_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_pdelay_allowed_lost_responses_exceeded_count)
{
    return read_pdelay_allowed_lost_responses_exceeded_count(instance - 1, port_number - 1, \
            p_pdelay_allowed_lost_responses_exceeded_count);
}
/**********************************************************************************************************************
 * End of function get_pdelay_allowed_lost_responses_exceeded_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_sync_count
 * Description  : Get the tx sync count value
 * Arguments    : instance          -   The ptp instance
 *                port_number       -   The ethernet port number
 *                p_tx_sync_count   -  Pointer to read the tx sync count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_sync_count)
{
    return read_tx_sync_count(instance - 1, port_number - 1, p_tx_sync_count);
}
/**********************************************************************************************************************
 * End of function get_tx_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_one_step_sync_count
 * Description  : Get the tx one step sync count value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_tx_one_step_sync_count  -  Pointer to read the tx one step sync count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_one_step_sync_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_one_step_sync_count)
{
    return read_tx_one_step_sync_count(instance - 1, port_number - 1, p_tx_one_step_sync_count);
}
/**********************************************************************************************************************
 * End of function get_tx_one_step_sync_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_follow_up_count
 * Description  : Get the tx follow up count value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_tx_follow_up_count      -   Pointer to read the tx follow up count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_follow_up_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_follow_up_count)
{
    return read_tx_follow_up_count(instance - 1, port_number - 1, p_tx_follow_up_count);
}
/**********************************************************************************************************************
 * End of function get_tx_follow_up_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_pdelay_request_count
 * Description  : Get the tx pdelay request count value
 * Arguments    : instance                  -   The ptp instance
 *                port_number               -   The ethernet port number
 *                p_tx_pdelay_request_count -   Pointer to read the tx pdelay request count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_pdelay_request_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_request_count)
{
    return read_tx_pdelay_request_count(instance - 1, port_number - 1, p_tx_pdelay_request_count);
}
/**********************************************************************************************************************
 * End of function get_tx_pdelay_request_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_pdelay_response_count
 * Description  : Get the tx pdelay response count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_tx_pdelay_response_count    -   Pointer to read the tx pdelay response count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_pdelay_response_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_pdelay_response_count)
{
    return read_tx_pdelay_response_count(instance - 1, port_number - 1, p_tx_pdelay_response_count);
}
/**********************************************************************************************************************
 * End of function get_tx_pdelay_response_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_pdelay_response_fu_count
 * Description  : Get the tx pdelay response follow up count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_tx_pdelay_response_fu_count    -   Pointer to read the tx pdelay response follow up count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_pdelay_response_fu_count(uint8_t instance, uint16_t port_number, \
        uint32_t * p_tx_pdelay_response_fu_count)
{
    return read_tx_pdelay_response_fu_count(instance - 1, port_number - 1, p_tx_pdelay_response_fu_count);
}
/**********************************************************************************************************************
 * End of function get_tx_pdelay_response_fu_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_tx_announce_count
 * Description  : Get the tx announce count value
 * Arguments    : instance                      -   The ptp instance
 *                port_number                   -   The ethernet port number
 *                p_tx_announce_count    -   Pointer to read the tx announce count value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_tx_announce_count(uint8_t instance, uint16_t port_number, uint32_t * p_tx_announce_count)
{
    return read_tx_announce_count(instance - 1, port_number - 1, p_tx_announce_count);
}
/**********************************************************************************************************************
 * End of function get_tx_announce_count
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: get_time_value
 * Description  : Get the time value
 * Arguments    : instance      -   The instance for what the parameter should be changed
 *                seconds       -   Pointer to read the second value
 *                nanoseconds   -   Pointer to rad the nanosecond value
 * Return Value : error code
 *********************************************************************************************************************/
uint8_t get_time_value(uint8_t instance, uint32_t* p_seconds, \
        uint32_t* p_nanoseconds)
{
    return read_time_value(instance - 1, p_seconds, p_nanoseconds);
}
/**********************************************************************************************************************
 * End of function get_tx_announce_count
 *********************************************************************************************************************/
