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
 * File Name    : bmca.h
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "frame_format.h"

#include "rm_gptp_sys_port_internal.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#ifndef UTILS_H_
#define UTILS_H_

#define ONE_SECOND              ((uint32_t)1000000000)
#define MAX_UINT32_T            ((uint32_t)4294967295)

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: convert_second_timestamp_to_frame_format
 * Description  : Convert the second value into the correspond frame field
 * Arguments    : timestamp     - second timestamp value
 *                frame_field   - Pointer to the frame field where the second time should be inserted
 * Return Value : None
 *********************************************************************************************************************/
void convert_second_timestamp_to_frame_format (st_timestamp_t * timestamp, uint8_t * frame_field);

/**********************************************************************************************************************
 * Function Name: calculate_correction_field
 * Description  : Calculate the value for the correction field
 * Arguments    : current_correction_value  - The current correction field value
 *                rx_sync_timestamp         - The associated ingress timestamp
 *                tx_sync_timestamp         - The associated egress timestamp
 *                mean_link_delay           - The associated mean link delay
 *                gm_rate_ratio             - The frequency offset between GM and this device
 * Return Value : correction_value          - Updated correction field value
 *********************************************************************************************************************/
int64_t calculate_correction_field (int64_t current_correction_value, st_timestamp_t * rx_sync_timestamp, \
        st_timestamp_t* tx_sync_timestamp, uint32_t mean_link_delay, float64_t gm_rate_ratio);

/**********************************************************************************************************************
 * Function Name: prepare_timestamps
 * Description  : Prepare a timestamp as total nanoseconds for calculation
 * Arguments    : timestamp_format  -   timestamp in the timestamp format structure
 *                calculation_value -   timestamp as 64-bit nanosecond total value for calculation
 * Return Value : None
 *********************************************************************************************************************/
void prepare_timestamps (st_timestamp_t * timestamp_format, uint64_t * calculation_value);

/**********************************************************************************************************************
 * Function Name: calculate_send_interval
 * Description  : Calculate the send interval in milliseconds based on the log interval
 * Arguments    : log_send_interval - The log sync interval value
 *                send_interval     - The send_interval in the unit of nanoseconds
 * Return Value : None
 *********************************************************************************************************************/
void calculate_send_interval (int8_t log_send_interval, uint64_t * send_interval);

/**********************************************************************************************************************
 * Function Name: convert_clock_identity
 * Description  : Convert the clock identity to a integer value for comparsion
 * Arguments    : p_clock_identity  - The clock identity
 *                p_compare_value   - The converted clock id value for comparsion
 * Return Value : None
 *********************************************************************************************************************/
void convert_clock_identity (st_clock_identity_t * p_clock_identity, uint64_t * p_compare_value);

/**********************************************************************************************************************
 * Function Name: build_timer_id
 * Description  : Build the timer_id from instance number and port number
 * Arguments    : instance      - The number of the instance
 *                port_number   - The number of the port
 *                p_timer_id    - The resulting timer_id
 * Return Value : None
 *********************************************************************************************************************/
void build_timer_id (uint8_t instance, uint16_t port_number, uint16_t* p_timer_id);

/**********************************************************************************************************************
 * Function Name: convert_timer_id
 * Description  : Convert the timer_id to the instance number and port_number
 * Arguments    : timer_id      - The timer_id
 *                instance      - The resulting instance number
 *                port_number   - The resulting port_number
 * Return Value : None
 *********************************************************************************************************************/
void convert_timer_id (uint16_t timer_id, uint8_t* p_instance, uint16_t* p_port_number);

/**********************************************************************************************************************
 * Function Name: calculate_timestamp_difference
 * Description  : calculate the difference between two timestamps
 * Arguments    : ts_a          - The earliest timestamp
 *                ts_b          - The latest timestamp
 *                ts_result     - The resulting difference in timestamp format
 * Return Value : None
 *********************************************************************************************************************/
uint8_t calculate_timestamp_difference (st_timestamp_t* ts_a, st_timestamp_t* ts_b,\
                                st_timestamp_t* ts_result);

/**********************************************************************************************************************
 * Function Name: calculate_timestamp_difference
 * Description  : calculate the difference between two timestamps
 * Arguments    : ts_a          - The earliest timestamp
 *                ts_b          - The latest timestamp
 *                ts_result     - The resulting difference in timestamp format
 * Return Value : None
 *********************************************************************************************************************/
uint8_t convert_nanoseconds_to_timestamp (uint64_t* nanoseconds, st_timestamp_t* timestamp);

/**********************************************************************************************************************
 * Function Name: change_rtos_timer_interval
 * Description  : Change the interval of a freeRTOS Timer
 * Arguments    : timer_handle - The handle of the Timer
 *                interval_ms   - The new interval in ms
 * Return Value : error code -  0 : succesful
 *                             -1 : unsuccessful
 *********************************************************************************************************************/
int8_t change_rtos_timer_interval(TimerHandle_t timer_handle,uint32_t interval_ms);

/**********************************************************************************************************************
 * Function Name: change_rtos_timer_log_interval
 * Description  : Change the interval of a freeRTOS Timer
 * Arguments    : timer_handle - The handle of the Timer
 *                log_interval  - The new log interval
 * Return Value : error code -  0 : succesful
 *                             -1 : unsuccessful
 *********************************************************************************************************************/
int8_t change_rtos_timer_log_interval(TimerHandle_t timer_handle,int8_t log_interval);

#endif /*UTILS_H_*/
