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
 * File Name    : utils.c
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include "types.h"
#include "utils.h"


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
 * Function Name: convert_second_timestamp_to_frame_format
 * Description  : Convert the second value into the correspond frame field
 * Arguments    : timestamp     - second timestamp value
 *                frame_field   - Pointer to the frame field where the second time should be inserted
 * Return Value : None
 *********************************************************************************************************************/
void convert_second_timestamp_to_frame_format(st_timestamp_t* timestamp, uint8_t* frame_field)
{
    return;
}
/**********************************************************************************************************************
 * End of function convert_second_timestamp_to_frame_format
 *********************************************************************************************************************/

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
int64_t calculate_correction_field(int64_t current_correction_value, st_timestamp_t* rx_sync_timestamp, \
        st_timestamp_t* tx_sync_timestamp, uint32_t mean_link_delay, float64_t gm_rate_ration)
{
    int64_t new_correction_field_value     = 0;
    int64_t residence_time                 = 0;
    uint64_t rx_timestamp                   = 0;
    uint64_t tx_timestamp                   = 0;
    prepare_timestamps(rx_sync_timestamp, &rx_timestamp);
    prepare_timestamps(tx_sync_timestamp, &tx_timestamp);
    /*Cast the calculation to the result saving data type*/
    residence_time              = (int64_t) ((tx_timestamp - rx_timestamp)*gm_rate_ration);
    new_correction_field_value  = current_correction_value + ((residence_time + mean_link_delay)<<16);
    return new_correction_field_value;
}
/**********************************************************************************************************************
 * End of function calculate_correction_field
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: prepare_timestamps
 * Description  : Prepare a timestamp as total nanoseconds for calculation
 * Arguments    : timestamp_format  -   timestamp in the timestamp format structure
 *                calculation_value -   timestamp as 64-bit nanosecond total value for calculation
 * Return Value : None
 *********************************************************************************************************************/
void prepare_timestamps(st_timestamp_t* timestamp_format, uint64_t* calculation_value)
{
    uint64_t value = 0;

    value               = (uint64_t)timestamp_format->seconds_msb * (uint64_t)4294967295;
    value               = value + (uint64_t)timestamp_format->seconds_lsb;
    value               = value * (uint64_t)1000000000;
    value               = value + (uint64_t)timestamp_format->nanoseconds;
    *calculation_value  = value;

    return;
}
/**********************************************************************************************************************
 * End of function prepare_timestamps
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: calculate_send_interval
 * Description  : Calculate the send interval in milliseconds based on the log interval
 * Arguments    : log_send_interval - The log sync interval value
 *                send_interval     - The send_interval in the unit of nanoseconds
 * Return Value : None
 *********************************************************************************************************************/
void calculate_send_interval(int8_t log_send_interval, uint64_t* send_interval)
{
    uint64_t result = 0;

    result          = (uint64_t)(pow((double)2,(double)log_send_interval) * 1e9);
    *send_interval  = result;

    return;
}
/**********************************************************************************************************************
 * End of function calculate_send_interval
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: convert_clock_identity
 * Description  : Convert the clock identity to a integer value for comparsion
 * Arguments    : p_clock_identity  - The clock identity
 *                p_compare_value   - The converted clock id value for comparsion
 * Return Value : None
 *********************************************************************************************************************/
void convert_clock_identity (st_clock_identity_t * p_clock_identity, uint64_t * p_compare_value)
{
    uint64_t    compare_value   = 0;
    uint8_t     cnt             = 0;

    for (cnt = 0; cnt < 8; cnt++)
    {
        compare_value = compare_value | *(p_clock_identity->element + cnt);
        if (cnt < 7)
        {
            compare_value = compare_value << 8;
        }
    }

    *p_compare_value  = compare_value;

    return ;
}
/**********************************************************************************************************************
 * End of function convert_clock_identity
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: build_timer_id
 * Description  : Build the timer_id from instance number and port number
 * Arguments    : instance      - The number of the instance
 *                port_number   - The number of the port
 *                p_timer_id    - The resulting timer_id
 * Return Value : None
 *********************************************************************************************************************/
void build_timer_id(uint8_t instance, uint16_t port_number, uint16_t* p_timer_id)
{
    uint16_t timer_id = 0;

    timer_id = instance << 8;
    timer_id = timer_id + port_number;

    *p_timer_id = timer_id;

    return;
}
/**********************************************************************************************************************
 * End of function build_timer_id
 *********************************************************************************************************************/

/**********************************************************************************************************************
 * Function Name: convert_timer_id
 * Description  : Convert the timer_id to the instance number and port_number
 * Arguments    : timer_id      - The timer_id
 *                instance      - The resulting instance number
 *                port_number   - The resulting port_number
 * Return Value : None
 *********************************************************************************************************************/
void convert_timer_id(uint16_t timer_id, uint8_t* p_instance, uint16_t* p_port_number)
{
    uint8_t     instance    = 0;
    uint16_t    port_number = 0;
/*     printf("\ntimer_id %04x", timer_id); */
    instance    = (timer_id & 0xFF00) >> 8;
/*     printf("\ninstance %u", instance);
    printf("\ntimer_id %04x", timer_id); */
    port_number = timer_id & 0x00FF;
/*     printf("\nport_number %u", port_number);
    printf("\ntimer_id %04x", timer_id); */
    *p_instance     = instance;
    *p_port_number  = port_number;

    return;
}

/**********************************************************************************************************************
 * Function Name: calculate_timestamp_difference
 * Description  : calculate the difference between two timestamps
 * Arguments    : ts_a          - The earliest timestamp
 *                ts_b          - The latest timestamp
 *                ts_result     - The resulting difference in timestamp format
 * Return Value : None
 *********************************************************************************************************************/
uint8_t calculate_timestamp_difference (st_timestamp_t* ts_a, st_timestamp_t* ts_b,\
                                    st_timestamp_t* ts_result)
{
    uint8_t err = 0;

    if ((NULL == ts_a) || (NULL == ts_b) || (NULL == ts_result))
    {
        err = 1;
    }
    else
    {
        st_timestamp_t ts_upper = *ts_b;
        st_timestamp_t ts_lower = *ts_a;
        uint64_t ts_a_total_nanoseconds = 0;
        uint64_t ts_b_total_nanoseconds = 0;
        int64_t difference = 0;
        uint8_t lsb_buffer = 0;
        uint8_t msb_buffer = 0;

        prepare_timestamps(ts_a, &ts_a_total_nanoseconds);
        prepare_timestamps(ts_b, &ts_b_total_nanoseconds);

        if (ts_b_total_nanoseconds < ts_a_total_nanoseconds)
        {
            ts_upper = *ts_a;
            ts_lower = *ts_b;
        }

        difference = (int64_t)ts_upper.nanoseconds - (int64_t)ts_lower.nanoseconds;
        if (difference < 0)
        {
            ts_result->nanoseconds = ONE_SECOND - ((uint32_t)abs(difference));
            lsb_buffer++;
        }
        else
        {
            ts_result->nanoseconds = (uint32_t)difference;
        }

        difference = 0;

        difference = (int64_t)ts_upper.seconds_lsb - (int64_t)ts_lower.seconds_lsb - lsb_buffer;
        if (difference < 0)
        {
            ts_result->seconds_lsb = MAX_UINT32_T - ((uint32_t)abs(difference)) + 1;
            msb_buffer++;
        }
        else
        {
            ts_result->seconds_lsb = (uint32_t)difference;
        }

        difference = 0;

        difference = (int64_t)ts_upper.seconds_msb - (int64_t)ts_lower.seconds_msb - msb_buffer;
        ts_result->seconds_msb = (uint16_t)difference;
    }

    return err;
}
/**********************************************************************************************************************
 * End of function calculate_timestamp_difference
 *********************************************************************************************************************/

 /**********************************************************************************************************************
 * Function Name: convert_nanoseconds_to_timestamp
 * Description  : convert a unsigned 64bit total nanseconds value to a timestamp structure
 * Arguments    : nanoseconds        - Total nanoseconds
 *                timestamp          - The timestamp for return value
 * Return Value : None
 *********************************************************************************************************************/
uint8_t convert_nanoseconds_to_timestamp (uint64_t* nanoseconds, st_timestamp_t* timestamp)
{
    uint8_t err = 0;

    if ((NULL == nanoseconds) || (NULL == timestamp))
        {
            err = 1;
        }
        else
        {
            uint64_t buffer_seconds = 0;
            uint64_t buffer_seconds_lsb = 0;
            uint64_t buffer_seconds_msb = 0;

            buffer_seconds              = *nanoseconds / ONE_SECOND;
            timestamp->nanoseconds      = *nanoseconds % ONE_SECOND;
            if (buffer_seconds >= MAX_UINT32_T)
            {
                buffer_seconds_msb      = buffer_seconds / (((uint64_t) (MAX_UINT32_T)) + 1);
                buffer_seconds_lsb      = buffer_seconds % (((uint64_t) (MAX_UINT32_T)) + 1);
                timestamp->seconds_msb  = (uint16_t)buffer_seconds_msb;
                timestamp->seconds_lsb  = (uint32_t)buffer_seconds_lsb;
            }
            else
            {
                timestamp->seconds_msb  = 0;
                timestamp->seconds_lsb  = (uint32_t)buffer_seconds;
            }
        }

        return err;
}
/**********************************************************************************************************************
* End of function convert_nanoseconds_to_timestamp
*********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: change_rtos_timer_interval
 * Description  : Change the interval of a freeRTOS Timer
 * Arguments    : timer_handle - The handle of the Timer
 *                new_interval_ms - New interval in ms
 * Return Value : error code -  0 : succesful
 *                             -1 : unsuccessful
 *********************************************************************************************************************/
int8_t change_rtos_timer_interval(TimerHandle_t timer_handle,uint32_t new_interval_ms)
{
    uint8_t     stop_timer_after_change = 0;
    uint32_t    current_send_interval = 0;

    if(NULL != timer_handle)
    {

        current_send_interval = (uint32_t)xTimerGetPeriod(timer_handle)*portTICK_PERIOD_MS;
        if(new_interval_ms!=current_send_interval)
        {
            if(pdFALSE == xTimerIsTimerActive(timer_handle))
            {
                stop_timer_after_change = 1;
            }

            if (pdFAIL == xTimerChangePeriod(timer_handle,new_interval_ms/portTICK_PERIOD_MS,0))
            {
                return -1;
            }
            else
            {
                if(1 == stop_timer_after_change)
                {
                    xTimerStop(timer_handle,0);
                }
                return 0;
            }
        }
        return 0;
    }
    else
    {
        return -1;
    }
    return -1;
}
/**********************************************************************************************************************
 * End of function change_rtos_timer_interval
 *********************************************************************************************************************/


/**********************************************************************************************************************
 * Function Name: change_rtos_timer_log_interval
 * Description  : Change the interval of a freeRTOS Timer
 * Arguments    : timer_handle - The handle of the Timer
 *                log_interval  - The new log interval
 * Return Value : error code -  0 : succesful
 *                             -1 : unsuccessful
 *********************************************************************************************************************/
int8_t change_rtos_timer_log_interval(TimerHandle_t timer_handle,int8_t log_interval)
{
    return(change_rtos_timer_interval(timer_handle,(uint32_t)(pow(2,log_interval)*1000)));
}
/**********************************************************************************************************************
 * End of function change_rtos_timer_log_interval
 *********************************************************************************************************************/
