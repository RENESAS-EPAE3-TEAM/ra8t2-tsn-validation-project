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
 * File Name    : types.h
 * Version      : 0.01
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
#ifndef TYPES_H_
#define TYPES_H_

#define float64_t long double

/* Use if a short value need to be switched from host to network format*/
#define     HTONS(s) ((unsigned short)(((unsigned short)(s) >> 8) | ((unsigned short)(s) << 8)))

/* Use if a short value need to be switched from network to host format*/
#define     NTOHS(s) ((unsigned short)(((unsigned short)(s) >> 8) | ((unsigned short)(s) << 8)))

/* Use if a long value need to be switched from host to network format*/
#define     HTONL(l) ( ((l & 0x000000ff) << 24) | \
            ((l & 0x0000ff00) << 8) | \
            ((l & 0x00ff0000) >> 8) | \
            ((l & 0xff000000) >> 24) )

/* Use if a long value need to be switched from network to host format*/
#define     NTOHL(l) ( ((l & 0x000000ff) << 24) | \
            ((l & 0x0000ff00) << 8) | \
            ((l & 0x00ff0000) >> 8) | \
            ((l & 0xff000000) >> 24) )

/* Use if a long long value need to be switched from host to network format*/
#define HTONLL(ll) (((ll & 0x00000000000000ff) << 56) | \
                    ((ll & 0x000000000000ff00) << 40) | \
                    ((ll & 0x0000000000ff0000) << 24) | \
                    ((ll & 0x00000000ff000000) << 8) | \
                    ((ll & 0x000000ff00000000) >> 8) | \
                    ((ll & 0x0000ff0000000000) >> 24) | \
                    ((ll & 0x00ff000000000000) >> 40) | \
                    ((ll & 0xff00000000000000) >> 56) )

/* Use if a long long value need to be switched from network to host format*/
#define NTOHLL(ll) (((ll & 0x00000000000000ff) << 56) | \
                    ((ll & 0x000000000000ff00) << 40) | \
                    ((ll & 0x0000000000ff0000) << 24) | \
                    ((ll & 0x00000000ff000000) << 8) | \
                    ((ll & 0x000000ff00000000) >> 8) | \
                    ((ll & 0x0000ff0000000000) >> 24) | \
                    ((ll & 0x00ff000000000000) >> 40) | \
                    ((ll & 0xff00000000000000) >> 56) )

/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/
typedef struct uint96_t
{
    uint16_t nanoseconds_msb;
    uint64_t nanoseconds_lsb;
    uint16_t fractional_nanoseconds;
}__attribute__((packed)) uint96_t;

typedef uint96_t uscaled_ns_t;

typedef struct int96_t
{
    int16_t nanoseconds_msb;
    int64_t nanoseconds_lsb;
    int16_t fractional_nanoseconds;
}__attribute__((packed)) int96_t;

typedef int96_t scaled_ns_t;

typedef int64_t time_interval_t;
/* The structure of a clock identity */
typedef struct st_clock_identity
{
    uint8_t element[8];
}__attribute__((packed)) st_clock_identity_t;

/* The Strurcture of the port identnty */
typedef struct st_port_identity
{
    st_clock_identity_t clock_identity;
    uint16_t            port_number;
}__attribute__((packed)) st_port_identity_t;

/* The Structure of the origin timestamp */
typedef struct st_timestamp
{
    uint16_t seconds_msb;
    uint32_t seconds_lsb;
    uint32_t nanoseconds;
}__attribute__((packed)) st_timestamp_t;

/* The structure for clock quality elements */
typedef struct st_clock_quality
{
    uint8_t     clock_class;
    uint8_t     clock_accuracy;
    uint16_t    offset_scaled_log_variance;
}__attribute__((packed)) st_clock_quality_t;

/* The structure of the clock identity array path sequence */
typedef struct st_path_sequence
{
    st_clock_identity_t clock_identity;
}__attribute__((packed)) st_path_sequence_t;

/* Enum for different possible time sources */
typedef enum e_time_source_t
{
    atomic_clock = 0x10,
    gps = 0x20,
    terrestrial_radio = 0x30,
    ptp = 0x40,
    ntp = 0x50,
    hand_set = 0x60,
    other = 0x90,
    internal_oscillator = 0xA0
}e_time_source_t;

/* Enum for info_is parameters*/
typedef enum e_info_is_t
{
    received = 0,
    mine,
    aged,
    disabled
}e_info_is_t;

/*Enum for port states*/
typedef enum e_port_state_t
{
    disabled_port = 3,
    master_port = 6,
    passive_port = 7,
    slave_port = 9
}e_port_state_t;

/*Enum for delay mechanisms*/
typedef enum e_delay_mechanism_t
{
    p2p         = 0x02,
    common_p2p  = 0x03,
    special     = 0x04
}e_delay_mechanism_t;

/*Enum for rcv_info function in BMCA*/

typedef enum e_rcv_info
{
    superior_master_info = 0,
    repeated_master_info,
    inferior_master_info,
    other_info
}e_rcv_info_t;

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/
#endif /*TYPES_H_*/
