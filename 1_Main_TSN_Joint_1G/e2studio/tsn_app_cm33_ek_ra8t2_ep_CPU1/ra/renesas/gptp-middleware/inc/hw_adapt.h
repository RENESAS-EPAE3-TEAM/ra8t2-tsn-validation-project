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
 * File Name    : hw_adapt.h
 * Version      : 0.01
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description

 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "device_properties.h"
#include "frame_format.h"

#include "rm_gptp_eswm.h"

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/

#ifndef HW_API_H_
#define HW_API_H_

//#define ETHPORT_TYPE_PTP            (0xF788U)
#define ETHPORT_TYPE_PTP            (0x88F7U)
#define GPTP_MULTICAST_DEST_ADDR    {0x01,0x80,0xC2,0x00,0x00,0x0E}

/* modify 2026-09-29: ETHSW clock frequency, used by adjust_clock() to convert an offset [ns] into timer
 * increment units. Was fixed at 200 MHz; on a 250 MHz clock every correction came out 25 % too strong. */
/* TEMP TEST (A/B vs Renesas sample): 1 = servo + constants exactly as the sample project (legacy servo,
 * 5 ns TIV, CLOCK_FREQ 200 MHz); 0 = PI servo with 250 MHz constants. Revert to 0 if no better. */
#define GPTP_SERVO_SAMPLE_COMPAT    (0)

#if GPTP_SERVO_SAMPLE_COMPAT
#define CLOCK_FREQ      (200000000)
#elif (5 == ETHSW_CLOCK_PERIOD)
#define CLOCK_FREQ      (200000000)   /* 5 ns clock, unchanged */
#elif (4 == ETHSW_CLOCK_PERIOD)
#define CLOCK_FREQ      (250000000)   /* 4 ns clock */
#endif
#define MAX_ADJ         (1000000)
#define REGISTER_SIZE   (0x80000000)
#define CLOCK_SPEED_UP  (9)
#define CLOCK_SLOW_DOWN (7)

#define LINK_DOWN       (0)
#define LINK_UP         (1)

/* modify 2026-10-07: IPV (INFO1.IPV / egress queue) gPTP frames are written with, used by gptp_write().
 * 0 for this project -- lwIP is on 1 (app_ether.h). Same spelling as app_ether.h's GPTP_IPV so both
 * headers can be included together. */
#ifndef GPTP_IPV
#define GPTP_IPV        (0U)
#endif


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
 * Function Name: initialize_ptp_hardware_functionality
 * Description  : initialize the ptp functions from the hardware
 * Arguments    : None
 * Return Value : None
 *********************************************************************************************************************/
void initialize_ptp_hardware_functionality (void);

/**********************************************************************************************************************
 * Function Name: send_frame
 * Description  : send a ptp frame
 * Arguments    : port_number       - The number of the egress ethernet port
 *                frame_length      - The length of the egress ptp frame
 *                frame_buffer      - Pointer to the frame buffer of the egress ptp frame
 *                tx_timestamp      - Return parameter for the tx timestamp if a timestamp is generated
 *                master_timestamp  - Is true if the time of the local clock is needed
 * Return Value : usr_err_t
 *********************************************************************************************************************/
void send_frame(uint16_t port_number, uint16_t frame_length, uint8_t *frame_buffer, st_timestamp_t *tx_timestamp,
                bool master_timestamp);

/**********************************************************************************************************************
 * Function Name: set_clock_value
 * Description  : Set the clock to an new time value
 * Arguments    : clock_id      - The clock id of the clock that should be set
 *                p_time_to_set   - The time that should be set
 * Return Value : None
 *********************************************************************************************************************/
void set_clock_value (uint8_t clock_id, st_timestamp_t * p_time_to_set);

void set_and_adjust(uint8_t clock_id, int64_t offset_from_master);

/**********************************************************************************************************************
 * Function Name: get_clock_value
 * Description  : Get the current time value in a timestamp format
 * Arguments    : clock_id              - The clock id of the clock that should be read
 *                current_clock_Value   - The current clock value
 * Return Value : None
 *********************************************************************************************************************/
void get_clock_value (uint8_t clock_id, st_timestamp_t * current_clock_value);

/**********************************************************************************************************************
 * Function Name: get_clock_value_all
 * Description  : Get the current time value of bpth timers in a timestamp format
 * Arguments    : p_current_clock_value1    - First timer value
 *                p_current_clock_value2    - Second timer value
 * Return Value : None
 *********************************************************************************************************************/
void get_clock_value_all (st_timestamp_t * p_current_clock_value1, st_timestamp_t * p_current_clock_value2);

/**********************************************************************************************************************
 * Function Name: adjust_clock
 * Description  : Adjust the clock
 * Arguments    : clock_id  - The clock id of the clock which should be adjusted
 *                offset    - The offset that should be adjusted
 * Return Value : None
 *********************************************************************************************************************/
void adjust_clock (uint8_t clock_id, int64_t offset);

/**********************************************************************************************************************
 * Function Name: get_link_state
 * Description  : Get the link state for a port number
 * Arguments    : port_number   - The port number of the port where the link state should be checked
 *                state         - The link state
 * Return Value : None
 *********************************************************************************************************************/
void get_link_state (uint16_t port_number, uint8_t * state);

/**********************************************************************************************************************
 * Function Name: get_link_speed
 * Description  : Get the link state for a port number
 * Arguments    : port_number   - The port number of the port where the link speed should be read
 *                p_link_speed  - The link speed
 * Return Value : error_value
 *********************************************************************************************************************/

// int8_t get_link_speed(uint16_t port_number, uint8_t * p_link_speed);

/**********************************************************************************************************************
 * Function Name: get_src_mac_addr
 * Description  : Get the source mac address of a port
 * Arguments    : None
 * Return Value : port_src_mac_addr - Pointer to the associated source mac address
 *********************************************************************************************************************/
uint8_t * get_src_mac_address (void);

fsp_err_t gptp_initialize(gptp_eswm_instance_ctrl_t * const p_ctrl);

fsp_err_t gptp_link_process(void);
void gptp_read(void);
void gptp_send(void);

/***********************************************************************************************************************
 * modify 2026-09-18 -- real EtherType demux for gptp_recv_func() (superseded 2026-09-24 -- see below for where
 * the demux lives now; the hazard this paragraph explains is still the whole reason it has to exist somewhere).
 *
 * Before the 2026-09-18 patch, gptp_recv_func() (hw_adapt.c) treated every received frame on every port as if
 * it were an 802.1AS frame: it always read a "message ID" out of a fixed byte offset and dispatched on it,
 * regardless of the frame's actual EtherType. Sync/FollowUp/Announce/Signaling happened to be filtered out for
 * non-PTP traffic anyway (a domain-number field read from the same non-PTP payload rarely matches a configured
 * domain), but the Pdelay Request/Response/ResponseFollowUp path has no such check at all -- any non-PTP frame
 * whose byte at the message-ID offset happens to match a Pdelay message ID would call into the Pdelay state
 * machine with garbage payload. A non-PTP frame must never reach receive_8021_as_frame().
 *
 * modify 2026-09-24 -- RX inversion: classification moved to the application, out of gptp_recv_func().
 *
 * gptp_recv_func() is now externally linked and no longer demuxes anything itself -- every frame passed to it
 * is treated as PTP, exactly like before the 2026-09-18 patch. What keeps non-PTP frames from ever reaching it
 * is app_ether.c's app_ether_rx_poll(), the RX pump: it reproduces gptp_read()'s own read/timestamp/
 * bufferRelease loop (see gptp_read() below), reads the EtherType itself (looking past one VLAN tag, same as
 * the old demux did), and only calls gptp_recv_func() for frames that are actually EtherType 0x88F7 --
 * everything else goes straight to the registered Joint or lwIP handler instead. gptp_register_rx_pump() is
 * how app_ether_rx_init() installs that pump; gptp_read() delegates to it once one is registered.
 * app_ether_rx_init() is called unconditionally at startup, before the gPTP RX task can exist (see
 * app_feature_registry_init()), so the no-pump branch in gptp_read() is a defensive fallback only -- a real
 * build never runs it -- and that fallback is exactly the old dangerous PTP-only behaviour, kept intentionally
 * so this file's own semantics are unchanged when nothing has replaced them.
 *
 * app_ether.c calls gptp_recv_func() directly (no wrapper) -- a prior version of this patch added a
 * gptp_deliver_ptp_frame() indirection to keep gptp_recv_func() static, superseded 2026-09-27: the extra
 * indirection was not worth carrying, so gptp_recv_func() is externally linked instead, matching the 6.6.0
 * patch's approach.
 *
 * modify 2026-10-07 -- FSP 6.7.0 beta.0 added its own (still "TEMP_FIX"-labelled) EtherType guard inside
 * gptp_recv_func() itself (GPTP_TAS_PHASE2_TEMP_FIX), kept here as a harmless defensive second check -- the
 * RX pump above already guarantees only PTP frames reach this function in a real build, so it is normally a
 * no-op, but it also means the never-exercised no-pump fallback in gptp_read() is no longer dangerous even if
 * someone did hit it.
 **********************************************************************************************************************/
void gptp_recv_func(uint8_t *recv_buff,
                    uint16_t recv_size,
                    uint16_t recv_port,
                    rmac_timestamp_t * p_timestamp);

/** RX pump: called by gptp_read() in place of its own read loop once registered. Takes no arguments and
 *  returns nothing -- app_ether_rx_poll() (app_ether.c) owns every detail of the read/classify/dispatch cycle
 *  itself, this is just the hook that lets it run on the gPTP RX task's context. */
typedef void (* gptp_rx_pump_t)(void);

void gptp_register_rx_pump(gptp_rx_pump_t pump);

#endif /*HW_API_H_*/
