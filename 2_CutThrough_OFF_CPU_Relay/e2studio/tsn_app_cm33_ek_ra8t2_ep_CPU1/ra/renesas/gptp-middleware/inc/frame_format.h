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
 * File Name    : frame_format.h
 * Version      : 0.1
 *********************************************************************************************************************/
/**********************************************************************************************************************
 * History : DD.MM.YYYY Version  Description
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Includes   <System Includes> , "Project Includes"
 *********************************************************************************************************************/
#include "types.h"

#ifndef FRAME_FORMAT_H_
#define FRAME_FORMAT_H_

/**********************************************************************************************************************
 Macro definitions
 *********************************************************************************************************************/
#define PTP_ETHER_TYPE                  (0x88F7)
#define ETH_HEADER_LEN                  (0x000E)

#define MGMT_TAG_LENGTH                (8)

#define VERSION_PTPV2                   (0x02)

#define MINOR_VERSION_PTP               (0x01)
#define SDOID_PTP                       (0x0000)
#define SDOID_GPTP                      (0x0100)
#define SDOID_CMLDS                     (0x0200)

#define MESSAGE_ID_OFFSET               (14)
#define RX_FRAME_MESSAGE_ID_OFFSET      (MESSAGE_ID_OFFSET)
#define MESSAGE_ID_SYNC                 (0x00)
#define MESSAGE_ID_PDELAY_REQUEST       (0x02)
#define MESSAGE_ID_PDELAY_RESPONSE      (0x03)
#define MESSAGE_ID_FOLLOW_UP            (0x08)
#define MESSAGE_ID_PDELAY_RESPONSE_FU   (0x0A)
#define MESSAGE_ID_ANNOUNCE             (0x0B)
#define MESSAGE_ID_SIGNALING            (0x0C)
#define MESSAGE_ID_SIGNALING_GPTP_CAPABLE (0x0F) // custom type for distinction of cyclic generated messages
#define MESSAGE_ID_MASK                 (0x0F)

#define CONTROL_FIELD                    (0x00)
#define CONTROL_FIELD_OTHER              (0x05)

#define MESSAGE_LEN_SYNC                (0x002C)
#define MESSAGE_LEN_PDELAY_REQUEST      (0x0036)
#define MESSAGE_LEN_FOLLOW_UP           (0x004C)
#define MESSAGE_LEN_PDELAY_RESPONSE     (0x0036)
#define MESSAGE_LEN_PDELAY_RESPONSE_FU  (0x0036)
#define MESSAGE_LEN_ANNOUNCE            (0x004C)
#define MESSAGE_LEN_GPTP_CAPABLE        (0x003C)

#define NO_FLAGS                        (0x0000)
#define TWOSTEP_FLAG                    (0x0200)
#define PTP_TRACEABLE                   (0x0008)

#define DOMAIN_NUMBER_OFFSET            (18)

#define TLV_TYPE_SIGNALING_OFFSET           (58)
#define ORG_SUB_TYPE_GPTP_SIGNALING_OFFFSET (65)
#define TLV_TYPE_ORGANIZATION_EXTENSION     (0x0003)
#define TLV_TYPE_PATH_TRACE                 (0x0008)
#define TLV_TYPE_MESSAGE_INTERVAL_REQUEST   (0x0003)
#define TLV_TYPE_GPTP_CAPABLE               (0x8000)
#define GPTP_CAPABLE_TLV_LEN                (0x000C)

#define TLV_TYPE_ORGANIZATION_EXTENSION_LEN (0x001C)

#define ORGANIZATION_ID                             (32962)
#define ORGANIZATION_SUB_TYPE                       (1)
#define ORGANIZATION_ID_LEN                         (3)
#define ORGANIZATION_SUB_TYPE_LEN                   (3)
#define LAST_GM_PHASE_CHANGE_LEN                    (12)
#define ORGANIZATION_SUB_TYPE_GPTP_CAPABLE          (0x4)
#define ORGANIZATION_SUB_TYPE_GPTP_INTERVAL_REQUEST (0x5)

#define STOP_SENDING            (127)
#define SET_CURRENT_TO_INITAL   (126)
#define NO_CHANGE               (-128)

#define MAX_SEQUENCE_ID                 (0xFFFF)

#define MAC_ADDRESS_LEN                 (6)
#define CORRECTION_FIELD_LEN            (8)
#define CLOCK_IDENTITY_LEN              (8)
/**********************************************************************************************************************
 Global Typedef definitions
 *********************************************************************************************************************/

/* Structure of the ethernet header */
typedef struct st_ethernet_header
{
    uint8_t  destination_address[6];
    uint8_t  source_address[6];
    uint16_t ether_type;
}__attribute__((packed)) st_ethernet_header_t;

/* Structure of the ptp header */
typedef struct st_ptp_header
{
    uint8_t             major_sdoid_message_type;
    uint8_t             minor_version_ptp_version_ptp;
    uint16_t            message_length;
    uint8_t             domain_number;
    uint8_t             minor_sdoid;
    uint16_t            flags;
    int64_t             correction_field;
    uint32_t            message_type_specific;
    st_port_identity_t  source_port_identity;
    uint16_t            sequence_id;
    uint8_t             control_field;
    int8_t              log_message_interval;
}__attribute__((packed)) st_ptp_header_t;

/* The structure of a followUp information TLV */
typedef struct st_follow_up_information_tlv
{
    uint16_t    tlv_type;
    uint16_t    length_field;
    uint8_t     organization_id[3];
    uint8_t     organization_sub_type[3];
    uint32_t    cumulative_scaled_rate_offset;
    uint16_t    gm_time_base_indicator;
    uint8_t     last_gm_phase_change[12];
    uint32_t    scaled_last_gm_freq_change;
}__attribute__((packed)) st_follow_up_information_tlv_t;

/* The strucuture of a path trace TLV */
typedef struct st_path_trace_tlv
{
    uint16_t            tlv_type;
    uint16_t            length_field;
    st_path_sequence_t  path_sequence[255];
}__attribute__((packed)) st_path_trace_tlv_t;

/*The structure of a message interval request tlv carried within a signaling message*/
typedef struct st_message_interval_request_tlv
{
    uint16_t    tlv_type;
    uint16_t    length_field;
    uint8_t     organization_id[3];
    uint8_t     organization_sub_type[3];
    int8_t      log_link_delay_interval;
    int8_t      log_time_sync_interval;
    int8_t      log_announce_interval;
    uint8_t     flags;
    uint16_t    reserved;
}__attribute__((packed)) st_message_interval_request_tlv_t;

/* The strucutre of a gptp capable tlv carried within a signaling message*/
typedef struct st_gptp_capable_tlv
{
    uint16_t    tlv_type;
    uint16_t    length_field;
    uint8_t     organization_id[3];
    uint8_t     organization_sub_type[3];
    int8_t      log_gptp_capable_message_interval;
    uint8_t     flags;
    uint32_t    reserved;
}__attribute__((packed)) st_gptp_capable_tlv_t;

/* The strucutre of a gptp capable message interval request tlv carried within a signaling message*/
typedef struct st_gptp_capable_message_interval_request_tlv
{
    uint16_t    tlv_type;
    uint16_t    length_field;
    uint8_t     organization_id[3];
    uint8_t     organization_sub_type[3];
    int8_t      log_gptp_capable_message_interval;
    uint8_t     reserved[3];
}__attribute__((packed)) st_gptp_capable_message_interval_request_tlv_t;

/* The structure of the sync message */
typedef struct st_sync_message
{
    st_timestamp_t                     origin_timestamp;
    /*st_follow_up_information_tlv_t     follow_up_information_tlv;*/
}__attribute__((packed)) st_sync_message_t;

/* The structure of a followUp message */
typedef struct st_follow_up_message
{
    st_timestamp_t                      precise_origin_timestamp;
    st_follow_up_information_tlv_t      follow_up_information_tlv;
}__attribute__((packed)) st_follow_up_message_t;

typedef struct st_pdelay_request_message
{
    st_timestamp_t                     origin_timestamp;
    /*st_follow_up_information_tlv_t     follow_up_information_tlv;*/
}__attribute__((packed)) st_pdelay_request_message_t;

/* The structure of a PDelay response message */
typedef struct st_pdelay_response_message
{
    st_timestamp_t       request_receipt_timestamp;
    st_port_identity_t   requesting_port_identity;
}__attribute__((packed)) st_pdelay_response_message_t;

/* The structure of a PDelay response follow up message */
typedef struct st_pdelay_response_follow_up_message
{
    st_timestamp_t     response_origin_timestamp;
    st_port_identity_t requesting_port_identity;
}__attribute__((packed)) st_pdelay_response_follow_up_message_t;

/* The structure of a announce message  */
typedef struct st_announce_message
{
    uint8_t             reserved[10];
    uint16_t            current_utc_offset;
    uint8_t             reserved2;
    uint8_t             grandmaster_priority1;
    st_clock_quality_t  grandmaster_clock_quality;
    uint8_t             grandmaster_priority2;
    st_clock_identity_t grandmaster_identity;
    uint16_t            steps_removed;
    uint8_t             time_source;
    st_path_trace_tlv_t path_trace_tlv;
}__attribute__((packed)) st_announce_message_t;

/* The strucute of a signaling message interval request message*/
typedef struct st_interval_request_message
{
    st_port_identity_t                  target_port_identity;
    st_message_interval_request_tlv_t   message_interval_request_tlv;
}__attribute__((packed)) st_interval_request_message_t;

/* The structure of a signaling gptp capable message*/
typedef struct st_signaling_gptp_capable_message
{
    st_port_identity_t      target_port_identity;
    st_gptp_capable_tlv_t   gptp_cpable_tlv;
}__attribute__((packed)) st_gptp_capable_message_t;

/* The structure of a signaling gptp capable message interval request message*/
typedef struct st_signaling_gptp_capable_message_interval_request
{
    st_port_identity_t                              target_port_identity;
    st_gptp_capable_message_interval_request_tlv_t  gptp_message_interval_request_tlv;
}__attribute__((packed)) st_gptp_capable_message_interval_request_t;

/* The strucutre of an synchronization frame */
typedef struct st_sync_frame
{
    st_ethernet_header_t   ethernet_header;
    st_ptp_header_t        ptp_header;
    st_sync_message_t      sync_message;
}__attribute__((packed)) st_sync_frame_t;

/* The strucuture of a followUp frame */
typedef struct st_follow_up_frame
{
    st_ethernet_header_t   ethernet_header;
    st_ptp_header_t        ptp_header;
    st_follow_up_message_t follow_up_message;
}__attribute__((packed)) st_follow_up_frame_t;

/* The strucuture of a PDelay request frame */
typedef struct st_pdelay_request_frame
{
    st_ethernet_header_t        ethernet_header;
    st_ptp_header_t             ptp_header;
    st_pdelay_request_message_t pdelay_request_message;
}__attribute__((packed)) st_pdelay_request_frame_t;

/* The strucuture of a PDelay response frame */
typedef struct st_pdelay_response_frame
{
    st_ethernet_header_t           ethernet_header;
    st_ptp_header_t                ptp_header;
    st_pdelay_response_message_t   pdelay_response_message;
}__attribute__((packed)) st_pdelay_response_frame_t;

/* The strucure of a PDelay response followUp frame */
typedef struct st_pdelay_response_follow_up_frame
{
    st_ethernet_header_t                   ethernet_header;
    st_ptp_header_t                        ptp_header;
    st_pdelay_response_follow_up_message_t pdelay_response_follow_up_message;
}__attribute__((packed)) st_pdelay_response_follow_up_frame_t;

/* The structure of an announce frame */
typedef struct st_announce_frame
{
    st_ethernet_header_t   ethernet_header;
    st_ptp_header_t        ptp_header;
    st_announce_message_t  announce_message;
}__attribute__((packed)) st_announce_frame_t;

/* The structure of a signaling message interval request frame */
typedef struct st_interval_request_frame
{
    st_ethernet_header_t    ethernet_header;
    st_ptp_header_t         ptp_header;
    st_interval_request_message_t interval_request;
}__attribute__((packed)) st_interval_request_frame_t;

/* The structure of a signaling gptp capable frame */
typedef struct st_gptp_capable_frame
{
    st_ethernet_header_t    ethernet_header;
    st_ptp_header_t         ptp_header;
    st_gptp_capable_message_t gptp_capable;
}__attribute__((packed)) st_gptp_capable_frame_t;

typedef struct st_gptp_capable_message_interval_request_frame
{
    st_ethernet_header_t                                    ethernet_header;
    st_ptp_header_t                                         ptp_header;
    st_gptp_capable_message_interval_request_t    gptp_capable_message_interval_request;
}__attribute__((packed)) st_gptp_capable_message_interval_request_frame_t;

/**********************************************************************************************************************
 External global variables
 *********************************************************************************************************************/

/**********************************************************************************************************************
 Exported global functions
 *********************************************************************************************************************/

#endif /*FRAME_FORMAT_H_*/
