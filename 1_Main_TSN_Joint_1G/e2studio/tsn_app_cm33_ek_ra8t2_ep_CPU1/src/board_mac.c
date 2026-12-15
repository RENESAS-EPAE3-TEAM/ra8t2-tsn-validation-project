/***********************************************************************************************************************
 * File Name    : board_mac.c
 * Description  : Derive a per-board unique MAC address from the RA8T2's factory UID.
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#include "board_mac.h"
#include "bsp_api.h"

void board_mac_derive(uint8_t p_mac_out[6], uint8_t port_index)
{
    bsp_unique_id_t const * p_uid = R_BSP_UniqueIdGet();

    /* The 16-byte factory UID is unique per chip, but its LAST bytes are not: on the boards measured on
     * 2026-09-30 bytes 12..15 were identical everywhere (C9:30:54:54) and only byte 11 differed, so a MAC
     * built from the last five bytes had just 256 values. Two boards then shared a MAC and, since the gPTP
     * clock identity is built from the port 0 MAC, also a clock identity; bmca.c drops any Announce whose
     * path trace contains the receiver's own identity, which split an 8-board chain in two.
     *
     * So every UID byte goes into a 64-bit FNV-1a hash and the MAC is taken from that:
     *   byte 0     0x02: locally administered, unicast
     *   byte 1     hash bits, bit 0 = port_index -- ports 0 and 1 of one board differ only in that bit, and
     *              a port 1 MAC can never equal another board's port 0 MAC (the old XOR scheme could)
     *   bytes 2-5  hash bits
     * Same UID gives the same MAC on every boot; different UIDs collide only with probability about 2^-39. */
    uint64_t hash = 0xCBF29CE484222325ULL;               /* FNV-1a 64-bit offset basis */
    for (uint32_t i = 0U; i < sizeof(p_uid->unique_id_bytes); i++)
    {
        hash ^= (uint64_t) p_uid->unique_id_bytes[i];
        hash *= 0x100000001B3ULL;                        /* FNV-1a 64-bit prime */
    }

    p_mac_out[0] = 0x02;
    p_mac_out[1] = (uint8_t) ((uint8_t) (hash >> 32) & 0xFEU) | (uint8_t) (port_index & 0x01U);
    p_mac_out[2] = (uint8_t) (hash >> 24);
    p_mac_out[3] = (uint8_t) (hash >> 16);
    p_mac_out[4] = (uint8_t) (hash >> 8);
    p_mac_out[5] = (uint8_t) hash;
}
