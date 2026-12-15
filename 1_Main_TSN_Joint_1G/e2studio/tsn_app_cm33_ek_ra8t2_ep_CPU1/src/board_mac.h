/***********************************************************************************************************************
 * File Name    : board_mac.h
 * Description  : Derive a per-board unique MAC address from the RA8T2's factory UID.
 *
 *   One firmware image, many boards, no per-board MAC to hand-edit: instead
 *   of baking a fixed MAC into the Configurator's "Ethernet on RMAC" property
 *   (which means a separate project/build per board), this reads the chip's
 *   factory-programmed 128-bit unique ID (R_BSP_UniqueIdGet(), bsp_common.h --
 *   no extra FSP stack needed) and derives a locally-administered MAC from it.
 *   Every board gets a distinct, stable-across-reboots MAC "for free".
 **********************************************************************************************************************/
/***********************************************************************************************************************
 * Copyright (c) 2023 - 2026 Renesas Electronics Corporation and/or its affiliates
 * SPDX-License-Identifier: BSD-3-Clause
 **********************************************************************************************************************/
#ifndef BOARD_MAC_H
#define BOARD_MAC_H

#include <stdint.h>

/** Writes a 6-byte locally-administered, unicast MAC address (a hash of all 16
 *  bytes of this chip's unique ID) into p_mac_out[0..5]. `port_index` (0 or 1)
 *  sets bit 0 of byte[1], so the two ports of the SAME board differ from each
 *  other, and no port 1 MAC can equal another board's port 0 MAC. */
void board_mac_derive(uint8_t p_mac_out[6], uint8_t port_index);

#endif /* BOARD_MAC_H */
