/***********************************************************************************************************************
 * File Name    : lwip_shared_ether.h
 * Description  : lwIP low-level netif driver that shares the RMAC/ether instance gPTP already has open on a
 *                given port, instead of opening a second independent ether_on_rmac instance on the same
 *                physical channel (confirmed broken -- see lwip_shared_ether.c).
 **********************************************************************************************************************/
#ifndef LWIP_SHARED_ETHER_H_
#define LWIP_SHARED_ETHER_H_

#include <stdint.h>
#include "lwip/netif.h"

/* netif_add() init function. Set netif->state to a (void *) port number
 * (e.g. (void *)(uintptr_t)1U) BEFORE calling netif_add() -- this function
 * reads it back to know which physical port this netif sends/receives on. */
err_t lwip_shared_ether_init(struct netif *netif);

/* Registers the single process-wide handler with app_ether.c's RX pump
 * (app_ether_set_lwip_handler()) so every non-PTP, non-Joint frame on any
 * port gets demuxed here by port number and delivered to whichever netif (if
 * any) was netif_add()'ed for that port. Call once, after gPTP is up and
 * before any lwip_shared_ether_init()'d netif is expected to receive. Safe
 * to call more than once (idempotent). */
void lwip_shared_ether_hookup(void);

/* The RX handler of the netif of the frame's port; also called by the GM's gateway (lwip_bridge_relay.c). */
void lwip_shared_ether_input(uint8_t *frame, uint16_t len, uint16_t port, uint32_t rx_synced_ns);

/* Where the UDP datagrams addressed to this board come from. Fed with the raw Ethernet frame of every UDP datagram
 * that is for this board (the Slave from lwip_shared_ether_input(), a Bridge from its host emulation). A datagram from
 * the GM's own lwIP (192.168.10.2) is counted apart from every other source (the laptop). */
void     lwip_udp_src_note(const uint8_t * frame, uint16_t len);
uint32_t lwip_udp_src_from_gm(void);
uint32_t lwip_udp_src_from_other(void);
void     lwip_udp_src_last(uint8_t mac[6], uint8_t ip[4]);   /* of the last datagram, all zero before the first */

#endif /* LWIP_SHARED_ETHER_H_ */
