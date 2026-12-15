/***********************************************************************************************************************
 * File Name    : lwip_app_server.h
 * Description  : Traffic SINK -- Slave end-node role. GM sends on port1 (lwip_app_gm.c), this is the
 *                matching receiver, also on port1 (per spec: "GM va Slave chi xai port 1"). Ported from
 *                tsn_bridge_1_mck_ra8t2_ep/src/lwip_app_server.h (there used on port0 for a Bridge sink
 *                role); depends only on lwip_shared_ether.h/.c and lwiperf.c.
 **********************************************************************************************************************/
#ifndef LWIP_APP_SERVER_H
#define LWIP_APP_SERVER_H

#include "lwip/ip4_addr.h"

/* UDP sink port -- must match LWIP_APP_GM_UDP_PORT in lwip_app_gm.h. */
#ifndef LWIP_APP_SERVER_UDP_PORT
#define LWIP_APP_SERVER_UDP_PORT (5002U)
#endif

/* Bring up lwIP on the shared gPTP ether instance (port1, see
 * lwip_shared_ether.h), start a standard iperf2-compatible TCP server
 * (lwiperf.c, port 5001) and a UDP sink (LWIP_APP_SERVER_UDP_PORT). Call
 * once at startup, after gPTP is up. */
void lwip_app_server_init(const ip4_addr_t *local_ip, const ip4_addr_t *netmask,
                           const ip4_addr_t *gw);

/* Call periodically (e.g. every few seconds) to print live rx throughput
 * ("[traffic-tcp]"/"[traffic-udp] ... kbps") over SEGGER RTT. */
void lwip_app_server_print_stats(void);
uint32_t lwip_app_server_rx_count(void);         /* UDP datagrams received so far */

#endif /* LWIP_APP_SERVER_H */
