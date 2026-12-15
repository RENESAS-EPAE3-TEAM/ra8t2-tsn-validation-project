/***********************************************************************************************************************
 * File Name    : lwip_app_gm.h
 * Description  : GM/end-node traffic SOURCE role -- periodic UDP send on port1, for the "GM sends, Slave
 *                receives" leg of the LwIP feature. New code, no reference project implements a sender.
 **********************************************************************************************************************/
#ifndef LWIP_APP_GM_H
#define LWIP_APP_GM_H

#include "lwip/ip4_addr.h"

#ifndef LWIP_APP_GM_UDP_PORT
#define LWIP_APP_GM_UDP_PORT (5002U)   /* matches LWIP_APP_SERVER_UDP_PORT on the receiver */
#endif

#ifndef LWIP_APP_GM_SEND_PERIOD_MS
#define LWIP_APP_GM_SEND_PERIOD_MS (1000U)
#endif

/* Brings up lwIP on the shared gPTP ether instance for port1 (see
 * lwip_shared_ether.h). Call once at startup, after gPTP is up. */
void lwip_app_gm_init(const ip4_addr_t *local_ip, const ip4_addr_t *netmask, const ip4_addr_t *gw,
                       const ip4_addr_t *dest_ip);

/* Call periodically from the polling loop (main_thread). Sends one UDP
 * datagram to dest_ip:LWIP_APP_GM_UDP_PORT every LWIP_APP_GM_SEND_PERIOD_MS,
 * non-blocking, based on sys_now(). */
void lwip_app_gm_poll(void);
uint32_t lwip_app_gm_sent_count(void);          /* UDP datagrams sent so far */

#endif /* LWIP_APP_GM_H */
