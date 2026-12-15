/***********************************************************************************************************************
 * File Name    : lwip_app_gm.c
 * Description  : GM/end-node traffic SOURCE role -- see lwip_app_gm.h.
 **********************************************************************************************************************/
#include "lwip_app_gm.h"

#include <string.h>
#include <stdio.h>
#include "SEGGER_RTT/SEGGER_RTT.h"

#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/udp.h"
#include "lwip/sys.h"
#include "netif/ethernet.h"
#include "lwip_shared_ether.h"
#include "log_format.h"

#define LWIP_APP_GM_PORT_NUMBER (1U)   /* GM/Slave only use port1, per spec */

static struct netif    s_netif;
static struct udp_pcb *s_udp_pcb;
static ip4_addr_t      s_dest_ip;
static uint32_t         s_last_send_ms;
static uint32_t         s_seq;

void lwip_app_gm_init(const ip4_addr_t *local_ip, const ip4_addr_t *netmask, const ip4_addr_t *gw,
                       const ip4_addr_t *dest_ip)
{
    lwip_init();

    s_dest_ip = *dest_ip;

    /* netif_add()'s own "state" parameter (5th arg) overwrites netif->state
     * -- pass the port number there directly instead of NULL, otherwise it
     * clobbers back to 0 right before lwip_shared_ether_init() runs. */
    netif_add(&s_netif, local_ip, netmask, gw,
              (void *) (uintptr_t) LWIP_APP_GM_PORT_NUMBER,
              lwip_shared_ether_init, ethernet_input);
    netif_set_default(&s_netif);
    netif_set_up(&s_netif);

    lwip_shared_ether_hookup();

    s_udp_pcb = udp_new();
    udp_bind(s_udp_pcb, IP_ADDR_ANY, 0);

    s_last_send_ms = sys_now();

    SEGGER_RTT_printf(0, "lwIP: GM sender up on port%u, sending to %s:%u every %ums\r\n",
                       LWIP_APP_GM_PORT_NUMBER, ip4addr_ntoa(dest_ip), LWIP_APP_GM_UDP_PORT,
                       LWIP_APP_GM_SEND_PERIOD_MS);
}

void lwip_app_gm_poll(void)
{
    uint32_t now_ms = sys_now();

    if ((now_ms - s_last_send_ms) < LWIP_APP_GM_SEND_PERIOD_MS)
    {
        return;
    }
    s_last_send_ms = now_ms;

    char payload[32];
    int  len = snprintf(payload, sizeof(payload), "gm-seq=%lu", (unsigned long) s_seq++);

    struct pbuf *p = pbuf_alloc(PBUF_TRANSPORT, (u16_t) len, PBUF_RAM);
    if (NULL == p)
    {
        return;
    }
    memcpy(p->payload, payload, (size_t) len);

    udp_sendto(s_udp_pcb, p, &s_dest_ip, LWIP_APP_GM_UDP_PORT);
    pbuf_free(p);
}

uint32_t lwip_app_gm_sent_count(void)
{
    return s_seq;
}
