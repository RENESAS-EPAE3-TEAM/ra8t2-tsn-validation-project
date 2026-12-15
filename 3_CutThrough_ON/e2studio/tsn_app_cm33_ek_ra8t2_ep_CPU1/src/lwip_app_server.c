/***********************************************************************************************************************
 * File Name    : lwip_app_server.c
 * Description  : Traffic SINK -- Slave end-node role, see lwip_app_server.h.
 **********************************************************************************************************************/
#include "lwip_app_server.h"

#include "fsp_common_api.h"
#include "SEGGER_RTT/SEGGER_RTT.h"
#include "log_format.h"

#include "lwip/init.h"
#include "lwip/netif.h"
#include "lwip/tcp.h"
#include "lwip/udp.h"
#include "lwip/apps/lwiperf.h"
#include "netif/ethernet.h"
#include "lwip_shared_ether.h"

#define LWIP_APP_SERVER_PORT_NUMBER (1U)   /* GM/Slave only use port1, per spec */

static struct netif s_netif;

static volatile uint32_t s_udp_rx_packets;

static void lwiperf_report_cb(void *arg, enum lwiperf_report_type report_type,
                               const ip_addr_t *local_addr, u16_t local_port,
                               const ip_addr_t *remote_addr, u16_t remote_port,
                               u32_t bytes_transferred, u32_t ms_duration, u32_t bandwidth_kbitpsec)
{
    FSP_PARAMETER_NOT_USED(arg);
    FSP_PARAMETER_NOT_USED(report_type);
    FSP_PARAMETER_NOT_USED(local_addr);
    FSP_PARAMETER_NOT_USED(local_port);
    FSP_PARAMETER_NOT_USED(remote_addr);
    FSP_PARAMETER_NOT_USED(remote_port);

    SEGGER_RTT_printf(0, LOG_BANNER "[iperf-tcp] %u bytes in %u ms = %u kbit/s\r\n",
                       bytes_transferred, ms_duration, bandwidth_kbitpsec);
}

static void udp_sink_recv(void *arg, struct udp_pcb *pcb, struct pbuf *p,
                           const ip_addr_t *addr, u16_t port)
{
    FSP_PARAMETER_NOT_USED(arg);
    FSP_PARAMETER_NOT_USED(pcb);
    FSP_PARAMETER_NOT_USED(addr);
    FSP_PARAMETER_NOT_USED(port);

    if (NULL == p)
    {
        return;
    }

    s_udp_rx_packets++;
    pbuf_free(p);
}

void lwip_app_server_init(const ip4_addr_t *local_ip, const ip4_addr_t *netmask, const ip4_addr_t *gw)
{
    lwip_init();

    /* netif_add()'s own "state" parameter (5th arg) overwrites netif->state
     * -- pass the port number there directly instead of NULL, otherwise it
     * clobbers back to 0 right before lwip_shared_ether_init() runs. */
    netif_add(&s_netif, local_ip, netmask, gw,
              (void *) (uintptr_t) LWIP_APP_SERVER_PORT_NUMBER,
              lwip_shared_ether_init, ethernet_input);
    netif_set_default(&s_netif);
    netif_set_up(&s_netif);

    lwip_shared_ether_hookup();

    lwiperf_start_tcp_server_default(lwiperf_report_cb, NULL);

    struct udp_pcb *udp_pcb = udp_new();
    udp_bind(udp_pcb, IP_ADDR_ANY, LWIP_APP_SERVER_UDP_PORT);
    udp_recv(udp_pcb, udp_sink_recv, NULL);

    SEGGER_RTT_printf(0, "lwIP: Slave receiver up on port%u, iperf TCP sink :%u, UDP sink :%u\r\n",
                       LWIP_APP_SERVER_PORT_NUMBER, LWIPERF_TCP_PORT_DEFAULT, LWIP_APP_SERVER_UDP_PORT);
}

void lwip_app_server_print_stats(void)
{
    SEGGER_RTT_printf(0, LOG_BANNER "[LwIP] NRT Frames\r\n");
    SEGGER_RTT_printf(0, "port%u rx: %u packets\r\n",
                       LWIP_APP_SERVER_PORT_NUMBER, s_udp_rx_packets);
    SEGGER_RTT_printf(0, LOG_BANNER_END);
}

uint32_t lwip_app_server_rx_count(void)
{
    return s_udp_rx_packets;
}
