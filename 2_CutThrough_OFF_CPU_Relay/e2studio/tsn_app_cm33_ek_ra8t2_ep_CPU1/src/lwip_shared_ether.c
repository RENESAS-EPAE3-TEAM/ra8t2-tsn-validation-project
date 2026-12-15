/***********************************************************************************************************************
 * File Name    : lwip_shared_ether.c
 * Description  : lwIP low-level netif driver that shares the RMAC/ether instance gPTP already has open,
 *                instead of opening a second independent ether_on_rmac instance on the same physical channel.
 *
 *                Ported from tsn_bridge_1_mck_ra8t2_ep/src/lwip_shared_ether.c and generalized to more than
 *                one port/netif: the reference hardcoded SHARED_ETHER_PORT_NUMBER=0 and never actually wired
 *                up RX (lwip_shared_ether_hookup() there was a commented-out no-op, and no real EtherType
 *                classification existed yet). This project's hw_adapt.c/.h were modified 2026-09-18 to add a
 *                first EtherType-demux hook inside gptp_recv_func() itself, then 2026-09-24 to move that
 *                classification out of hw_adapt.c entirely and into app_ether.c's RX pump -- see the comment
 *                in hw_adapt.h for why it's safe (non-PTP frames still never reach any 8021AS message-ID
 *                switch, including the previously-unprotected Pdelay path).
 *
 *                Opening a second ether_on_rmac driver instance on the same RMAC channel gPTP already uses
 *                was tried in the reference project and confirmed broken by testing: R_RMAC_Open() only
 *                checks its own control block's "open" flag, not whether the physical channel is already in
 *                use by another instance, so the second Open() silently reconfigures the same hardware
 *                registers (MAC address filter, descriptor state) out from under the first. This file avoids
 *                that entirely: no second Open() call, ever. TX goes through app_ether_tx() (app_ether.c),
 *                which writes straight through the same gPTP-owned ether_instance_t with
 *                R_RMAC_WriteWithIpv(), IPV 1 (ESWM Q1) -- gPTP's own send_frame() and the per-port
 *                TX-timestamp state machine it drives are never touched by lwIP traffic. RX is fed by
 *                app_ether.c's RX pump, which classifies every received frame by EtherType and forwards
 *                anything that isn't PTP (0x88F7) or a Joint EtherType to lwip_shared_ether_input() below.
 *
 *                Up to NUMBER_OF_ETHERNET_PORTS netifs can be registered (one per physical port), each bound
 *                to its port number via netif->state (set by the caller before netif_add()).
 **********************************************************************************************************************/

#include <string.h>
#include "bsp_api.h"
#include "lwip/netif.h"
#include "lwip/pbuf.h"
#include "lwip/etharp.h"
#include "app_ether.h"
#include "device_properties.h"
#include "lwip_shared_ether.h"

/* Non-static, defined in ra_gen/gptp_task.c (external linkage, same pattern
 * gptp_gm_ep.c already uses for these exact symbols). Each port has its own
 * MAC derived by board_mac_derive() -- get_src_mac_address() (hw_adapt.c)
 * returns a single global identity MAC instead (== port0's, set once from
 * the ESWM config's p_mac_address at gptp_initialize() time), which is only
 * correct for port0. Using it for a port1 netif was a real bug: it made the
 * port1 netif advertise the WRONG source MAC, so a peer's ARP reply (sent
 * back to that wrong address) never matched port1's actual RMAC1 station
 * address filter (promiscuous is disabled on port1 -- see configuration.xml)
 * and got silently dropped by hardware. Confirmed by testing: GM<->Slave
 * direct link (no Bridge) never completed even a single ARP handshake, only
 * ARP broadcasts (dest-address-independent) got through. */
extern uint8_t g_ether0_mac_address[6];
extern uint8_t g_ether1_mac_address[6];

static struct netif * s_netif_by_port[NUMBER_OF_ETHERNET_PORTS] = {0};
static bool           s_hooked_up = false;

static uint8_t * port_mac_address(uint16_t port)
{
    return (1U == port) ? g_ether1_mac_address : g_ether0_mac_address;
}

static uint16_t netif_port_number(struct netif * netif)
{
    return (uint16_t) (uintptr_t) netif->state;
}

static err_t lwip_shared_ether_linkoutput(struct netif *netif, struct pbuf *p)
{
    static uint8_t s_txbuf[1514];
    uint16_t       len = 0;

    for (struct pbuf *q = p; (NULL != q) && (len < sizeof(s_txbuf)); q = q->next)
    {
        uint16_t copy_len = q->len;
        if ((len + copy_len) > sizeof(s_txbuf))
        {
            copy_len = (uint16_t) (sizeof(s_txbuf) - len);
        }
        memcpy(&s_txbuf[len], q->payload, copy_len);
        len = (uint16_t) (len + copy_len);
    }

    /* app_ether_tx() writes straight through R_RMAC_WriteWithIpv() with IPV 1
     * (ESWM Q1) -- it never touches send_frame() or the per-port TX-timestamp
     * state machine that function drives for PTP frames, regardless of
     * whatever byte happens to sit at the PTP message-id offset inside this
     * IP/TCP/UDP payload. */
    (void) app_ether_tx(netif_port_number(netif), s_txbuf, len, APP_ETHER_CLASS_LWIP);

    return ERR_OK;
}

/* netif_add() init callback. Caller must set netif->state to the target port
 * number (cast to void *) before calling netif_add(). Does not open any
 * driver -- reuses gPTP's already-open RMAC channel for that port. */
err_t lwip_shared_ether_init(struct netif *netif)
{
    uint16_t port = netif_port_number(netif);

    netif->linkoutput = lwip_shared_ether_linkoutput;
    netif->output     = etharp_output;
    netif->mtu        = 1500;
    netif->flags      = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_LINK_UP;

    netif->hwaddr_len = 6;
    memcpy(netif->hwaddr, port_mac_address(port), 6);

    netif->name[0] = 'e';
    netif->name[1] = 'n';

    if (port < NUMBER_OF_ETHERNET_PORTS)
    {
        s_netif_by_port[port] = netif;
    }

    return ERR_OK;
}

/* ---- UDP source tracking (lwip_shared_ether.h). DTCM, not .bss: see the s_channel block comment in joint_feature.c. */
#define LWIP_GM_IP_LAST_BYTE   (2U)     /* the GM's lwIP address is 192.168.10.2 (main_thread_entry.c) */

static uint32_t s_src_from_gm    BSP_PLACE_IN_SECTION(".stcm");
static uint32_t s_src_from_other  BSP_PLACE_IN_SECTION(".stcm");
static uint8_t  s_src_last_mac[6] BSP_PLACE_IN_SECTION(".stcm");
static uint8_t  s_src_last_ip[4]  BSP_PLACE_IN_SECTION(".stcm");

void lwip_udp_src_note(const uint8_t * frame, uint16_t len)
{
    if (len < 34U) { return; }

    memcpy(s_src_last_mac, &frame[6], 6U);
    memcpy(s_src_last_ip, &frame[26], 4U);
    if ((192U == frame[26]) && (168U == frame[27]) && (10U == frame[28]) && (LWIP_GM_IP_LAST_BYTE == frame[29]))
    {
        s_src_from_gm++;
    }
    else
    {
        s_src_from_other++;
    }
}

uint32_t lwip_udp_src_from_gm(void)    { return s_src_from_gm; }
uint32_t lwip_udp_src_from_other(void) { return s_src_from_other; }

void lwip_udp_src_last(uint8_t mac[6], uint8_t ip[4])
{
    memcpy(mac, s_src_last_mac, 6U);
    memcpy(ip, s_src_last_ip, 4U);
}

/* Called by app_ether.c's RX pump for every received frame whose EtherType is
 * neither PTP nor a Joint EtherType.
 *
 * rx_synced_ns is the hardware reception instant, unused here: lwIP's stack has
 * nowhere to carry it, and the arrival phase of this traffic is already binned
 * by app_ether.c's slot counters. */
void lwip_shared_ether_input(uint8_t *frame, uint16_t len, uint16_t port, uint32_t rx_synced_ns)
{
    FSP_PARAMETER_NOT_USED(rx_synced_ns);

    if ((port >= NUMBER_OF_ETHERNET_PORTS) || (NULL == s_netif_by_port[port]))
    {
        return;
    }

    struct netif *target = s_netif_by_port[port];

    /* IPv4 / UDP / addressed to this netif: remember who sent it (the Slave's UDP sink counts these). */
    if ((len >= 42U) && (0x08U == frame[12]) && (0x00U == frame[13]) && (17U == frame[23]) &&
        (0 == memcmp(&frame[30], &netif_ip4_addr(target)->addr, 4U)))
    {
        lwip_udp_src_note(frame, len);
    }

    struct pbuf *p = pbuf_alloc(PBUF_RAW, len, PBUF_POOL);
    if (NULL == p)
    {
        return;
    }

    pbuf_take(p, frame, len);

    if (ERR_OK != target->input(p, target))
    {
        pbuf_free(p);
    }
}

void lwip_shared_ether_hookup(void)
{
    if (s_hooked_up)
    {
        return;
    }

    /* Through app_ether.c's RX pump rather than hw_adapt.c directly: it
     * classifies every frame itself and only reaches this handler for
     * whatever is neither PTP nor a Joint EtherType (see app_ether.h). */
    app_ether_set_lwip_handler(lwip_shared_ether_input);
    s_hooked_up = true;
}
