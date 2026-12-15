/***********************************************************************************************************************
 * File Name    : lwip_bridge_relay.h
 * Description  : Bridge role -- raw L2 frame relay, port0 (receive) -> port1 (transmit), for non-PTP traffic.
 *                No lwIP netif/stack involved: matches the user's own spec, "y het cach dang transfer gptp
 *                frame" (exactly like the existing gPTP frame relay mechanism) -- a Bridge does not need IP
 *                addressing to move frames between its two ports, only the same raw send_frame()/EtherType-
 *                demux plumbing gPTP itself already uses.
 **********************************************************************************************************************/
#ifndef LWIP_BRIDGE_RELAY_H_
#define LWIP_BRIDGE_RELAY_H_

#include <stdint.h>
#include <stdbool.h>

/* Registers the relay handler with app_ether.c's RX pump
 * (app_ether_set_lwip_handler()): every non-PTP, non-Joint frame received on
 * port0 is retransmitted unmodified on port1. Frames on any other port are
 * ignored. Call once, after gPTP is up. */
void lwip_bridge_relay_init(void);

/* Call periodically (e.g. every few seconds) to print, for each port, how
 * many frames/bytes were received there and forwarded to the other port --
 * same style as lwip_app_server_print_stats(), so it's visible this Bridge
 * is actually receiving traffic (not just guessing it relays). */
void lwip_bridge_relay_print_stats(void);
uint32_t lwip_bridge_relay_count(uint8_t direction);   /* frames relayed from port 0 (0) or port 1 (1) */

/* Non-real-time gateway for a laptop (iperf) plugged into the GM's port 0.
 *  - GM: lwip_gm_gateway_init() relays port0 <-> port1 (frames for the GM itself still reach its own lwIP).
 *  - Bridge: a tiny host on 192.168.10.(10 + Joint slot): answers ARP for that address and counts the UDP datagrams
 *    sent to it (iperf2 or iperf3 sequence numbers give the number lost). Everything else is relayed as before. */
/* Frames of the laptop's traffic are NOT sent from the RX pump: the handlers copy them into a bounded queue (a full queue
 * drops the frame) and a task of the lowest priority sends them, outside the part of the cycle the real-time traffic
 * uses. lwip_nrt_dropped(): frames dropped for lack of room; lwip_nrt_peak(): the most queued at once. */
uint32_t lwip_nrt_dropped(void);
/* Ingress policer: at most this many laptop frames per second are let into the queue (a burst of a few frames is
 * allowed); the rest are discarded and counted by lwip_nrt_policed(). The real-time traffic is protected from whatever the
 * laptop sends. Default LWIP_NRT_DEFAULT_PPS; "nrt <pps>" on the console changes it at run time (0 = no limit). */
#define LWIP_NRT_DEFAULT_PPS  (30U)
void     lwip_nrt_set_rate(uint32_t pps);
uint32_t lwip_nrt_get_rate(void);
uint32_t lwip_nrt_policed(void);
uint32_t lwip_nrt_peak(void);
void     lwip_gm_gateway_init(void);
uint32_t lwip_gm_gateway_count(uint8_t direction);     /* frames relayed laptop -> chain (0), chain -> laptop (1) */
bool     lwip_nrt_host_ip(uint8_t ip[4]);              /* this Bridge's address; false until it has a Joint slot */
uint32_t lwip_nrt_host_udp_rx(void);
uint32_t lwip_nrt_host_udp_lost(void);

#endif /* LWIP_BRIDGE_RELAY_H_ */
