#include "ntp_lwip_hook.h"

#include "lwip/def.h"
#include "lwip/pbuf.h"
#include "lwip/prot/ip.h"
#include "lwip/prot/ip4.h"

volatile uint32_t ntp_ip4_arrivals = 0;

int ntp_ip4_input_hook(struct pbuf *p, struct netif *inp)
{
    (void)inp;
    // lwIP has checked the IP version but nothing else yet.
    if (p == NULL || p->len < IP_HLEN)
        return 0;
    const struct ip_hdr *iph = (const struct ip_hdr *)p->payload;
    if (IPH_PROTO(iph) != IP_PROTO_UDP)
        return 0;
    if ((lwip_ntohs(IPH_OFFSET(iph)) & IP_OFFMASK) != 0)
        return 0; // a later fragment has no UDP header
    u16_t hlen = IPH_HL_BYTES(iph);
    if (hlen < IP_HLEN || p->len < (u16_t)(hlen + 4))
        return 0;
    const u8_t *udp = (const u8_t *)p->payload + hlen;
    if (udp[2] == 0 && udp[3] == 123) // destination port, network byte order
        ntp_ip4_arrivals++;
    return 0;
}
