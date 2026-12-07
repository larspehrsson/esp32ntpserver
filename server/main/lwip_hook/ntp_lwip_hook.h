#pragma once

// lwIP includes this header through ESP_IDF_LWIP_HOOK_FILENAME (set in
// main/CMakeLists.txt), so it must stay plain C. NTPServer.cpp includes it to
// read the counter.

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct pbuf;
struct netif;

// IPv4 UDP datagrams to port 123 that reached lwIP's IPv4 input, counted before
// lwIP can drop any of them. Written only by the lwIP (tcpip) thread.
extern volatile uint32_t ntp_ip4_arrivals;

// Counts the packet if it is for port 123. Never consumes it (always returns 0).
int ntp_ip4_input_hook(struct pbuf *p, struct netif *inp);

#ifdef __cplusplus
}
#endif

#define LWIP_HOOK_IP4_INPUT(p, inp) ntp_ip4_input_hook((p), (inp))
