#pragma once

#include <cstdint>

namespace AppNetworkManager {

void setup_ethernet();
void setup_mqtt();

// Frames the Ethernet controller discarded since the previous call (all traffic):
// no free receive DMA buffer, or an RX FIFO overflow. 0 before Ethernet starts.
// Clears the hardware counter, so call it from one place only (NTPServer).
uint32_t take_eth_rx_missed();

} // namespace AppNetworkManager
