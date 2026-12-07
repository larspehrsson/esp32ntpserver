#pragma once

#include <cstdint>

namespace NTPServer {

// What the server currently advertises to clients, derived from how long ago
// a PPS edge last disciplined the clock.
struct ServingState {
    uint8_t leap;             // 0 = synchronised, 3 = alarm (clock unsynchronised)
    uint8_t stratum;          // 1, or 16 when unsynchronised
    uint32_t root_dispersion; // NTP short format (1/65536 s)
    int64_t holdover_s;       // seconds since the last locked PPS edge (0 when locked)
};

ServingState serving_state();

void task(void *parameter);

} // namespace NTPServer
