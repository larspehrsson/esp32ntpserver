#pragma once

// Per-minute timing statistics and a GNSS snapshot, exposed (read-only) at
// /api/metrics for an external collector such as the public dashboard in
// ../dashboard. The device itself keeps only the last hour of minutes;
// long-term history lives in the collector's database.

#include <cstddef>
#include <cstdint>

namespace Metrics {

static constexpr size_t kMinuteBuckets = 60;

struct MinuteBucket {
    int64_t minute = 0;        // UTC epoch seconds at the start of the minute
    uint16_t total = 0;        // PPS edges evaluated in this minute
    uint16_t locked = 0;       // edges counted as locked (see record_pps)
    int64_t sum_us = 0;        // locked edges only
    uint64_t sumsq_us2 = 0;    // locked edges only
    int32_t min_us = 0;        // locked edges only
    int32_t max_us = 0;        // locked edges only
    int64_t freq_sum_ppb = 0;  // all evaluated edges
    uint32_t ntp_requests = 0; // NTP replies sent during this minute
    uint32_t ntp_dropped = 0;  // NTP requests dropped in the network stack (socket queue full)
    uint32_t eth_rx_missed = 0; // frames the Ethernet controller discarded (all traffic)
};

// Receiver status from UBX NAV-PVT, or from NMEA GGA/GSA/GSV in fallback mode.
// Fields a source doesn't report are -1. Position is never captured.
struct GnssSnapshot {
    bool valid = false;         // false until the first successful poll
    bool from_nmea = false;
    uint8_t fix_type = 0;       // 0 none, 2 2D, 3 3D, 5 time-only ...
    bool fix_ok = false;
    int16_t sats_used = -1;
    int16_t sats_in_view = -1;  // NMEA only (GSV)
    int32_t pdop_x100 = -1;
    int32_t hdop_x100 = -1;     // NMEA only (GGA/GSA)
    int64_t t_acc_ns = -1;      // UBX only: receiver's UTC time-accuracy estimate
    int8_t time_resolved = -1;  // UBX only: 0/1
    int64_t updated_us = 0;     // esp_timer time of the snapshot
};

void setup();

// Called from the PPS discipline task once per evaluated PPS edge.
void record_pps(int64_t wall_us_at_edge, int32_t phase_error_us, int32_t freq_ppb, bool locked);

// Called from the GPS task (the only task allowed to touch the receiver).
void set_gnss(const GnssSnapshot &snapshot);
GnssSnapshot get_gnss();

// Called from the GPS task after every successful resync.
void note_gps_sync();
uint32_t gps_sync_count();
int64_t last_gps_sync_us();

// Copies completed minutes (oldest first). Returns the number copied.
size_t completed_minutes(MinuteBucket *out, size_t max);

// Chip temperature in degC, or NAN if unavailable.
float chip_temperature_c();

} // namespace Metrics
