#include "Metrics.h"
#include "SystemState.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "soc/soc_caps.h"
#include <cmath>

#if SOC_TEMP_SENSOR_SUPPORTED
#include "driver/temperature_sensor.h"
#endif

namespace Metrics {

static const char *TAG = "Metrics";

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// Ring of completed minutes plus the minute currently being filled.
static MinuteBucket s_ring[kMinuteBuckets];
static size_t s_ring_head = 0;  // next slot to write
static size_t s_ring_count = 0;
static MinuteBucket s_current;
static bool s_current_valid = false;
static uint64_t s_current_ntp_start = 0;
static uint64_t s_current_dropped_start = 0;
static uint64_t s_current_missed_start = 0;

static GnssSnapshot s_gnss;
static uint32_t s_gps_sync_count = 0;
static int64_t s_last_gps_sync_us = 0;

#if SOC_TEMP_SENSOR_SUPPORTED
static temperature_sensor_handle_t s_tsens = nullptr;
#endif

void setup() {
#if SOC_TEMP_SENSOR_SUPPORTED
    temperature_sensor_config_t cfg = TEMPERATURE_SENSOR_CONFIG_DEFAULT(-10, 80);
    if (temperature_sensor_install(&cfg, &s_tsens) != ESP_OK || temperature_sensor_enable(s_tsens) != ESP_OK) {
        ESP_LOGW(TAG, "Chip temperature sensor unavailable");
        s_tsens = nullptr;
    }
#endif
}

float chip_temperature_c() {
#if SOC_TEMP_SENSOR_SUPPORTED
    float c = NAN;
    if (s_tsens != nullptr && temperature_sensor_get_celsius(s_tsens, &c) == ESP_OK)
        return c;
#endif
    return NAN;
}

void record_pps(int64_t wall_us_at_edge, int32_t phase_error_us, int32_t freq_ppb, bool locked) {
    int64_t sec = wall_us_at_edge / 1000000LL;
    int64_t minute = sec - (sec % 60);
    uint64_t ntp_now = __atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED);
    uint64_t dropped_now = __atomic_load_n(&SystemState::ntp_dropped_count, __ATOMIC_RELAXED);
    uint64_t missed_now = __atomic_load_n(&SystemState::eth_rx_missed_count, __ATOMIC_RELAXED);

    taskENTER_CRITICAL(&s_mux);
    if (!s_current_valid || minute != s_current.minute) {
        // Only close out a minute when time moves forward; a backwards step
        // (resync) just restarts the current bucket.
        if (s_current_valid && minute > s_current.minute) {
            s_current.ntp_requests = static_cast<uint32_t>(ntp_now - s_current_ntp_start);
            s_current.ntp_dropped = static_cast<uint32_t>(dropped_now - s_current_dropped_start);
            s_current.eth_rx_missed = static_cast<uint32_t>(missed_now - s_current_missed_start);
            s_ring[s_ring_head] = s_current;
            s_ring_head = (s_ring_head + 1) % kMinuteBuckets;
            if (s_ring_count < kMinuteBuckets)
                s_ring_count++;
        }
        s_current = MinuteBucket{};
        s_current.minute = minute;
        s_current_ntp_start = ntp_now;
        s_current_dropped_start = dropped_now;
        s_current_missed_start = missed_now;
        s_current_valid = true;
    }
    s_current.total++;
    s_current.freq_sum_ppb += freq_ppb;
    if (locked) {
        if (s_current.locked == 0) {
            s_current.min_us = phase_error_us;
            s_current.max_us = phase_error_us;
        } else {
            if (phase_error_us < s_current.min_us) s_current.min_us = phase_error_us;
            if (phase_error_us > s_current.max_us) s_current.max_us = phase_error_us;
        }
        s_current.locked++;
        s_current.sum_us += phase_error_us;
        s_current.sumsq_us2 += static_cast<uint64_t>(static_cast<int64_t>(phase_error_us) * phase_error_us);
    }
    taskEXIT_CRITICAL(&s_mux);
}

size_t completed_minutes(MinuteBucket *out, size_t max) {
    taskENTER_CRITICAL(&s_mux);
    size_t n = s_ring_count < max ? s_ring_count : max;
    size_t start = (s_ring_head + kMinuteBuckets - n) % kMinuteBuckets;
    for (size_t i = 0; i < n; ++i)
        out[i] = s_ring[(start + i) % kMinuteBuckets];
    taskEXIT_CRITICAL(&s_mux);
    return n;
}

void set_gnss(const GnssSnapshot &snapshot) {
    taskENTER_CRITICAL(&s_mux);
    s_gnss = snapshot;
    taskEXIT_CRITICAL(&s_mux);
    // The NTP server only advertises stratum 1 while a fix is current.
    if (snapshot.valid && snapshot.fix_ok)
        __atomic_store_n(&SystemState::last_gnss_fix_ok_mono_us, snapshot.updated_us, __ATOMIC_RELAXED);
}

GnssSnapshot get_gnss() {
    taskENTER_CRITICAL(&s_mux);
    GnssSnapshot g = s_gnss;
    taskEXIT_CRITICAL(&s_mux);
    return g;
}

void note_gps_sync() {
    taskENTER_CRITICAL(&s_mux);
    s_gps_sync_count++;
    s_last_gps_sync_us = esp_timer_get_time();
    taskEXIT_CRITICAL(&s_mux);
}

uint32_t gps_sync_count() {
    taskENTER_CRITICAL(&s_mux);
    uint32_t n = s_gps_sync_count;
    taskEXIT_CRITICAL(&s_mux);
    return n;
}

int64_t last_gps_sync_us() {
    taskENTER_CRITICAL(&s_mux);
    int64_t t = s_last_gps_sync_us;
    taskEXIT_CRITICAL(&s_mux);
    return t;
}

} // namespace Metrics
