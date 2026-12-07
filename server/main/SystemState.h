#pragma once

#include <cstdint>
#include <sys/time.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_http_server.h"
#include "ESP32TimeServerSettings.h"

namespace SystemState {

// Constants
static constexpr EventBits_t ETH_CONNECTED_BIT = BIT0;
static constexpr EventBits_t ETH_GOT_IP_BIT = BIT1;
static constexpr uint32_t PPS_WAIT_TIMEOUT_MS = 20000UL;

// Mutexes & Semaphores
extern SemaphoreHandle_t time_mutex;
extern SemaphoreHandle_t pps_semaphore;
extern SemaphoreHandle_t pps_discipline_semaphore;
extern SemaphoreHandle_t ota_mutex;
extern SemaphoreHandle_t lcd_mutex;
extern SemaphoreHandle_t log_mutex;
extern EventGroupHandle_t net_event_group;

// Network related
extern char ip_address[16];

// OTA related
extern bool ota_in_progress;
extern bool ota_failed;
extern bool ota_success;
extern int ota_progress_percent;
extern int64_t ota_failure_display_until_us;
extern int64_t ota_reboot_at_us;
extern char ota_error_reason[lcdColumns + 1];

// Time related state
extern volatile bool safe_guard_tripped;
extern volatile bool time_setting_in_progress;
extern volatile bool time_has_been_set;
extern uint64_t ntp_reference_time_64;
extern bool ntp_reference_valid;

// Stats
extern volatile uint64_t ntp_request_count; // 64-bit: ~41 M/day would wrap 32 bits in ~100 days
extern volatile uint32_t ntp_requests_per_minute;
// NTP traffic accounting since boot (see NTPServer.cpp). ntp_request_count above
// counts replies sent.
extern volatile uint64_t ntp_read_count;        // datagrams the NTP task read from its socket
extern volatile uint64_t ntp_ignored_count;     // read, but not an NTP client request
extern volatile uint64_t ntp_send_failed_count; // replies that sendto() rejected
extern volatile uint64_t ntp_arrived_count;     // datagrams to port 123 that reached lwIP's IPv4 input
extern volatile uint64_t ntp_dropped_count;     // arrived but never read: lwIP dropped them (socket queue full)
extern volatile uint64_t eth_rx_missed_count;   // frames the Ethernet controller discarded (all traffic)
extern volatile int32_t last_phase_error_us;
extern volatile int32_t last_raw_phase_error_us;
extern volatile int32_t freq_correction_ppb;
extern volatile uint32_t pps_correction_count;
extern volatile bool phase_error_valid;
extern volatile int64_t pps_edge_us;
extern volatile int32_t last_pps_latency_us;
extern volatile int32_t last_pps_raw_tvusec;

// PPS & Drift
// The time reference: UTC (wall_us) at a PPS edge (mono_us, esp_timer us), plus the
// oscillator frequency correction. Always read and written as a whole through these
// functions: two tasks write it and several read it, and a reader that saw a new
// mono_us with an old wall_us would be a second off.
struct TimeReference {
    int64_t mono_us;
    int64_t wall_us;
    int32_t freq_ppb;
};
TimeReference load_time_reference();
void store_time_reference(int64_t mono_us, int64_t wall_us);
extern volatile bool ref_valid;
extern volatile bool pps_discipline_active;
// Last PPS edge that disciplined the clock (esp_timer us / UTC epoch us); 0 = none yet.
extern volatile int64_t last_locked_edge_mono_us;
extern volatile int64_t last_locked_edge_wall_us;
// esp_timer us when the receiver last reported a valid fix; 0 = never.
extern volatile int64_t last_gnss_fix_ok_mono_us;

// GPS related
extern uint32_t detected_gps_baud;
extern bool use_nmea_fallback;

// Functions
void create_mutexes_and_semaphores();
bool initialize_nvs_storage();
void setup_NVM_storage();
void load_freq_correction_from_nvs();
bool save_freq_correction_to_nvs(int32_t ppb);

} // namespace SystemState
