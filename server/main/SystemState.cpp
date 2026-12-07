#include "SystemState.h"
#include <cstring>
#include "esp_log.h"
#include "esp_system.h"
#include "nvs.h"
#include "nvs_flash.h"

namespace SystemState {

static const char *TAG = "SystemState";
static constexpr char FREQ_NVS_NAMESPACE[] = "freq_state";
static constexpr char FREQ_NVS_KEY_PPB[]   = "freq_ppb";

SemaphoreHandle_t time_mutex = nullptr;
SemaphoreHandle_t pps_semaphore = nullptr;
SemaphoreHandle_t pps_discipline_semaphore = nullptr;
SemaphoreHandle_t ota_mutex = nullptr;
SemaphoreHandle_t lcd_mutex = nullptr;
SemaphoreHandle_t log_mutex = nullptr;
EventGroupHandle_t net_event_group = nullptr;

char ip_address[16] = "";

bool ota_in_progress = false;
bool ota_failed = false;
bool ota_success = false;
int ota_progress_percent = -1;
int64_t ota_failure_display_until_us = 0;
int64_t ota_reboot_at_us = 0;
char ota_error_reason[lcdColumns + 1] = "";

volatile bool safe_guard_tripped = false;
volatile bool time_setting_in_progress = false;
volatile bool time_has_been_set = false;
uint64_t ntp_reference_time_64 = 0;
bool ntp_reference_valid = false;

volatile uint64_t ntp_request_count = 0;
volatile uint32_t ntp_requests_per_minute = 0;
volatile uint64_t ntp_read_count = 0;
volatile uint64_t ntp_ignored_count = 0;
volatile uint64_t ntp_send_failed_count = 0;
volatile uint64_t ntp_arrived_count = 0;
volatile uint64_t ntp_dropped_count = 0;
volatile uint64_t eth_rx_missed_count = 0;
volatile int32_t last_phase_error_us = 0;
volatile int32_t last_raw_phase_error_us = 0;
volatile int32_t freq_correction_ppb = initialFrequencyCorrectionPPB;
volatile uint32_t pps_correction_count = 0;
volatile bool phase_error_valid = false;
volatile int64_t pps_edge_us = 0;
volatile int32_t last_pps_latency_us = 0;
volatile int32_t last_pps_raw_tvusec = 0;

// The reference pair is private to this file: every access goes through
// load_time_reference() / store_time_reference(), which hold s_ref_mux so a
// reader never sees one half updated without the other.
static portMUX_TYPE s_ref_mux = portMUX_INITIALIZER_UNLOCKED;
static int64_t s_ref_mono_us = 0;
static int64_t s_ref_wall_us = 0;
volatile bool ref_valid = false;
volatile bool pps_discipline_active = false;
volatile int64_t last_locked_edge_mono_us = 0;
volatile int64_t last_locked_edge_wall_us = 0;
volatile int64_t last_gnss_fix_ok_mono_us = 0;

TimeReference load_time_reference() {
    TimeReference ref;
    // Loads only: the critical section masks interrupts on this core (including
    // the PPS edge capture), so keep it to a few instructions.
    taskENTER_CRITICAL(&s_ref_mux);
    ref.mono_us = s_ref_mono_us;
    ref.wall_us = s_ref_wall_us;
    ref.freq_ppb = freq_correction_ppb;
    taskEXIT_CRITICAL(&s_ref_mux);
    return ref;
}

void store_time_reference(int64_t mono_us, int64_t wall_us) {
    taskENTER_CRITICAL(&s_ref_mux);
    s_ref_mono_us = mono_us;
    s_ref_wall_us = wall_us;
    taskEXIT_CRITICAL(&s_ref_mux);
}

uint32_t detected_gps_baud = 0;
bool use_nmea_fallback = false;

void create_mutexes_and_semaphores() {
    lcd_mutex = xSemaphoreCreateMutex();
    time_mutex = xSemaphoreCreateMutex();
    pps_semaphore = xSemaphoreCreateBinary();
    pps_discipline_semaphore = xSemaphoreCreateBinary();
    ota_mutex = xSemaphoreCreateMutex();
    // log_mutex is created in WebServer setup if needed, but we can centralize it
    log_mutex = xSemaphoreCreateMutex();
}

bool initialize_nvs_storage() {
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        err = nvs_flash_erase();
        if (err != ESP_OK) return false;
        err = nvs_flash_init();
    }
    if (err != ESP_OK) {
        if (isLoggingEnabled) ESP_LOGE(TAG, "nvs_flash_init failed: %s", esp_err_to_name(err));
        return false;
    }
    return true;
}

void setup_NVM_storage() {
    if (!initialize_nvs_storage()) {
        ESP_LOGE(TAG, "NVS initialization failed. GPS module persistence is unavailable.");
    }
}

static void freq_shutdown_handler() {
    int32_t ppb = __atomic_load_n(&freq_correction_ppb, __ATOMIC_RELAXED);
    save_freq_correction_to_nvs(ppb);
}

void load_freq_correction_from_nvs() {
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(FREQ_NVS_NAMESPACE, NVS_READONLY, &handle);
    if (err == ESP_ERR_NVS_NOT_FOUND) {
        if (isLoggingEnabled) ESP_LOGI(TAG, "No saved freq correction; using initial %ld ppb",
                                static_cast<long>(initialFrequencyCorrectionPPB));
    } else if (err == ESP_OK) {
        int32_t stored = 0;
        err = nvs_get_i32(handle, FREQ_NVS_KEY_PPB, &stored);
        nvs_close(handle);
        if (err == ESP_OK) {
            __atomic_store_n(&freq_correction_ppb, stored, __ATOMIC_RELAXED);
            if (isLoggingEnabled) ESP_LOGI(TAG, "Restored freq correction from NVS: %ld ppb",
                                    static_cast<long>(stored));
        }
    }

    // Persist the latest freq_correction_ppb on any clean esp_restart()
    // (web reboot, OTA success, GPS baud retry). Crashes / brownouts won't
    // fire this, but the once-per-boot save shortly after PPS lock ensures
    // a converged value is always available on the next start.
    if (esp_register_shutdown_handler(freq_shutdown_handler) != ESP_OK) {
        if (isLoggingEnabled) ESP_LOGW(TAG, "Could not register freq shutdown handler");
    }
}

bool save_freq_correction_to_nvs(int32_t ppb) {
    nvs_handle_t handle = 0;
    esp_err_t err = nvs_open(FREQ_NVS_NAMESPACE, NVS_READWRITE, &handle);
    if (err != ESP_OK) return false;
    err = nvs_set_i32(handle, FREQ_NVS_KEY_PPB, ppb);
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
    return err == ESP_OK;
}

} // namespace SystemState
