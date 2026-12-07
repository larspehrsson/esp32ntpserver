#include "TimeManager.h"
#include "SystemState.h"
#include "Metrics.h"
#include "ESP32TimeServerSettings.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "freertos/task.h"
#include <sys/time.h>
#include <cmath>
#include <algorithm>

namespace TimeManager {

static const char *TAG = "TimeManager";

static void IRAM_ATTR pps_isr_handler(void *arg) {
    SystemState::pps_edge_us = esp_timer_get_time();
    BaseType_t higher_priority_task_woken = pdFALSE;
    if (SystemState::pps_semaphore != nullptr)
        xSemaphoreGiveFromISR(SystemState::pps_semaphore, &higher_priority_task_woken);
    if (SystemState::pps_discipline_semaphore != nullptr)
        xSemaphoreGiveFromISR(SystemState::pps_discipline_semaphore, &higher_priority_task_woken);
    if (higher_priority_task_woken == pdTRUE) portYIELD_FROM_ISR();
}

void setup_pps() {
    gpio_config_t config{};
    config.pin_bit_mask = 1ULL << PPSPin;
    config.mode = GPIO_MODE_INPUT;
    config.pull_up_en = GPIO_PULLUP_DISABLE;
    config.pull_down_en = GPIO_PULLDOWN_ENABLE;
    config.intr_type = GPIO_INTR_POSEDGE;
    ESP_ERROR_CHECK(gpio_config(&config));
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    ESP_ERROR_CHECK(gpio_isr_handler_add(static_cast<gpio_num_t>(PPSPin), pps_isr_handler, nullptr));
}

void clear_pps_events() {
    while (xSemaphoreTake(SystemState::pps_semaphore, 0) == pdTRUE) {}
}

void pps_discipline_task(void *parameter) {
    static constexpr int64_t ppsTimeoutUs = 3500000;
    static constexpr int64_t maxPhaseErrorUsToCorrect = 250000;
    static constexpr int64_t minCorrectionMagnitudeUs = 2;
    static constexpr int64_t stackReportIntervalUs = 3600LL * 1000000LL;
    int64_t last_pps_us = esp_timer_get_time();
    int64_t next_stack_report_us = last_pps_us + 600LL * 1000000LL; // first report after 10 min
    bool logged_active = false;
    unsigned logged_headroom = 0;

    for (;;) {
        if (isLoggingEnabled && esp_timer_get_time() >= next_stack_report_us) {
            // The high-water mark only falls, so log it when it does.
            unsigned headroom = static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr));
            if (headroom != logged_headroom) {
                ESP_LOGI(TAG, "PPS discipline task stack headroom: %u bytes", headroom);
                logged_headroom = headroom;
            }
            next_stack_report_us += stackReportIntervalUs;
        }
        if (xSemaphoreTake(SystemState::pps_discipline_semaphore, pdMS_TO_TICKS(1000)) == pdTRUE) {
            last_pps_us = esp_timer_get_time();
            SystemState::pps_discipline_active = true;
            if (!logged_active) {
                if (isLoggingEnabled) ESP_LOGI(TAG, "PPS discipline active.");
                logged_active = true;
            }
            if (!__atomic_load_n(&SystemState::ref_valid, __ATOMIC_RELAXED) || SystemState::time_setting_in_progress)
                continue;

            int64_t edge_us = __atomic_load_n(&SystemState::pps_edge_us, __ATOMIC_RELAXED);
            const SystemState::TimeReference ref = SystemState::load_time_reference();
            int32_t current_freq_ppb = ref.freq_ppb;

            int64_t elapsed_mono = edge_us - ref.mono_us;
            int64_t raw_predicted_wall = ref.wall_us + elapsed_mono;
            int64_t correction_us = (elapsed_mono * static_cast<int64_t>(current_freq_ppb)) / 1000000000LL;
            int64_t corrected_predicted_wall = raw_predicted_wall + correction_us;

            int64_t whole_seconds = (corrected_predicted_wall + 500000) / 1000000;
            if (corrected_predicted_wall < 0 && (corrected_predicted_wall % 1000000) != 0) whole_seconds -= 1;
            int64_t true_wall_at_edge = whole_seconds * 1000000LL;

            int64_t raw_phase_error_us = raw_predicted_wall - true_wall_at_edge;
            int64_t phase_error_us = corrected_predicted_wall - true_wall_at_edge;

            __atomic_store_n(&SystemState::last_phase_error_us, static_cast<int32_t>(phase_error_us), __ATOMIC_RELAXED);
            __atomic_store_n(&SystemState::last_raw_phase_error_us, static_cast<int32_t>(raw_phase_error_us), __ATOMIC_RELAXED);
            __atomic_store_n(&SystemState::phase_error_valid, true, __ATOMIC_RELAXED);
            Metrics::record_pps(true_wall_at_edge, static_cast<int32_t>(phase_error_us), current_freq_ppb,
                                std::abs(phase_error_us) <= maxPhaseErrorUsToCorrect && !SystemState::safe_guard_tripped);
            // Report the median of the last few PPS->task wake-up latencies.
            // The raw value spikes to hundreds of us whenever the NTP/lwIP
            // tasks momentarily delay this task's wake-up; that is scheduling
            // noise, not timekeeping error (timestamps come from the ISR edge
            // capture), so isolated spikes are filtered out of the metric.
            static constexpr size_t latency_window = 9;
            static int32_t latency_samples[latency_window] = {0};
            static size_t latency_index = 0;
            static size_t latency_count = 0;
            latency_samples[latency_index] = static_cast<int32_t>(esp_timer_get_time() - edge_us);
            latency_index = (latency_index + 1) % latency_window;
            if (latency_count < latency_window) latency_count++;
            int32_t latency_sorted[latency_window];
            std::copy(latency_samples, latency_samples + latency_count, latency_sorted);
            // Insertion sort: at most 9 values. (std::sort here trips a GCC
            // -Warray-bounds false positive at -O2.)
            for (size_t i = 1; i < latency_count; ++i) {
                const int32_t v = latency_sorted[i];
                size_t j = i;
                for (; j > 0 && latency_sorted[j - 1] > v; --j)
                    latency_sorted[j] = latency_sorted[j - 1];
                latency_sorted[j] = v;
            }
            __atomic_store_n(&SystemState::last_pps_latency_us, latency_sorted[latency_count / 2], __ATOMIC_RELAXED);
            __atomic_store_n(&SystemState::last_pps_raw_tvusec, static_cast<int32_t>(corrected_predicted_wall % 1000000LL), __ATOMIC_RELAXED);

            // Frequency discipline: measure crystal drift over a multi-second window,
            // then EWMA-smooth. Single-PPS observations are quantized to ~1 ppm by
            // integer-us phase error (1us of ISR jitter = 1000 ppb of observation
            // noise), so a longer window improves per-sample SNR proportionally and
            // the EWMA absorbs what remains while still tracking slow temperature drift.
            static constexpr int64_t freq_min_interval_us = 990000;     // ~1% under 1s
            static constexpr int64_t freq_max_interval_us = 1010000;    // ~1% over 1s
            static constexpr int64_t freq_max_observation_ppb = 100000; // +/- 100 ppm
            static constexpr int     freq_window_samples = 30;          // ~30s per observation
            static constexpr int64_t freq_tc = 20;                      // EWMA tau in windows (~10 min)

            static int64_t freq_window_start_mono = 0;
            static int64_t freq_window_start_wall = 0;
            static int     freq_window_count = 0;
            static int64_t freq_filter_fp = 0; // Fixed-point: PPB * 1024
            static bool    freq_initialized = false;

            bool freq_edge_ok = (elapsed_mono >= freq_min_interval_us &&
                                 elapsed_mono <= freq_max_interval_us &&
                                 std::abs(phase_error_us) <= maxPhaseErrorUsToCorrect);

            if (!freq_edge_ok) {
                // Glitch or unconverged edge: discard the current window.
                freq_window_count = 0;
            } else if (freq_window_count == 0) {
                freq_window_start_mono = edge_us;
                freq_window_start_wall = true_wall_at_edge;
                freq_window_count = 1;
            } else if (++freq_window_count > freq_window_samples) {
                int64_t window_mono = edge_us - freq_window_start_mono;
                int64_t window_wall = true_wall_at_edge - freq_window_start_wall;
                int64_t drift_us = window_wall - window_mono;
                int64_t interval_ppb = (drift_us * 1000000000LL) / window_mono;
                if (interval_ppb > freq_max_observation_ppb) interval_ppb = freq_max_observation_ppb;
                if (interval_ppb < -freq_max_observation_ppb) interval_ppb = -freq_max_observation_ppb;
                int64_t target_fp = interval_ppb << 10;

                if (!freq_initialized) {
                    freq_filter_fp = static_cast<int64_t>(current_freq_ppb) << 10;
                    freq_initialized = true;
                }
                freq_filter_fp += (target_fp - freq_filter_fp) / freq_tc;
                int32_t new_ppb = static_cast<int32_t>(freq_filter_fp >> 10);
                __atomic_store_n(&SystemState::freq_correction_ppb, new_ppb, __ATOMIC_RELAXED);

                // Persist to NVS once per boot, after the first few window
                // updates have settled the filter. Steady-state drift is never
                // written (sparing flash wear); the shutdown handler persists
                // the latest value on any clean restart.
                static constexpr int freq_startup_persist_windows = 5;
                static int freq_windows_completed = 0;
                static bool freq_persisted_this_boot = false;
                if (!freq_persisted_this_boot && ++freq_windows_completed >= freq_startup_persist_windows)
                    freq_persisted_this_boot = SystemState::save_freq_correction_to_nvs(new_ppb);

                freq_window_start_mono = edge_us;
                freq_window_start_wall = true_wall_at_edge;
                freq_window_count = 1;
            }

            if (std::abs(phase_error_us) <= maxPhaseErrorUsToCorrect) {
                SystemState::store_time_reference(edge_us, true_wall_at_edge);
                __atomic_store_n(&SystemState::last_locked_edge_wall_us, true_wall_at_edge, __ATOMIC_RELAXED);
                __atomic_store_n(&SystemState::last_locked_edge_mono_us, edge_us, __ATOMIC_RELAXED);
                if (std::abs(phase_error_us) >= minCorrectionMagnitudeUs)
                    __atomic_fetch_add(&SystemState::pps_correction_count, 1, __ATOMIC_RELAXED);
            }
        } else {
            int64_t now_us = esp_timer_get_time();
            if ((now_us - last_pps_us) > ppsTimeoutUs) {
                if (logged_active && isLoggingEnabled) ESP_LOGW(TAG, "PPS discipline inactive (PPS signal unavailable).");
                logged_active = false;
                SystemState::pps_discipline_active = false;
            }
        }
    }
}

uint64_t get_current_time_in_ntp64_format() {
    static constexpr uint64_t NTP_EPOCH_OFFSET = 2208988800ULL;
    if (!__atomic_load_n(&SystemState::ref_valid, __ATOMIC_RELAXED)) {
        struct timeval now{}; gettimeofday(&now, nullptr);
        uint64_t seconds = NTP_EPOCH_OFFSET + static_cast<uint64_t>(now.tv_sec);
        uint64_t fraction = static_cast<uint64_t>(static_cast<double>(now.tv_usec) * 4294.967296);
        return (seconds << 32) | (fraction & 0xFFFFFFFFULL);
    }
    int64_t wall_now_us = wall_us_at(esp_timer_get_time());
    uint64_t seconds = NTP_EPOCH_OFFSET + static_cast<uint64_t>(wall_now_us / 1000000LL);
    uint64_t fraction_us = static_cast<uint64_t>(wall_now_us % 1000000LL);
    uint64_t fraction = static_cast<uint64_t>(static_cast<double>(fraction_us) * 4294.967296);
    return (seconds << 32) | (fraction & 0xFFFFFFFFULL);
}

int64_t wall_us_at(int64_t mono_us) {
    const SystemState::TimeReference ref = SystemState::load_time_reference();
    int64_t elapsed_mono = mono_us - ref.mono_us;
    int64_t elapsed_wall = elapsed_mono + (elapsed_mono * static_cast<int64_t>(ref.freq_ppb)) / 1000000000LL;
    return ref.wall_us + elapsed_wall;
}

static int64_t days_from_civil(int year, unsigned month, unsigned day) {
    year -= month <= 2;
    const int era = (year >= 0 ? year : year - 399) / 400;
    const unsigned yoe = static_cast<unsigned>(year - era * 400);
    const unsigned doy = (153U * (month + (month > 2 ? static_cast<unsigned>(-3) : 9U)) + 2U) / 5U + day - 1U;
    const unsigned doe = yoe * 365U + yoe / 4U - yoe / 100U + doy;
    return static_cast<int64_t>(era) * 146097LL + static_cast<int64_t>(doe) - 719468LL;
}

time_t epoch_from_utc(int year, int month, int day, int hour, int minute, int second) {
    int64_t days = days_from_civil(year, static_cast<unsigned>(month), static_cast<unsigned>(day));
    int64_t seconds = days * 86400LL + hour * 3600LL + minute * 60LL + second;
    return static_cast<time_t>(seconds);
}

} // namespace TimeManager
