#include "WebServer.h"
#include "SystemState.h"
#include "DisplayManager.h"
#include "Metrics.h"
#include "NTPServer.h"
#include "esp_timer.h"
#include <cmath>
#include <cinttypes>
#include "ESP32TimeServerSettings.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstdio>
#include <cstring>
#include <cstdarg>
#include <sys/time.h>
#include <ctime>

namespace WebServer
{

    static const char *TAG = "WebServer";

    static httpd_handle_t s_httpd = nullptr;
    static char *s_log_buf = nullptr;
    static size_t s_log_write_pos = 0;
    static uint64_t s_log_total_written = 0;
    static esp_log_level_t s_current_log_level = ESP_LOG_INFO;

    static const char *log_level_to_string(esp_log_level_t l)
    {
        switch (l)
        {
        case ESP_LOG_NONE:
            return "none";
        case ESP_LOG_ERROR:
            return "error";
        case ESP_LOG_WARN:
            return "warn";
        case ESP_LOG_INFO:
            return "info";
        case ESP_LOG_DEBUG:
            return "debug";
        case ESP_LOG_VERBOSE:
            return "verbose";
        default:
            return "info";
        }
    }

    static bool parse_log_level(const char *s, esp_log_level_t *out)
    {
        if (strcmp(s, "none") == 0)
        {
            *out = ESP_LOG_NONE;
            return true;
        }
        if (strcmp(s, "error") == 0)
        {
            *out = ESP_LOG_ERROR;
            return true;
        }
        if (strcmp(s, "warn") == 0)
        {
            *out = ESP_LOG_WARN;
            return true;
        }
        if (strcmp(s, "info") == 0)
        {
            *out = ESP_LOG_INFO;
            return true;
        }
        if (strcmp(s, "debug") == 0)
        {
            *out = ESP_LOG_DEBUG;
            return true;
        }
        if (strcmp(s, "verbose") == 0)
        {
            *out = ESP_LOG_VERBOSE;
            return true;
        }
        return false;
    }

    static void web_log_append_locked(const char *data, size_t len)
    {
        if (s_log_buf == nullptr || len == 0)
            return;
        if (len > webServerLogBufferSize)
        {
            data += (len - webServerLogBufferSize);
            len = webServerLogBufferSize;
        }
        size_t first = webServerLogBufferSize - s_log_write_pos;
        if (first >= len)
        {
            memcpy(s_log_buf + s_log_write_pos, data, len);
        }
        else
        {
            memcpy(s_log_buf + s_log_write_pos, data, first);
            memcpy(s_log_buf, data + first, len - first);
        }
        s_log_write_pos = (s_log_write_pos + len) % webServerLogBufferSize;
        s_log_total_written += len;
    }

    static int web_log_vprintf(const char *fmt, va_list args)
    {
        static char s_log_line[256];
        static char s_log_rewritten[320];

        if (SystemState::log_mutex == nullptr)
            return vprintf(fmt, args);
        if (xSemaphoreTake(SystemState::log_mutex, pdMS_TO_TICKS(100)) != pdTRUE)
            return 0;

        int n = vsnprintf(s_log_line, sizeof(s_log_line), fmt, args);
        if (n <= 0)
        {
            xSemaphoreGive(SystemState::log_mutex);
            return n;
        }
        size_t line_len = (n >= static_cast<int>(sizeof(s_log_line))) ? sizeof(s_log_line) - 1 : static_cast<size_t>(n);
        // A cut-off line loses its line break; put one back so the next line
        // doesn't run on.
        if (n >= static_cast<int>(sizeof(s_log_line)))
            s_log_line[line_len - 1] = '\n';

        const char *out = s_log_line;
        size_t out_len = line_len;

        // if (SystemState::time_has_been_set) {
        const char *open_paren = strchr(s_log_line, '(');
        const char *close_paren = open_paren ? strchr(open_paren, ')') : nullptr;
        if (open_paren && close_paren && close_paren > open_paren + 1)
        {
            bool digits_only = true;
            for (const char *p = open_paren + 1; p < close_paren; ++p)
            {
                if (*p < '0' || *p > '9')
                {
                    digits_only = false;
                    break;
                }
            }
            if (digits_only)
            {
                struct timeval tv{};
                gettimeofday(&tv, nullptr);
                struct tm local_tm{};
                localtime_r(&tv.tv_sec, &local_tm);
                char ts[32];
                int ts_len = snprintf(ts, sizeof(ts), "%04d-%02d-%02d %02d:%02d:%02d.%03ld",
                                      local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday,
                                      local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec,
                                      static_cast<long>(tv.tv_usec / 1000));
                if (ts_len > 0 && ts_len < static_cast<int>(sizeof(ts)))
                {
                    size_t prefix_len = static_cast<size_t>(open_paren - s_log_line) + 1;
                    size_t suffix_start = static_cast<size_t>(close_paren - s_log_line);
                    size_t suffix_len = line_len - suffix_start;
                    if (prefix_len + static_cast<size_t>(ts_len) + suffix_len < sizeof(s_log_rewritten))
                    {
                        memcpy(s_log_rewritten, s_log_line, prefix_len);
                        memcpy(s_log_rewritten + prefix_len, ts, ts_len);
                        memcpy(s_log_rewritten + prefix_len + ts_len, s_log_line + suffix_start, suffix_len);
                        out = s_log_rewritten;
                        out_len = prefix_len + ts_len + suffix_len;
                    }
                }
            }
        }
        // }

        web_log_append_locked(out, out_len);
        fwrite(out, 1, out_len, stdout);
        fflush(stdout);
        xSemaphoreGive(SystemState::log_mutex);
        return static_cast<int>(out_len);
    }

    void log_setup()
    {
        if (!supportForWebServer)
            return;
        if (s_log_buf != nullptr)
            return;
        if (SystemState::log_mutex == nullptr)
            SystemState::log_mutex = xSemaphoreCreateMutex();
        s_log_buf = static_cast<char *>(malloc(webServerLogBufferSize));
        if (s_log_buf == nullptr)
        {
            ESP_LOGE(TAG, "Failed to allocate web log buffer");
            return;
        }
        s_log_write_pos = 0;
        s_log_total_written = 0;
        esp_log_set_vprintf(web_log_vprintf);
    }

    extern "C" const uint8_t index_html_start[] asm("_binary_index_html_start");
    extern "C" const uint8_t index_html_end[] asm("_binary_index_html_end");

    static esp_err_t web_handler_index(httpd_req_t *req)
    {
        httpd_resp_set_type(req, "text/html; charset=utf-8");
        return httpd_resp_send(req, reinterpret_cast<const char *>(index_html_start), index_html_end - index_html_start);
    }

    static const char *web_ota_state_string(bool in_progress, bool success, bool failed)
    {
        if (in_progress)
            return "in_progress";
        if (success)
            return "success";
        if (failed)
            return "failed";
        return "idle";
    }

    static esp_err_t web_handler_status(httpd_req_t *req)
    {
        time_t now_utc = time(nullptr);
        char date_local[16] = "";
        char time_local[24] = "";
        DisplayManager::format_local_date_time(now_utc, date_local, sizeof(date_local), time_local, sizeof(time_local));
        char time_local_full[48];
        snprintf(time_local_full, sizeof(time_local_full), "%s %s", date_local, time_local);
        struct tm utc_tm{};
        gmtime_r(&now_utc, &utc_tm);
        char time_utc[80];
        snprintf(time_utc, sizeof(time_utc), "%04d-%02d-%02d %02d:%02d:%02dZ",
                 utc_tm.tm_year + 1900, utc_tm.tm_mon + 1, utc_tm.tm_mday, utc_tm.tm_hour, utc_tm.tm_min, utc_tm.tm_sec);
        char uptime_str[32];
        DisplayManager::get_uptime(uptime_str, sizeof(uptime_str));

        bool ota_in_progress = false, ota_success = false, ota_failed = false;
        int ota_progress = -1;
        if (SystemState::ota_mutex != nullptr && xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE)
        {
            ota_in_progress = SystemState::ota_in_progress;
            ota_success = SystemState::ota_success;
            ota_failed = SystemState::ota_failed;
            ota_progress = SystemState::ota_progress_percent;
            xSemaphoreGive(SystemState::ota_mutex);
        }

        uint64_t ntp_requests = __atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED);
        uint32_t ntp_requests_per_min = __atomic_load_n(&SystemState::ntp_requests_per_minute, __ATOMIC_RELAXED);
        bool phase_valid = __atomic_load_n(&SystemState::phase_error_valid, __ATOMIC_RELAXED);
        int32_t phase_err = __atomic_load_n(&SystemState::last_phase_error_us, __ATOMIC_RELAXED);
        int32_t raw_phase_err = __atomic_load_n(&SystemState::last_raw_phase_error_us, __ATOMIC_RELAXED);
        int32_t freq_ppb = __atomic_load_n(&SystemState::freq_correction_ppb, __ATOMIC_RELAXED);
        int32_t pps_latency = __atomic_load_n(&SystemState::last_pps_latency_us, __ATOMIC_RELAXED);
        uint32_t pps_corrections = __atomic_load_n(&SystemState::pps_correction_count, __ATOMIC_RELAXED);

        char offset_field[32];
        if (phase_valid)
            snprintf(offset_field, sizeof(offset_field), "%d", static_cast<int>(phase_err));
        else
            snprintf(offset_field, sizeof(offset_field), "null");

        char body[1400];
        int n = snprintf(body, sizeof(body),
                         "{"
                         "\"device_name\":\"%s\","
                         "\"time_local\":\"%s\","
                         "\"time_utc\":\"%s\","
                         "\"uptime\":\"%s\","
                         "\"ip\":\"%s\","
                         "\"gps_mode\":\"%s\","
                         "\"gps_baud\":%u,"
                         "\"pps_active\":%s,"
                         "\"time_set\":%s,"
                         "\"time_setting_in_progress\":%s,"
                         "\"safeguard_tripped\":%s,"
                         "\"clock_offset_us\":%s,"
                         "\"raw_offset_us\":%d,"
                         "\"freq_correction_ppb\":%d,"
                         "\"pps_latency_us\":%d,"
                         "\"pps_corrections\":%u,"
                         "\"ntp_requests\":%" PRIu64 ","
                         "\"ntp_requests_per_minute\":%u,"
                         "\"ntp_dropped\":%" PRIu64 ","
                         "\"eth_rx_missed\":%" PRIu64 ","
                         "\"ntp_ignored\":%" PRIu64 ","
                         "\"ntp_send_failed\":%" PRIu64 ","
                         "\"ota_state\":\"%s\","
                         "\"ota_progress\":%d,"
                         "\"log_level\":\"%s\""
                         "}",
                         DeviceName, time_local_full, time_utc, uptime_str, SystemState::ip_address,
                         SystemState::use_nmea_fallback ? "nmea" : "ubx", static_cast<unsigned>(SystemState::detected_gps_baud),
                         SystemState::pps_discipline_active ? "true" : "false", SystemState::time_has_been_set ? "true" : "false",
                         SystemState::time_setting_in_progress ? "true" : "false", SystemState::safe_guard_tripped ? "true" : "false",
                         offset_field, static_cast<int>(raw_phase_err), static_cast<int>(freq_ppb), static_cast<int>(pps_latency),
                         static_cast<unsigned>(pps_corrections), ntp_requests, static_cast<unsigned>(ntp_requests_per_min),
                         static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_dropped_count, __ATOMIC_RELAXED)),
                         static_cast<uint64_t>(__atomic_load_n(&SystemState::eth_rx_missed_count, __ATOMIC_RELAXED)),
                         static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_ignored_count, __ATOMIC_RELAXED)),
                         static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_send_failed_count, __ATOMIC_RELAXED)),
                         web_ota_state_string(ota_in_progress, ota_success, ota_failed), ota_progress,
                         log_level_to_string(s_current_log_level));
        if (n < 0 || n >= static_cast<int>(sizeof(body)))
        {
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        return httpd_resp_send(req, body, n);
    }

    // Machine-readable metrics for the external dashboard collector
    // (see ../dashboard). Deliberately excludes the IP address and anything
    // location-related. Streams as chunks to keep stack/heap use small.
    static esp_err_t web_handler_metrics(httpd_req_t *req)
    {
        Metrics::MinuteBucket *minutes = static_cast<Metrics::MinuteBucket *>(
            malloc(sizeof(Metrics::MinuteBucket) * Metrics::kMinuteBuckets));
        if (minutes == nullptr)
        {
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        size_t n_minutes = Metrics::completed_minutes(minutes, Metrics::kMinuteBuckets);

        const int64_t now_us = esp_timer_get_time();
        struct timeval tv{};
        gettimeofday(&tv, nullptr);
        const bool time_set = SystemState::time_has_been_set;
        const bool pps_active = SystemState::pps_discipline_active;
        const bool safeguard = SystemState::safe_guard_tripped;
        const bool phase_valid = __atomic_load_n(&SystemState::phase_error_valid, __ATOMIC_RELAXED);
        const int32_t phase_err = __atomic_load_n(&SystemState::last_phase_error_us, __ATOMIC_RELAXED);
        const bool locked = time_set && pps_active && phase_valid && !safeguard;
        const uint32_t syncs = Metrics::gps_sync_count();
        const int64_t last_sync_us = Metrics::last_gps_sync_us();
        const Metrics::GnssSnapshot g = Metrics::get_gnss();
        const float temp_c = Metrics::chip_temperature_c();
        const NTPServer::ServingState serving = NTPServer::serving_state();

        char phase_field[16] = "null";
        if (phase_valid)
            snprintf(phase_field, sizeof(phase_field), "%d", static_cast<int>(phase_err));
        char sync_age_field[24] = "null";
        if (syncs > 0)
            snprintf(sync_age_field, sizeof(sync_age_field), "%" PRId64, (now_us - last_sync_us) / 1000000LL);
        char temp_field[16] = "null";
        if (!std::isnan(temp_c))
            snprintf(temp_field, sizeof(temp_field), "%.1f", static_cast<double>(temp_c));
        // Optional GNSS fields: -1 means "not reported by this receiver/mode".
        auto opt_int = [](char *out, size_t n, int64_t v) {
            if (v < 0) snprintf(out, n, "null");
            else snprintf(out, n, "%" PRId64, v);
        };
        auto opt_x100 = [](char *out, size_t n, int32_t v) {
            if (v < 0) snprintf(out, n, "null");
            else snprintf(out, n, "%" PRId32 ".%02" PRId32, v / 100, v % 100);
        };
        char gnss_field[320] = "null";
        if (g.valid)
        {
            char used[8], in_view[8], pdop[16], hdop[16], tacc[24];
            opt_int(used, sizeof(used), g.sats_used);
            opt_int(in_view, sizeof(in_view), g.sats_in_view);
            opt_x100(pdop, sizeof(pdop), g.pdop_x100);
            opt_x100(hdop, sizeof(hdop), g.hdop_x100);
            opt_int(tacc, sizeof(tacc), g.t_acc_ns);
            snprintf(gnss_field, sizeof(gnss_field),
                     "{\"source\":\"%s\",\"fix_type\":%u,\"fix_ok\":%s,\"sats_used\":%s,\"sats_in_view\":%s,"
                     "\"pdop\":%s,\"hdop\":%s,\"t_acc_ns\":%s,\"time_resolved\":%s,\"age_s\":%" PRId64 "}",
                     g.from_nmea ? "nmea" : "ubx", g.fix_type, g.fix_ok ? "true" : "false", used, in_view,
                     pdop, hdop, tacc,
                     g.time_resolved < 0 ? "null" : (g.time_resolved ? "true" : "false"),
                     (now_us - g.updated_us) / 1000000LL);
        }

        char buf[1536];
        int len = snprintf(buf, sizeof(buf),
                           "{\"schema\":1,\"device\":\"%s\",\"uptime_s\":%" PRId64 ",\"device_time_us\":%" PRId64 ","
                           "\"time_set\":%s,\"pps_active\":%s,\"locked\":%s,\"safeguard_tripped\":%s,"
                           "\"sync_in_progress\":%s,\"gps_mode\":\"%s\",\"phase_error_us\":%s,"
                           "\"freq_correction_ppb\":%d,\"pps_latency_us\":%d,\"pps_corrections\":%u,"
                           "\"ntp_requests\":%" PRIu64 ",\"ntp_requests_per_minute\":%u,\"gps_syncs\":%u,"
                           "\"ntp_arrived\":%" PRIu64 ",\"ntp_dropped\":%" PRIu64 ",\"ntp_ignored\":%" PRIu64 ","
                           "\"ntp_send_failed\":%" PRIu64 ",\"eth_rx_missed\":%" PRIu64 ","
                           "\"ntp_leap\":%u,\"ntp_stratum\":%u,\"root_dispersion_us\":%" PRIu32 ",\"holdover_s\":%" PRId64 ","
                           "\"last_gps_sync_age_s\":%s,\"chip_temp_c\":%s,\"heap_free\":%u,\"gnss\":%s,"
                           "\"minute_fields\":[\"minute\",\"total\",\"locked\",\"sum_us\",\"sumsq_us2\",\"min_us\",\"max_us\",\"freq_mean_ppb\",\"ntp_requests\",\"ntp_dropped\",\"eth_rx_missed\"],"
                           "\"minutes\":[",
                           DeviceName, now_us / 1000000LL,
                           static_cast<int64_t>(tv.tv_sec) * 1000000LL + tv.tv_usec,
                           time_set ? "true" : "false", pps_active ? "true" : "false", locked ? "true" : "false",
                           safeguard ? "true" : "false", SystemState::time_setting_in_progress ? "true" : "false",
                           SystemState::use_nmea_fallback ? "nmea" : "ubx", phase_field,
                           static_cast<int>(__atomic_load_n(&SystemState::freq_correction_ppb, __ATOMIC_RELAXED)),
                           static_cast<int>(__atomic_load_n(&SystemState::last_pps_latency_us, __ATOMIC_RELAXED)),
                           static_cast<unsigned>(__atomic_load_n(&SystemState::pps_correction_count, __ATOMIC_RELAXED)),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED)),
                           static_cast<unsigned>(__atomic_load_n(&SystemState::ntp_requests_per_minute, __ATOMIC_RELAXED)),
                           static_cast<unsigned>(syncs),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_arrived_count, __ATOMIC_RELAXED)),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_dropped_count, __ATOMIC_RELAXED)),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_ignored_count, __ATOMIC_RELAXED)),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::ntp_send_failed_count, __ATOMIC_RELAXED)),
                           static_cast<uint64_t>(__atomic_load_n(&SystemState::eth_rx_missed_count, __ATOMIC_RELAXED)),
                           static_cast<unsigned>(serving.leap), static_cast<unsigned>(serving.stratum),
                           static_cast<uint32_t>((static_cast<uint64_t>(serving.root_dispersion) * 1000000ULL) >> 16),
                           serving.holdover_s, sync_age_field, temp_field,
                           static_cast<unsigned>(esp_get_free_heap_size()), gnss_field);
        if (len < 0 || len >= static_cast<int>(sizeof(buf)))
        {
            free(minutes);
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        esp_err_t err = httpd_resp_send_chunk(req, buf, len);
        for (size_t i = 0; i < n_minutes && err == ESP_OK; ++i)
        {
            const Metrics::MinuteBucket &m = minutes[i];
            len = snprintf(buf, sizeof(buf),
                           "%s[%" PRId64 ",%u,%u,%" PRId64 ",%" PRIu64 ",%" PRId32 ",%" PRId32 ",%" PRId64 ",%" PRIu32 ",%" PRIu32 ",%" PRIu32 "]",
                           i == 0 ? "" : ",", m.minute, m.total, m.locked, m.sum_us, m.sumsq_us2,
                           m.min_us, m.max_us, m.total ? m.freq_sum_ppb / m.total : 0, m.ntp_requests,
                           m.ntp_dropped, m.eth_rx_missed);
            err = httpd_resp_send_chunk(req, buf, len);
        }
        if (err == ESP_OK)
            err = httpd_resp_send_chunk(req, "]}", 2);
        if (err == ESP_OK)
            err = httpd_resp_send_chunk(req, nullptr, 0);
        free(minutes);
        return err;
    }

    static esp_err_t web_handler_logs(httpd_req_t *req)
    {
        httpd_resp_set_type(req, "text/plain; charset=utf-8");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        if (s_log_buf == nullptr || SystemState::log_mutex == nullptr)
            return httpd_resp_send(req, "", 0);
        char *snapshot = static_cast<char *>(malloc(webServerLogBufferSize));
        if (snapshot == nullptr)
        {
            httpd_resp_send_500(req);
            return ESP_FAIL;
        }
        size_t snapshot_len = 0;
        if (xSemaphoreTake(SystemState::log_mutex, portMAX_DELAY) == pdTRUE)
        {
            if (s_log_total_written < webServerLogBufferSize)
            {
                snapshot_len = static_cast<size_t>(s_log_total_written);
                memcpy(snapshot, s_log_buf, snapshot_len);
            }
            else
            {
                size_t first_len = webServerLogBufferSize - s_log_write_pos;
                memcpy(snapshot, s_log_buf + s_log_write_pos, first_len);
                memcpy(snapshot + first_len, s_log_buf, s_log_write_pos);
                snapshot_len = webServerLogBufferSize;
            }
            xSemaphoreGive(SystemState::log_mutex);
        }
        esp_err_t err = httpd_resp_send(req, snapshot, snapshot_len);
        free(snapshot);
        return err;
    }

    static void web_deferred_restart_task(void *parameter)
    {
        vTaskDelay(pdMS_TO_TICKS(500));
        esp_restart();
    }

    static esp_err_t web_handler_loglevel(httpd_req_t *req)
    {
        char buf[40] = {};
        int total = req->content_len < static_cast<int>(sizeof(buf) - 1) ? req->content_len : static_cast<int>(sizeof(buf) - 1);
        int received = 0;
        while (received < total)
        {
            int r = httpd_req_recv(req, buf + received, total - received);
            if (r <= 0)
            {
                if (r == HTTPD_SOCK_ERR_TIMEOUT)
                    continue;
                httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "empty body");
                return ESP_FAIL;
            }
            received += r;
        }
        buf[received] = '\0';
        const char *level_str = buf;
        if (strncmp(buf, "level=", 6) == 0)
            level_str = buf + 6;
        esp_log_level_t new_level = ESP_LOG_INFO;
        if (!parse_log_level(level_str, &new_level))
        {
            httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "bad level");
            return ESP_FAIL;
        }
        esp_log_level_set("*", new_level);
        s_current_log_level = new_level;
        ESP_LOGW(TAG, "Log level changed to %s via web UI", log_level_to_string(new_level));
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        char body[64];
        int n = snprintf(body, sizeof(body), "{\"ok\":true,\"level\":\"%s\"}", log_level_to_string(new_level));
        return httpd_resp_send(req, body, n);
    }

    static esp_err_t web_handler_reset(httpd_req_t *req)
    {
        ESP_LOGW(TAG, "Reboot requested via web UI");
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        const char body[] = "{\"ok\":true,\"message\":\"rebooting\"}";
        esp_err_t err = httpd_resp_send(req, body, sizeof(body) - 1);
        xTaskCreate(web_deferred_restart_task, "web_reboot", 2048, nullptr, 5, nullptr);
        return err;
    }

    void setup()
    {
        if (!supportForWebServer)
            return;
        httpd_config_t config = HTTPD_DEFAULT_CONFIG();
        config.server_port = webServerPort;
        config.lru_purge_enable = true;
        config.stack_size = 8192;
        config.max_open_sockets = 4;
        config.task_priority = 1;
        config.core_id = 0;
        config.max_uri_handlers = 7;
        esp_err_t err = httpd_start(&s_httpd, &config);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "httpd_start failed: %s", esp_err_to_name(err));
            return;
        }
        httpd_uri_t uri_index = {"/", HTTP_GET, web_handler_index, nullptr};
        httpd_uri_t uri_status = {"/api/status", HTTP_GET, web_handler_status, nullptr};
        httpd_uri_t uri_metrics = {"/api/metrics", HTTP_GET, web_handler_metrics, nullptr};
        httpd_uri_t uri_logs = {"/api/logs", HTTP_GET, web_handler_logs, nullptr};
        httpd_uri_t uri_reset = {"/api/reset", HTTP_POST, web_handler_reset, nullptr};
        httpd_uri_t uri_loglevel = {"/api/loglevel", HTTP_POST, web_handler_loglevel, nullptr};
        httpd_register_uri_handler(s_httpd, &uri_index);
        httpd_register_uri_handler(s_httpd, &uri_status);
        httpd_register_uri_handler(s_httpd, &uri_metrics);
        httpd_register_uri_handler(s_httpd, &uri_logs);
        httpd_register_uri_handler(s_httpd, &uri_reset);
        httpd_register_uri_handler(s_httpd, &uri_loglevel);
        if (isLoggingEnabled)
            ESP_LOGI(TAG, "Web server listening on port %u", static_cast<unsigned>(webServerPort));
    }

} // namespace WebServer
