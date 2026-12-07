#include "NTPServer.h"
#include "SystemState.h"
#include "TimeManager.h"
#include "DisplayManager.h"
#include "ESP32TimeServerSettings.h"
#include "TimingRules.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "lwip/inet.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cstring>
#include <cstdint>
#include <ctime>

namespace NTPServer {

static const char *TAG = "NTPServer";

static constexpr uint16_t NTP_PORT = 123;
static constexpr size_t NTP_PACKET_SIZE = 48;

static constexpr size_t NTP_RATE_WINDOW_SEC = 60;
static uint64_t s_ntp_rate_ring[NTP_RATE_WINDOW_SEC] = {0};
static uint32_t s_ntp_rate_seq = 0;
static esp_timer_handle_t s_ntp_rate_timer = nullptr;

static void ntp_rate_timer_cb(void *) {
    uint64_t cur = __atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED);
    uint32_t idx = s_ntp_rate_seq % NTP_RATE_WINDOW_SEC;
    uint64_t baseline = s_ntp_rate_ring[idx];
    s_ntp_rate_ring[idx] = cur;
    s_ntp_rate_seq++;
    uint32_t window_sec = (s_ntp_rate_seq <= NTP_RATE_WINDOW_SEC) ? s_ntp_rate_seq : NTP_RATE_WINDOW_SEC;
    uint32_t diff = static_cast<uint32_t>(cur - baseline); // < 2^32 per minute
    uint32_t per_min = (window_sec >= NTP_RATE_WINDOW_SEC) ? diff : (diff * NTP_RATE_WINDOW_SEC) / window_sec;
    __atomic_store_n(&SystemState::ntp_requests_per_minute, per_min, __ATOMIC_RELAXED);
}

static void ntp_rate_start() {
    if (s_ntp_rate_timer != nullptr) return;
    uint64_t cur = __atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED);
    for (size_t i = 0; i < NTP_RATE_WINDOW_SEC; ++i) s_ntp_rate_ring[i] = cur;
    s_ntp_rate_seq = 0;
    esp_timer_create_args_t args = {};
    args.callback = &ntp_rate_timer_cb;
    args.name = "ntp_rate";
    if (esp_timer_create(&args, &s_ntp_rate_timer) == ESP_OK)
        esp_timer_start_periodic(s_ntp_rate_timer, 1000000ULL);
}

static void write_ntp_timestamp(uint8_t *reply, size_t offset, uint64_t timestamp) {
    reply[offset + 0] = static_cast<uint8_t>((timestamp >> 56) & 0xFF);
    reply[offset + 1] = static_cast<uint8_t>((timestamp >> 48) & 0xFF);
    reply[offset + 2] = static_cast<uint8_t>((timestamp >> 40) & 0xFF);
    reply[offset + 3] = static_cast<uint8_t>((timestamp >> 32) & 0xFF);
    reply[offset + 4] = static_cast<uint8_t>((timestamp >> 24) & 0xFF);
    reply[offset + 5] = static_cast<uint8_t>((timestamp >> 16) & 0xFF);
    reply[offset + 6] = static_cast<uint8_t>((timestamp >> 8) & 0xFF);
    reply[offset + 7] = static_cast<uint8_t>(timestamp & 0xFF);
}

// Locked: a PPS edge disciplined the clock within this many seconds, while the
// receiver reported a valid fix.
static constexpr int64_t kLockedWithinS = 5;
// A reported fix counts as current for this long. The GPS task refreshes the
// receiver status about every 11 s, and an accepted RMC also counts as a fix.
static constexpr int64_t kGnssFixValidUs = 40LL * 1000000LL;
// Holdover longer than this is advertised as unsynchronised (LI=3, stratum 16).
static constexpr int64_t kHoldoverAlarmS = 3600;
// Root dispersion while locked: 16/65536 s (~244 us), a conservative bound for
// PPS + interrupt-latency error.
static constexpr uint32_t kLockedDispersion = 16;
// RFC 5905 frequency tolerance (15 ppm), used to grow dispersion in holdover.
static constexpr double kPhi = 15e-6;
// Clock precision: timestamps have 1 us resolution, 2^-20 s ~ 0.95 us.
static constexpr int8_t kPrecisionLog2 = -20;

ServingState serving_state() {
    ServingState st{0, 1, kLockedDispersion, 0};
    // Holdover is counted from the last moment the clock was both PPS-locked and
    // backed by a valid fix: PPS without a fix may be free-running.
    int64_t qualified_until = TimingRules::qualified_until_us(
        __atomic_load_n(&SystemState::last_locked_edge_mono_us, __ATOMIC_RELAXED),
        __atomic_load_n(&SystemState::last_gnss_fix_ok_mono_us, __ATOMIC_RELAXED), kGnssFixValidUs);
    int64_t age_s = qualified_until > 0 ? (esp_timer_get_time() - qualified_until) / 1000000LL : INT32_MAX;
    if (age_s > kLockedWithinS) {
        st.holdover_s = age_s;
        double disp = kLockedDispersion + kPhi * static_cast<double>(age_s) * 65536.0;
        st.root_dispersion = disp > 0xFFFFFFF0u ? 0xFFFFFFF0u : static_cast<uint32_t>(disp);
    }
    if (!SystemState::time_has_been_set || SystemState::safe_guard_tripped || age_s > kHoldoverAlarmS) {
        st.leap = 3;
        st.stratum = 16;
    }
    return st;
}

static uint64_t unix_us_to_ntp64(int64_t unix_us) {
    static constexpr uint64_t NTP_EPOCH_OFFSET = 2208988800ULL;
    uint64_t seconds = NTP_EPOCH_OFFSET + static_cast<uint64_t>(unix_us / 1000000LL);
    uint64_t fraction = static_cast<uint64_t>(static_cast<double>(unix_us % 1000000LL) * 4294.967296);
    return (seconds << 32) | (fraction & 0xFFFFFFFFULL);
}

// Everything except the receive/transmit timestamps, so the transmit
// timestamp can be taken as late as possible (right before sendto).
static void build_ntp_header(const uint8_t *request, uint8_t *reply, uint64_t receive_time) {
    const ServingState st = serving_state();
    // Echo the client's version (RFC 5905 section 9.2) and poll interval.
    uint8_t version = (request[0] >> 3) & 0x07;
    if (version < 1 || version > 4) version = 4;
    int8_t poll = static_cast<int8_t>(request[2]);
    if (poll < 4) poll = 4;
    if (poll > 17) poll = 17;

    memset(reply, 0, NTP_PACKET_SIZE);
    reply[0] = static_cast<uint8_t>((st.leap << 6) | (version << 3) | 4); // mode 4: server
    reply[1] = st.stratum;
    reply[2] = static_cast<uint8_t>(poll);
    reply[3] = static_cast<uint8_t>(kPrecisionLog2);
    // Root delay (bytes 4-7) stays 0 for a stratum 1 server.
    reply[8] = static_cast<uint8_t>(st.root_dispersion >> 24);
    reply[9] = static_cast<uint8_t>(st.root_dispersion >> 16);
    reply[10] = static_cast<uint8_t>(st.root_dispersion >> 8);
    reply[11] = static_cast<uint8_t>(st.root_dispersion);
    reply[12] = 'G'; reply[13] = 'P'; reply[14] = 'S';
    // Reference time: when the clock was last disciplined (last locked PPS edge).
    int64_t ref_wall = __atomic_load_n(&SystemState::last_locked_edge_wall_us, __ATOMIC_RELAXED);
    uint64_t reference_time = ref_wall > 0 ? unix_us_to_ntp64(ref_wall)
                            : (SystemState::ntp_reference_valid ? SystemState::ntp_reference_time_64 : receive_time);
    write_ntp_timestamp(reply, 16, reference_time);
    memcpy(reply + 24, request + 40, 8); // originate = client's transmit timestamp
}

void task(void *parameter) {
    int sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_IP);
    if (sock < 0) {
        if (isLoggingEnabled) ESP_LOGE(TAG, "Unable to create UDP socket: errno %d", errno);
        vTaskDelete(nullptr); return;
    }
    struct sockaddr_in listen_addr{};
    listen_addr.sin_family = AF_INET; listen_addr.sin_port = htons(NTP_PORT); listen_addr.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(sock, reinterpret_cast<struct sockaddr *>(&listen_addr), sizeof(listen_addr)) != 0) {
        if (isLoggingEnabled) ESP_LOGE(TAG, "Unable to bind UDP socket: errno %d", errno);
        closesocket(sock); vTaskDelete(nullptr); return;
    }
    struct timeval timeout{}; timeout.tv_sec = 1; timeout.tv_usec = 0;
    setsockopt(sock, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));

    ntp_rate_start();
    int64_t next_stack_report_us = esp_timer_get_time() + 600LL * 1000000LL; // first report after 10 min

    for (;;) {
        if (isLoggingEnabled && esp_timer_get_time() >= next_stack_report_us) {
            ESP_LOGI(TAG, "NTP task stack headroom: %u bytes", static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr)));
            next_stack_report_us += 3600LL * 1000000LL;
        }
        uint8_t request[NTP_PACKET_SIZE]; uint8_t reply[NTP_PACKET_SIZE];
        struct sockaddr_in source_addr{}; socklen_t source_addr_len = sizeof(source_addr);
        int len = recvfrom(sock, request, sizeof(request), 0, reinterpret_cast<struct sockaddr *>(&source_addr), &source_addr_len);
        if (len < 0) {
            if (errno == EAGAIN || errno == EWOULDBLOCK) continue;
            if (isLoggingEnabled) ESP_LOGW(TAG, "recvfrom failed: errno %d", errno);
            continue;
        }
        uint64_t receive_time = TimeManager::get_current_time_in_ntp64_format();
        // Longer requests (extension fields, MACs) arrive truncated to 48 bytes and
        // are answered with a plain reply, as before.
        if (!TimingRules::is_ntp_client_request(request, static_cast<size_t>(len))) continue;
        build_ntp_header(request, reply, receive_time);
        bool reply_ready = false;
        if (xSemaphoreTake(SystemState::time_mutex, portMAX_DELAY) == pdTRUE) {
            uint64_t transmit_time = TimeManager::get_current_time_in_ntp64_format();
            write_ntp_timestamp(reply, 32, receive_time);
            write_ntp_timestamp(reply, 40, transmit_time);
            xSemaphoreGive(SystemState::time_mutex);
            reply_ready = true;
        }
        if (reply_ready) {
            sendto(sock, reply, sizeof(reply), 0, reinterpret_cast<struct sockaddr *>(&source_addr), source_addr_len);
            __atomic_fetch_add(&SystemState::ntp_request_count, 1, __ATOMIC_RELAXED);
            // if (isLoggingEnabled) {
            //     char addr_str[16] = ""; char d_str[16] = ""; char t_str[24] = "";
            //     inet_ntoa_r(source_addr.sin_addr, addr_str, sizeof(addr_str));
            //     DisplayManager::format_local_date_time(time(nullptr), d_str, sizeof(d_str), t_str, sizeof(t_str));
            //     ESP_LOGD(TAG, "NTP response to %s on %s at %s", addr_str, d_str, t_str);
            // }
        }
    }
}

} // namespace NTPServer
