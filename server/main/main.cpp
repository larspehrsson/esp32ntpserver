// ESP32 Time Server v2
// Copyright Rob Latour, 2026
// Copyright Lars Pehrsson, 2026

#include "SystemState.h"
#include "DisplayManager.h"
#include "OTAManager.h"
#include "WebServer.h"
#include "NetworkManager.h"
#include "GPSManager.h"
#include "NTPServer.h"
#include "Metrics.h"
#include "ESP32TimeServerSettings.h"
#include "Arduino.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_rom_sys.h"

static const char *TAG = "main";

static const char *reset_reason_to_string(esp_reset_reason_t r) {
    switch (r) {
        case ESP_RST_POWERON:   return "POWERON";
        case ESP_RST_EXT:       return "EXT";
        case ESP_RST_SW:        return "SW (esp_restart)";
        case ESP_RST_PANIC:     return "PANIC";
        case ESP_RST_INT_WDT:   return "INT_WDT";
        case ESP_RST_TASK_WDT:  return "TASK_WDT";
        case ESP_RST_WDT:       return "WDT (other)";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT:  return "BROWNOUT";
        case ESP_RST_SDIO:      return "SDIO";
        default:                return "UNKNOWN";
    }
}

static void write_opening_messages_to_the_console() {
    if (isLoggingEnabled) {
        ESP_LOGI(TAG, "ESP32 Time Server v2 starting up...");
        ESP_LOGI(TAG, "Copyright Rob Latour, 2026");
        ESP_LOGI(TAG, "Copyright Lars Pehrsson, 2026");
        // The chip's own code tells the watchdogs apart: 0x10 RTC watchdog
        // system reset, 0x09 core, 0x0D CPU, 0x07 / 0x0B main watchdog,
        // 0x0C software CPU reset (soc/esp32p4/include/soc/reset_reasons.h).
        ESP_LOGI(TAG, "Previous reset reason: %s (chip code 0x%02x)", reset_reason_to_string(esp_reset_reason()),
                 static_cast<unsigned>(esp_rom_get_reset_reason(0)));
    }
}

static void apply_timezone_settings() {
    setenv("TZ", timeZoneSpec, 1);
    tzset();
}

extern "C" void app_main() {
    // 1. Core Framework Initialization
    initArduino();
    WebServer::log_setup();
    write_opening_messages_to_the_console();
    apply_timezone_settings();

    // 2. System State & Synchronization
    SystemState::setup_NVM_storage();
    SystemState::load_freq_correction_from_nvs();
    SystemState::create_mutexes_and_semaphores();
    Metrics::setup();

    // 3. Hardware & UI Setup
    DisplayManager::setup();
    DisplayManager::setup_up_time_button();

    // 4. Connectivity Setup
    AppNetworkManager::setup_ethernet();
    OTAManager::setup();
    WebServer::setup();
    AppNetworkManager::setup_mqtt();

    // 5. GPS Initialization (Blocks until time is sync'd)
    GPSManager::setup();

    // 6. Background Services
    xTaskCreatePinnedToCore(NTPServer::task, "ntp_server", 4096, nullptr, 20, nullptr, tskNO_AFFINITY);
    xTaskCreatePinnedToCore(DisplayManager::update_task, "display_service", 3072, nullptr, 10, nullptr, tskNO_AFFINITY);
}
