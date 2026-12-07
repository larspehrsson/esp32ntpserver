#include "OTAManager.h"
#include "SystemState.h"
#include "DisplayManager.h"
#include "ESP32TimeServerSettings.h"
#include "ArduinoOTA.h"
#include "ETH.h"
#include "esp_log.h"
#include "esp_timer.h"
#include <cstdio>
#include <cstring>

namespace OTAManager {

static const char *TAG = "OTAManager";

static constexpr uint32_t OTA_Failure_Display_Time_Ms = 10000;
static constexpr uint32_t OTA_Reboot_Delay_Ms = 5000;

static void ota_copy_reason(char *destination, size_t destination_size, const char *reason) {
    if (destination_size == 0) return;
    if (reason == nullptr || reason[0] == '\0') {
        destination[0] = '\0';
        return;
    }
    snprintf(destination, destination_size, "%s", reason);
}

static void ota_set_running_state(unsigned int progress, unsigned int total) {
    if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
        SystemState::ota_in_progress = true;
        SystemState::ota_failed = false;
        SystemState::ota_success = false;
        SystemState::ota_failure_display_until_us = 0;
        SystemState::ota_reboot_at_us = 0;
        SystemState::ota_error_reason[0] = '\0';
        SystemState::ota_progress_percent = total == 0 ? 0 : static_cast<int>((progress * 100U) / total);
        xSemaphoreGive(SystemState::ota_mutex);
    }
}

static void ota_set_failure_state(const char *reason) {
    if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
        SystemState::ota_in_progress = false;
        SystemState::ota_failed = true;
        SystemState::ota_success = false;
        SystemState::ota_failure_display_until_us = esp_timer_get_time() + static_cast<int64_t>(OTA_Failure_Display_Time_Ms) * 1000LL;
        SystemState::ota_reboot_at_us = 0;
        ota_copy_reason(SystemState::ota_error_reason, sizeof(SystemState::ota_error_reason), reason);
        xSemaphoreGive(SystemState::ota_mutex);
    }
}

static void ota_set_success_state() {
    if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
        SystemState::ota_in_progress = false;
        SystemState::ota_failed = false;
        SystemState::ota_success = true;
        SystemState::ota_progress_percent = 100;
        SystemState::ota_failure_display_until_us = 0;
        SystemState::ota_reboot_at_us = esp_timer_get_time() + static_cast<int64_t>(OTA_Reboot_Delay_Ms) * 1000LL;
        SystemState::ota_error_reason[0] = '\0';
        xSemaphoreGive(SystemState::ota_mutex);
    }
}

static void format_ota_error_reason(ota_error_t error, char *buffer, size_t buffer_size) {
    const char *update_error = Update.errorString();
    if ((error == OTA_BEGIN_ERROR || error == OTA_END_ERROR) && update_error != nullptr && strcmp(update_error, "No Error") != 0) {
        snprintf(buffer, buffer_size, "%s", update_error);
        return;
    }
    switch (error) {
    case OTA_AUTH_ERROR: snprintf(buffer, buffer_size, "%s", "Auth Failed"); break;
    case OTA_BEGIN_ERROR: snprintf(buffer, buffer_size, "%s", "Begin Failed"); break;
    case OTA_CONNECT_ERROR: snprintf(buffer, buffer_size, "%s", "Connect Failed"); break;
    case OTA_RECEIVE_ERROR: snprintf(buffer, buffer_size, "%s", "Receive Failed"); break;
    case OTA_END_ERROR: snprintf(buffer, buffer_size, "%s", "End Failed"); break;
    default: snprintf(buffer, buffer_size, "%s", "Unknown Error"); break;
    }
}

bool render_display() {
    bool ota_in_progress = false, ota_failed = false, ota_success = false;
    int ota_progress_percent = -1;
    int64_t ota_failure_display_until_us = 0;
    char ota_error_reason[lcdColumns + 1] = "";

    if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) != pdTRUE) return false;
    ota_in_progress = SystemState::ota_in_progress;
    ota_failed = SystemState::ota_failed;
    ota_success = SystemState::ota_success;
    ota_progress_percent = SystemState::ota_progress_percent;
    ota_failure_display_until_us = SystemState::ota_failure_display_until_us;
    ota_copy_reason(ota_error_reason, sizeof(ota_error_reason), SystemState::ota_error_reason);
    xSemaphoreGive(SystemState::ota_mutex);

    int64_t now_us = esp_timer_get_time();
    if (!ota_in_progress && !ota_failed && !ota_success) return false;

    if (ota_failed && ota_failure_display_until_us > 0 && now_us >= ota_failure_display_until_us) {
        if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
            SystemState::ota_failed = false;
            SystemState::ota_progress_percent = -1;
            SystemState::ota_error_reason[0] = '\0';
            SystemState::ota_failure_display_until_us = 0;
            xSemaphoreGive(SystemState::ota_mutex);
        }
        return false;
    }

    if (ota_in_progress) {
        char progress_line[lcdColumns + 1];
        unsigned pct = ota_progress_percent < 0 ? 0u : (ota_progress_percent > 100 ? 100u : static_cast<unsigned>(ota_progress_percent));
        snprintf(progress_line, sizeof(progress_line), "%u%% complete", pct);
        DisplayManager::display_line(1, "OTA update started");
        DisplayManager::display_line(2, progress_line);
        DisplayManager::display_line(3, "Uploading firmware");
        return true;
    }

    if (ota_success) {
        DisplayManager::display_line(1, "OTA successful");
        DisplayManager::display_line(2, "100% complete");
        DisplayManager::display_line(3, "Rebooting in 5 sec");
        return true;
    }

    DisplayManager::display_line(1, "OTA failed");
    DisplayManager::display_line(2, ota_error_reason[0] == '\0' ? "Unknown reason" : ota_error_reason);
    DisplayManager::display_line(3, "Resuming in 10 sec");
    return true;
}

void service_task(void *parameter) {
    if (isLoggingEnabled) ESP_LOGI(TAG, "OTA service task started on port %u", static_cast<unsigned int>(OTA_Port));
    for (;;) {
        ArduinoOTA.handle();
        bool should_reboot = false;
        TickType_t loop_delay_ticks = pdMS_TO_TICKS(20);
        if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
            if (SystemState::ota_success && SystemState::ota_reboot_at_us > 0 && esp_timer_get_time() >= SystemState::ota_reboot_at_us)
                should_reboot = true;
            xSemaphoreGive(SystemState::ota_mutex);
        }
        vTaskDelay(loop_delay_ticks);
        if (should_reboot) esp_restart();
    }
}

void setup() {
    if (!supportForOTEUpdates) return;
    
    DisplayManager::display_line(1, "Setup OTA");
    DisplayManager::display_line(2, "");

    if (xSemaphoreTake(SystemState::ota_mutex, portMAX_DELAY) == pdTRUE) {
        SystemState::ota_in_progress = false;
        SystemState::ota_failed = false;
        SystemState::ota_success = false;
        SystemState::ota_progress_percent = -1;
        SystemState::ota_failure_display_until_us = 0;
        SystemState::ota_reboot_at_us = 0;
        SystemState::ota_error_reason[0] = '\0';
        xSemaphoreGive(SystemState::ota_mutex);
    }
    Network.begin();
    ArduinoOTA.setPort(OTA_Port);
    ArduinoOTA.setHostname(DeviceName);
    ArduinoOTA.setPassword(OTA_Password);
    ArduinoOTA.setRebootOnSuccess(false);
    ArduinoOTA.onStart([]() {
        if (isLoggingEnabled) ESP_LOGI(TAG, "OTA update started (listening on port %u)", static_cast<unsigned>(OTA_Port));
        ota_set_running_state(0, 1);
    });
    ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
        static int last_pct = -1;
        int pct = total == 0 ? 0 : static_cast<int>((progress * 100U) / total);
        if (pct / 10 != last_pct / 10) {
            if (isLoggingEnabled) ESP_LOGI(TAG, "OTA progress: %d%%", pct);
            last_pct = pct;
        }
        ota_set_running_state(progress, total);
    });
    ArduinoOTA.onEnd([]() {
        if (isLoggingEnabled) ESP_LOGI(TAG, "OTA update successful, rebooting soon...");
        ota_set_success_state();
    });
    ArduinoOTA.onError([](ota_error_t error) {
        char reason[lcdColumns + 1];
        format_ota_error_reason(error, reason, sizeof(reason));
        ESP_LOGE(TAG, "OTA error: %s", reason);
        ota_set_failure_state(reason);
    });
    ArduinoOTA.begin();
    xTaskCreatePinnedToCore(service_task, "ota_service", 8192, nullptr, 22, nullptr, 0);
}

} // namespace OTAManager
