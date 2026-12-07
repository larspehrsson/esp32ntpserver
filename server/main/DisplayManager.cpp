#include "DisplayManager.h"
#include "SystemState.h"
#include "OTAManager.h"
#include "ESP32TimeServerSettings.h"
#include <cstring>
#include <cstdio>
#include "esp_log.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#include "hd44780.h"
#include "pcf8574.h"
#include "Arduino.h"

namespace DisplayManager {

static const char *TAG = "DisplayManager";

static constexpr i2c_port_t LCD_I2C_PORT = I2C_NUM_0;
static constexpr gpio_num_t LCD_I2C_SDA_GPIO = GPIO_NUM_8;
static constexpr gpio_num_t LCD_I2C_SCL_GPIO = GPIO_NUM_7;

static i2c_dev_t s_lcd_io{};
static uint8_t s_lcd_addr = 0;
static bool s_lcd_ready = false;
static hd44780_t s_lcd{};
static char s_lcd_last_lines[lcdRows][lcdColumns + 1] = {};
static bool s_lcd_line_cached[lcdRows] = {};

static esp_err_t lcd_write_i2c(const hd44780_t *lcd, uint8_t data) {
    (void)lcd;
    return pcf8574_port_write(&s_lcd_io, data);
}

static void init_lcd_descriptor() {
    memset(&s_lcd, 0, sizeof(s_lcd));
    s_lcd.write_cb = lcd_write_i2c;
    s_lcd.font = HD44780_FONT_5X8;
    s_lcd.lines = lcdRows;
    s_lcd.pins.rs = 0;
    s_lcd.pins.e = 2;
    s_lcd.pins.d4 = 4;
    s_lcd.pins.d5 = 5;
    s_lcd.pins.d6 = 6;
    s_lcd.pins.d7 = 7;
    s_lcd.pins.bl = 3;
    s_lcd.backlight = true;
}

void display_line(uint8_t row, const char *text) {
    if (!supportForLiquidCrystalDisplay) return;

    char padded[lcdColumns + 1];
    memset(padded, ' ', sizeof(padded) - 1);
    padded[lcdColumns] = '\0';

    if (text != nullptr) {
        size_t len = strlen(text);
        if (len > lcdColumns) len = lcdColumns;
        memcpy(padded, text, len);
    }

    if (!s_lcd_ready) {
        if (isLoggingEnabled) ESP_LOGW(TAG, "LCD not ready for row %u", row);
        return;
    }

    if (SystemState::lcd_mutex != nullptr)
        xSemaphoreTake(SystemState::lcd_mutex, portMAX_DELAY);

    if (row < lcdRows && s_lcd_line_cached[row] && strcmp(s_lcd_last_lines[row], padded) == 0) {
        if (SystemState::lcd_mutex != nullptr)
            xSemaphoreGive(SystemState::lcd_mutex);
        return;
    }

    esp_err_t err = hd44780_gotoxy(&s_lcd, 0, row);
    if (err != ESP_OK) {
        if (isLoggingEnabled) ESP_LOGE(TAG, "hd44780_gotoxy failed: %s", esp_err_to_name(err));
        if (SystemState::lcd_mutex != nullptr)
            xSemaphoreGive(SystemState::lcd_mutex);
        return;
    }

    err = hd44780_puts(&s_lcd, padded);
    if (err != ESP_OK) {
        if (isLoggingEnabled) ESP_LOGE(TAG, "hd44780_puts failed: %s", esp_err_to_name(err));
    } else if (row < lcdRows) {
        memcpy(s_lcd_last_lines[row], padded, sizeof(s_lcd_last_lines[row]));
        s_lcd_line_cached[row] = true;
    }

    if (SystemState::lcd_mutex != nullptr)
        xSemaphoreGive(SystemState::lcd_mutex);
}

static esp_err_t lcd_try_device_address(uint8_t address) {
    uint8_t port_state = 0;
    memset(&s_lcd_io, 0, sizeof(s_lcd_io));
    esp_err_t err = pcf8574_init_desc(&s_lcd_io, address, LCD_I2C_PORT, LCD_I2C_SDA_GPIO, LCD_I2C_SCL_GPIO);
    if (err != ESP_OK) return err;

    err = pcf8574_port_read(&s_lcd_io, &port_state);
    if (err != ESP_OK) {
        pcf8574_free_desc(&s_lcd_io);
        memset(&s_lcd_io, 0, sizeof(s_lcd_io));
        return err;
    }
    s_lcd_addr = address;
    return ESP_OK;
}

static esp_err_t setup_lcd() {
    init_lcd_descriptor();
    esp_err_t err = i2cdev_init();
    if (err != ESP_OK) return err;
    err = lcd_try_device_address(lcdI2CAddressPrimary);
    if (err != ESP_OK) err = lcd_try_device_address(lcdI2CAddressSecondary);
    if (err != ESP_OK) return err;
    err = hd44780_init(&s_lcd);
    if (err != ESP_OK) return err;
    err = hd44780_switch_backlight(&s_lcd, true);
    if (err != ESP_OK) return err;
    err = hd44780_control(&s_lcd, true, false, false);
    if (err != ESP_OK) return err;
    err = hd44780_clear(&s_lcd);
    if (err != ESP_OK) return err;
    s_lcd_ready = true;
    return ESP_OK;
}

void setup() {
    if (!supportForLiquidCrystalDisplay) return;
    if (setup_lcd() == ESP_OK) {
        display_line(0, "ESP32 Time Server");
        display_line(1, "");
        display_line(2, "");
        display_line(3, "");
    } else if (isLoggingEnabled) {
        ESP_LOGE(TAG, "LCD setup failed");
    }
}

void setup_up_time_button() {
    if (supportForAnUpTimeRestartButton) {
        gpio_config_t config{};
        config.pin_bit_mask = 1ULL << upTimeRestartPin;
        config.mode = GPIO_MODE_INPUT;
        config.pull_up_en = GPIO_PULLUP_ENABLE;
        config.pull_down_en = GPIO_PULLDOWN_DISABLE;
        config.intr_type = GPIO_INTR_DISABLE;
        ESP_ERROR_CHECK(gpio_config(&config));
    }
}

bool check_uptime_request() {
    if (!supportForAnUpTimeRestartButton) return false;
    static bool button_was_pressed = false;
    static uint32_t button_press_start_ms = 0;
    bool button_pressed = gpio_get_level(static_cast<gpio_num_t>(upTimeRestartPin)) == 0;
    if (button_pressed) {
        vTaskDelay(pdMS_TO_TICKS(10));
        button_pressed = gpio_get_level(static_cast<gpio_num_t>(upTimeRestartPin)) == 0;
    }
    if (!button_pressed) {
        button_was_pressed = false;
        button_press_start_ms = 0;
        return false;
    }
    if (!button_was_pressed) {
        button_was_pressed = true;
        button_press_start_ms = millis();
    } else if (millis() - button_press_start_ms >= holdUpTimeRestartButtonForThisManySecondsToTriggerAReset * 1000UL) {
        if (isLoggingEnabled) ESP_LOGI(TAG, "Up time/reset button restart requested.");
        esp_restart();
    }
    return true;
}

void format_local_date_time(time_t utc_time, char *date_string, size_t date_size, char *time_string, size_t time_size) {
    struct tm local_tm{};
    localtime_r(&utc_time, &local_tm);
    snprintf(date_string, date_size, "%04d-%02d-%02d", local_tm.tm_year + 1900, local_tm.tm_mon + 1, local_tm.tm_mday);
    char zone[8] = "";
    if (displayTimeZone) strftime(zone, sizeof(zone), "%Z", &local_tm);
    if (displayTimeZone && zone[0] != '\0') {
        snprintf(time_string, time_size, "%02d:%02d:%02d %s", local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec, zone);
    } else {
        snprintf(time_string, time_size, "%02d:%02d:%02d", local_tm.tm_hour, local_tm.tm_min, local_tm.tm_sec);
    }
}

void get_uptime(char *buffer, size_t buffer_size) {
    uint64_t total_seconds = static_cast<uint64_t>(esp_timer_get_time() / 1000000ULL);
    uint64_t days = total_seconds / 86400ULL;
    total_seconds %= 86400ULL;
    uint64_t hours = total_seconds / 3600ULL;
    total_seconds %= 3600ULL;
    uint64_t minutes = total_seconds / 60ULL;
    uint64_t seconds = total_seconds % 60ULL;
    snprintf(buffer, buffer_size, "%llu %02llu:%02llu:%02llu", days, hours, minutes, seconds);
}

void update_task(void *parameter) {
    int previous_top_line_message = -1;
    int previous_second = -1;
    int display_uptime_seconds_counter = 0;

    for (;;) {
        if (OTAManager::render_display()) {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        time_t now_utc = time(nullptr);
        struct tm utc_tm{};
        gmtime_r(&now_utc, &utc_tm);

        if (utc_tm.tm_sec != previous_second) {
            previous_second = utc_tm.tm_sec;
            if (check_uptime_request())
                display_uptime_seconds_counter = upTimeDisplayWillStayActiveForThisManySeconds;

            int required_top_line_message = 1;
            if (display_uptime_seconds_counter > 0) required_top_line_message = 4;
            else if (SystemState::safe_guard_tripped) required_top_line_message = 3;
            else if (SystemState::time_setting_in_progress) required_top_line_message = 2;

            if (required_top_line_message != previous_top_line_message) {
                const char *top_line_message = "ESP32 Time Server";
                if (required_top_line_message == 2) top_line_message = "ESP32 Time Server *";
                else if (required_top_line_message == 3) top_line_message = "ESP32 Time Server **";
                else if (required_top_line_message == 4) top_line_message = "ESP32 Time Server's";
                display_line(0, top_line_message);
                previous_top_line_message = required_top_line_message;
            }

            if (display_uptime_seconds_counter > 0) {
                char uptime_buffer[lcdColumns + 1];
                char centered[lcdColumns + 1];
                memset(centered, ' ', lcdColumns); centered[lcdColumns] = '\0';
                get_uptime(uptime_buffer, sizeof(uptime_buffer));
                size_t uptime_len = strlen(uptime_buffer);
                int left_pad = static_cast<int>((lcdColumns - uptime_len) / 2);
                if (left_pad < 0) left_pad = 0;
                if (uptime_len > lcdColumns) uptime_len = lcdColumns;
                memcpy(centered + left_pad, uptime_buffer, uptime_len);
                display_line(1, "up time is");
                display_line(2, centered);
                display_line(3, " days hrs:mins:secs");
                display_uptime_seconds_counter--;
            } else {
                char date_line[16]; char time_line[24];
                format_local_date_time(now_utc, date_line, sizeof(date_line), time_line, sizeof(time_line));
                display_line(1, date_line);
                display_line(2, time_line);
                display_line(3, SystemState::ip_address);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

} // namespace DisplayManager
