#include "GPSManager.h"
#include "SystemState.h"
#include "DisplayManager.h"
#include "TimeManager.h"
#include "Metrics.h"
#include "TimingRules.h"
#include "ESP32TimeServerSettings.h"
#include "SparkFun_u-blox_GNSS_v3.h"
#include "HardwareSerial.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "nvs.h"
#include "Arduino.h"
#include <vector>
#include <cstring>
#include <cstdio>

namespace GPSManager
{

    static const char *TAG = "GPSManager";

    static HardwareSerial s_gps_serial(1);
    static SFE_UBLOX_GNSS_SERIAL s_gps;
    static bool s_gps_required_assume_success = false;

    static uint32_t s_gps_target_baud = 0;
    static bool s_attempt_no_signal_recovery = true;

    static constexpr char GPS_NVS_NAMESPACE[] = "gps_state";
    static constexpr char GPS_NVS_KEY_ID_TYPE[] = "id_type";
    static constexpr char GPS_NVS_KEY_ID_VALUE[] = "id_value";
    static constexpr char GPS_NVS_KEY_MAX_BAUD[] = "max_baud";
    static constexpr char GPS_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY[] = "no_sig_rcv";

    static constexpr char GPS_ID_TYPE_UNIQID[] = "uniqid";
    static constexpr char GPS_ID_TYPE_MODULE_FP[] = "module_fp";
    static constexpr char GPS_ID_TYPE_GENERIC[] = "generic";
    static constexpr char GPS_ID_VALUE_UNDETERMINED[] = "undetermined_gps_board";

    struct gps_identity_t
    {
        bool valid = false;
        char type[16] = "";
        char value[96] = "";
    };

    struct gps_nvs_data_t
    {
        bool has_id_type = false;
        char id_type[16] = "";
        char id_value[96] = "";
        uint32_t max_baud = 0;
        bool has_attempt_no_signal_recovery = false;
        bool attempt_no_signal_recovery = true;
    };

    struct nmea_rmc_time_t
    {
        int year = 0;
        int month = 0;
        int day = 0;
        int hour = 0;
        int minute = 0;
        int second = 0;
    };

    static uint32_t get_highest_candidate_gps_baud() { return 921600; }

    static void build_candidate_baud_rates(std::vector<uint32_t> &out, uint32_t preferred_baud)
    {
        static constexpr uint32_t all_candidate_baud_rates[] = {921600, 460800, 230400, 115200, 57600, 38400, 19200, 9600, 4800};
        out.clear();
        if (preferred_baud > 0)
            out.push_back(preferred_baud);
        for (auto br : all_candidate_baud_rates)
            if (br != preferred_baud)
                out.push_back(br);
    }

    static bool load_gps_nvs_data(gps_nvs_data_t *data)
    {
        if (data == nullptr)
            return false;
        *data = gps_nvs_data_t{};
        nvs_handle_t handle = 0;
        esp_err_t err = nvs_open(GPS_NVS_NAMESPACE, NVS_READONLY, &handle);
        if (err == ESP_ERR_NVS_NOT_FOUND)
            return true;
        if (err != ESP_OK)
            return false;
        size_t type_length = 0;
        err = nvs_get_str(handle, GPS_NVS_KEY_ID_TYPE, nullptr, &type_length);
        if (err == ESP_OK && type_length > 0)
        {
            if (type_length > sizeof(data->id_type))
                type_length = sizeof(data->id_type);
            if (nvs_get_str(handle, GPS_NVS_KEY_ID_TYPE, data->id_type, &type_length) == ESP_OK)
                data->has_id_type = data->id_type[0] != '\0';
        }
        size_t value_length = 0;
        err = nvs_get_str(handle, GPS_NVS_KEY_ID_VALUE, nullptr, &value_length);
        if (err == ESP_OK && value_length > 0)
        {
            if (value_length > sizeof(data->id_value))
                value_length = sizeof(data->id_value);
            (void)nvs_get_str(handle, GPS_NVS_KEY_ID_VALUE, data->id_value, &value_length);
        }
        (void)nvs_get_u32(handle, GPS_NVS_KEY_MAX_BAUD, &data->max_baud);
        uint8_t attempt_no_signal_recovery = 0;
        err = nvs_get_u8(handle, GPS_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY, &attempt_no_signal_recovery);
        if (err == ESP_OK)
        {
            data->has_attempt_no_signal_recovery = true;
            data->attempt_no_signal_recovery = attempt_no_signal_recovery != 0;
        }
        nvs_close(handle);
        return true;
    }

    static bool save_gps_nvs_data(const gps_identity_t &identity, uint32_t max_baud)
    {
        if (!identity.valid || identity.type[0] == '\0' || identity.value[0] == '\0' || max_baud == 0)
            return false;
        nvs_handle_t handle = 0;
        esp_err_t err = nvs_open(GPS_NVS_NAMESPACE, NVS_READWRITE, &handle);
        if (err != ESP_OK)
            return false;
        err = nvs_set_str(handle, GPS_NVS_KEY_ID_TYPE, identity.type);
        if (err == ESP_OK)
            err = nvs_set_str(handle, GPS_NVS_KEY_ID_VALUE, identity.value);
        if (err == ESP_OK)
            err = nvs_set_u32(handle, GPS_NVS_KEY_MAX_BAUD, max_baud);
        if (err == ESP_OK)
            err = nvs_commit(handle);
        nvs_close(handle);
        return err == ESP_OK;
    }

    static bool save_attempt_no_signal_recovery_setting(bool enabled)
    {
        nvs_handle_t handle = 0;
        esp_err_t err = nvs_open(GPS_NVS_NAMESPACE, NVS_READWRITE, &handle);
        if (err != ESP_OK)
            return false;
        err = nvs_set_u8(handle, GPS_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY, enabled ? 1U : 0U);
        if (err == ESP_OK)
            err = nvs_commit(handle);
        nvs_close(handle);
        return err == ESP_OK;
    }

    static void clear_gps_nvs_data()
    {
        nvs_handle_t handle = 0;
        esp_err_t err = nvs_open(GPS_NVS_NAMESPACE, NVS_READWRITE, &handle);
        if (err != ESP_OK)
            return;
        nvs_erase_key(handle, GPS_NVS_KEY_ID_TYPE);
        nvs_erase_key(handle, GPS_NVS_KEY_ID_VALUE);
        nvs_erase_key(handle, GPS_NVS_KEY_MAX_BAUD);
        nvs_erase_key(handle, GPS_NVS_KEY_ATTEMPT_NO_SIGNAL_RECOVERY);
        (void)nvs_commit(handle);
        nvs_close(handle);
    }

    static gps_identity_t query_gps_identity()
    {
        gps_identity_t identity{};
        UBX_SEC_UNIQID_data_t unique_chip_data{};
        if (s_gps.getUniqueChipId(&unique_chip_data, 2000))
        {
            const char *unique_chip_id = s_gps.getUniqueChipIdStr(&unique_chip_data, 2000);
            if (unique_chip_id != nullptr && unique_chip_id[0] != '\0')
            {
                snprintf(identity.type, sizeof(identity.type), "%s", GPS_ID_TYPE_UNIQID);
                snprintf(identity.value, sizeof(identity.value), "%s", unique_chip_id);
                identity.valid = true;
                return identity;
            }
        }
        if (s_gps.getModuleInfo(2000))
        {
            const char *module_name = s_gps.getModuleName(2000);
            const char *firmware_type = s_gps.getFirmwareType(2000);
            uint8_t firmware_high = s_gps.getFirmwareVersionHigh(2000);
            uint8_t firmware_low = s_gps.getFirmwareVersionLow(2000);
            uint8_t protocol_high = s_gps.getProtocolVersionHigh(2000);
            uint8_t protocol_low = s_gps.getProtocolVersionLow(2000);
            if (module_name != nullptr && module_name[0] != '\0')
            {
                snprintf(identity.type, sizeof(identity.type), "%s", GPS_ID_TYPE_MODULE_FP);
                snprintf(identity.value, sizeof(identity.value), "%s|%s|FW%u.%u|PR%u.%u", module_name, firmware_type == nullptr ? "" : firmware_type, (unsigned)firmware_high, (unsigned)firmware_low, (unsigned)protocol_high, (unsigned)protocol_low);
                identity.valid = true;
                return identity;
            }
        }
        snprintf(identity.type, sizeof(identity.type), "%s", GPS_ID_TYPE_GENERIC);
        snprintf(identity.value, sizeof(identity.value), "%s", GPS_ID_VALUE_UNDETERMINED);
        identity.valid = true;
        return identity;
    }

    static bool gps_identity_matches(const gps_nvs_data_t &stored, const gps_identity_t &current)
    {
        if (!stored.has_id_type || !current.valid)
            return false;
        return strcmp(stored.id_type, current.type) == 0 && strcmp(stored.id_value, current.value) == 0;
    }

    static const char *fix_type_to_text(uint8_t fix_type)
    {
        switch (fix_type)
        {
        case 1:
            return "Dead reckoning";
        case 2:
            return "2D";
        case 3:
            return "3D";
        case 4:
            return "GNSS + Dead reckoning";
        case 5:
            return "Date and time";
        default:
            return "No fix";
        }
    }

    static bool get_nmea_field(const char *sentence, int field_index, char *output, size_t output_size)
    {
        if (sentence == nullptr || output == nullptr || output_size == 0 || field_index < 0)
            return false;
        const char *cursor = sentence;
        if (*cursor == '$')
            cursor++;
        int current_field = 0;
        const char *field_start = cursor;
        while (true)
        {
            char current = *cursor;
            bool is_delimiter = (current == ',') || (current == '*') || (current == '\0') || (current == '\r') || (current == '\n');
            if (is_delimiter)
            {
                if (current_field == field_index)
                {
                    size_t length = static_cast<size_t>(cursor - field_start);
                    if (length >= output_size)
                        length = output_size - 1;
                    memcpy(output, field_start, length);
                    output[length] = '\0';
                    return true;
                }
                if (current != ',')
                    break;
                current_field++;
                cursor++;
                field_start = cursor;
                continue;
            }
            cursor++;
        }
        output[0] = '\0';
        return false;
    }

    static bool parse_nmea_rmc_sentence(const char *sentence, nmea_rmc_time_t *time_data)
    {
        if (sentence == nullptr || time_data == nullptr)
            return false;
        char sentence_type[16] = "";
        if (!get_nmea_field(sentence, 0, sentence_type, sizeof(sentence_type)))
            return false;
        size_t sentence_type_len = strlen(sentence_type);
        if (sentence_type_len < 3 || strcmp(sentence_type + sentence_type_len - 3, "RMC") != 0)
            return false;
        char status_field[4] = "";
        if (!get_nmea_field(sentence, 2, status_field, sizeof(status_field)))
            return false;
        if (status_field[0] != 'A')
            return false;
        char time_field[16] = "";
        char date_field[16] = "";
        if (!get_nmea_field(sentence, 1, time_field, sizeof(time_field)) || !get_nmea_field(sentence, 9, date_field, sizeof(date_field)))
            return false;
        if (strlen(time_field) < 6 || strlen(date_field) < 6)
            return false;
        auto parse_2 = [](const char *t, int &v)
        { if (!isdigit(t[0]) || !isdigit(t[1])) return false; v = (t[0]-'0')*10 + (t[1]-'0'); return true; };
        int h, m, s, D, M, Y2;
        if (!parse_2(time_field, h) || !parse_2(time_field + 2, m) || !parse_2(time_field + 4, s) || !parse_2(date_field, D) || !parse_2(date_field + 2, M) || !parse_2(date_field + 4, Y2))
            return false;
        int year = 2000 + Y2;
        if (year <= 2022 || M < 1 || M > 12 || D < 1 || D > 31 || h < 0 || h > 23 || m < 0 || m > 59 || s < 0 || s > 60)
            return false;
        time_data->year = year;
        time_data->month = M;
        time_data->day = D;
        time_data->hour = h;
        time_data->minute = m;
        time_data->second = s;
        return true;
    }

    static bool nmea_checksum_ok(const char *s);

    static bool wait_for_nmea_rmc_time(nmea_rmc_time_t *time_data, uint32_t timeout_ms)
    {
        if (time_data == nullptr)
            return false;
        uint32_t start_ms = millis();
        char sentence[128] = "";
        size_t index = 0;
        bool collecting = false;
        while ((millis() - start_ms) < timeout_ms)
        {
            while (s_gps_serial.available() > 0)
            {
                int value = s_gps_serial.read();
                if (value < 0)
                    break;
                char ch = static_cast<char>(value);
                if (ch == '$')
                {
                    collecting = true;
                    index = 0;
                    sentence[index++] = ch;
                    continue;
                }
                if (!collecting)
                    continue;
                if (ch == '\r' || ch == '\n')
                {
                    sentence[index] = '\0';
                    // DEBUG only: GGA/GLL/RMC sentences contain the receiver's position.
                    if (isLoggingEnabled)
                        ESP_LOGD(TAG, "NMEA: %s", sentence);
                    if (nmea_checksum_ok(sentence) && parse_nmea_rmc_sentence(sentence, time_data))
                        return true;
                    collecting = false;
                    index = 0;
                    continue;
                }
                if (ch >= 32 && ch <= 126)
                {
                    if (index < sizeof(sentence) - 1)
                        sentence[index++] = ch;
                    else
                    {
                        collecting = false;
                        index = 0;
                    }
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        return false;
    }

    struct gps_probe_result_t
    {
        bool saw_data = false;
        size_t bytes_seen = 0;
        // NMEA sentence IDs seen, e.g. "$GNRMC $GNGGA". Only the IDs are kept:
        // the rest of a sentence can contain the receiver's position, and the
        // probe result is logged at INFO.
        char sentences[33] = "";
    };

    static gps_probe_result_t probe_gps_uart(uint32_t baud)
    {
        static constexpr uint16_t gpsProbeListenTimeMs = 1500;
        gps_probe_result_t result{};
        size_t ids_len = 0;
        int id_chars = -1; // characters of the current sentence ID, -1 outside one
        s_gps_serial.end();
        s_gps_serial.begin(baud, SERIAL_8N1, RXPin, TXPin);
        vTaskDelay(pdMS_TO_TICKS(150));
        uint32_t start_ms = millis();
        while ((millis() - start_ms) < gpsProbeListenTimeMs)
        {
            while (s_gps_serial.available() > 0)
            {
                int value = s_gps_serial.read();
                if (value < 0)
                    break;
                result.saw_data = true;
                result.bytes_seen++;
                char character = static_cast<char>(value);
                if (character == '$')
                {
                    // Room for a separator, '$' and a 5-character ID.
                    id_chars = -1;
                    if (ids_len + 7 < sizeof(result.sentences))
                    {
                        if (ids_len > 0)
                            result.sentences[ids_len++] = ' ';
                        result.sentences[ids_len++] = '$';
                        id_chars = 0;
                    }
                }
                else if (id_chars >= 0)
                {
                    // Letters only, so no digit can reach the log.
                    if (character >= 'A' && character <= 'Z' && id_chars < 5)
                    {
                        result.sentences[ids_len++] = character;
                        id_chars++;
                    }
                    else
                        id_chars = -1;
                }
                result.sentences[ids_len] = '\0';
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }
        return result;
    }

    static bool try_gps_begin(uint32_t baud, bool assume_success, bool *saw_serial_data)
    {
        static constexpr uint16_t gpsBeginMaxWaitMs = 2500;
        gps_probe_result_t probe_result = probe_gps_uart(baud);
        if (probe_result.saw_data && saw_serial_data != nullptr)
            *saw_serial_data = true;
        if (isLoggingEnabled)
            ESP_LOGI(TAG, "GPS probe at %lu baud: %u bytes seen, NMEA sentences: %s", (unsigned long)baud, (unsigned)probe_result.bytes_seen,
                     probe_result.sentences[0] != '\0' ? probe_result.sentences : "none");
        s_gps_serial.end();
        s_gps_serial.begin(baud, SERIAL_8N1, RXPin, TXPin);
        vTaskDelay(pdMS_TO_TICKS(150));
        bool begin_result = s_gps.begin(s_gps_serial, gpsBeginMaxWaitMs, assume_success);
        if (isLoggingEnabled)
            ESP_LOGI(TAG, "GPS begin at %lu baud with assume_success=%s -> %s", (unsigned long)baud, assume_success ? "true" : "false", begin_result ? "success" : "failed");
        return begin_result;
    }

    static bool set_gps_baud_rate(uint32_t gps_baud, int max_attempts, uint32_t initial_probe_baud = 0)
    {
        std::vector<uint32_t> candidate_baud_rates;
        uint32_t preferred_probe_baud = initial_probe_baud > 0 ? initial_probe_baud : gps_baud;
        build_candidate_baud_rates(candidate_baud_rates, preferred_probe_baud);
        bool saw_any_serial_data = false;
        SystemState::detected_gps_baud = 0;
        s_gps_required_assume_success = false;
        char baud_line[lcdColumns + 1];
        for (int attempt = 0; attempt < max_attempts; ++attempt)
        {
            if (isLoggingEnabled)
                ESP_LOGI(TAG, "GPS initialization attempt %d of %d", attempt + 1, max_attempts);
            for (uint32_t candidate_baud : candidate_baud_rates)
            {
                char dots[10] = "";
                for (int i = 0; i < (attempt % 4); i++)
                    strcat(dots, ".");
                char baud_tmp[40];
                snprintf(baud_tmp, sizeof(baud_tmp), "Baud: %lu %s", (unsigned long)candidate_baud, dots);
                strncpy(baud_line, baud_tmp, sizeof(baud_line) - 1);
                baud_line[sizeof(baud_line) - 1] = '\0';
                DisplayManager::display_line(2, baud_line);
                bool begin_without_assume = try_gps_begin(candidate_baud, false, &saw_any_serial_data);
                bool begin_with_assume = false;
                if (!begin_without_assume)
                    begin_with_assume = try_gps_begin(candidate_baud, true, &saw_any_serial_data);
                if (begin_without_assume || begin_with_assume)
                {
                    SystemState::detected_gps_baud = candidate_baud;
                    s_gps_required_assume_success = begin_with_assume;
                    if (candidate_baud != gps_baud)
                    {
                        bool baud_change_command_reported_success = s_gps.setSerialRate(gps_baud);
                        vTaskDelay(pdMS_TO_TICKS(200));
                        bool reconnect_without_assume = try_gps_begin(gps_baud, false, &saw_any_serial_data);
                        bool reconnect_with_assume = false;
                        if (!reconnect_without_assume)
                            reconnect_with_assume = try_gps_begin(gps_baud, true, &saw_any_serial_data);
                        if (reconnect_without_assume || reconnect_with_assume)
                        {
                            SystemState::detected_gps_baud = gps_baud;
                            s_gps_required_assume_success = reconnect_with_assume;
                        }
                        else
                        {
                            if (baud_change_command_reported_success && rebootIfGpsBaudChangeCommandSucceedsButImmediateReconnectFails)
                            {
                                DisplayManager::display_line(1, "GPS baud changed");
                                DisplayManager::display_line(2, "Rebooting...");
                                vTaskDelay(pdMS_TO_TICKS(1000));
                                esp_restart();
                            }
                        }
                    }
                    return true;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(2000));
        }
        return false;
    }

    static bool configure_gps_outputs(bool *uart1_output_set_result)
    {
        bool i2c_output_disabled = s_gps.setI2COutput(0);
        bool uart1_output_set = s_gps.setUART1Output(COM_TYPE_UBX | COM_TYPE_NMEA);
        bool uart2_output_disabled = s_gps.setUART2Output(0);
        if (uart1_output_set_result != nullptr)
            *uart1_output_set_result = uart1_output_set;
        return uart1_output_set;
    }

    static bool perform_extended_no_signal_recovery()
    {
        s_gps.factoryDefault();
        s_gps.hardReset();
        vTaskDelay(pdMS_TO_TICKS(1500));
        uint32_t recovery_target_baud = s_gps_target_baud > 0 ? s_gps_target_baud : get_highest_candidate_gps_baud();
        if (!set_gps_baud_rate(recovery_target_baud, 3))
            return false;
        bool uart1_output_set = false;
        configure_gps_outputs(&uart1_output_set);
        SystemState::use_nmea_fallback = s_gps_required_assume_success || !uart1_output_set;
        return true;
    }

    static void halt_with_display(const char *line1, const char *line2, const char *line3)
    {
        DisplayManager::display_line(1, line1);
        DisplayManager::display_line(2, line2);
        DisplayManager::display_line(3, line3);
        while (true)
            vTaskDelay(pdMS_TO_TICKS(1000));
    }

    // ---- NMEA receiver status (fallback mode) -------------------------------
    // Reads fix quality, satellite counts and DOP from GGA/GSA/GSV for
    // /api/metrics. Position fields are never parsed. Integer-only parsing
    // keeps stack use low in the GPS task.

    static void discard_stale_gps_input()
    {
        // The UART buffer isn't flushed when it fills, so after an idle period
        // it can hold sentences that are seconds or minutes old.
        while (s_gps_serial.available() > 0)
            s_gps_serial.read();
    }

    static int hex_digit(char c)
    {
        if (c >= '0' && c <= '9')
            return c - '0';
        if (c >= 'A' && c <= 'F')
            return c - 'A' + 10;
        if (c >= 'a' && c <= 'f')
            return c - 'a' + 10;
        return -1;
    }

    static bool nmea_checksum_ok(const char *s)
    {
        if (s == nullptr || s[0] != '$')
            return false;
        uint8_t sum = 0;
        const char *p = s + 1;
        for (; *p != '\0' && *p != '*'; ++p)
            sum ^= static_cast<uint8_t>(*p);
        if (*p != '*')
            return false;
        int hi = hex_digit(p[1]), lo = (hi < 0) ? -1 : hex_digit(p[2]);
        return lo >= 0 && sum == ((hi << 4) | lo);
    }

    // "123" -> 123; -1 for empty or malformed fields.
    static int parse_nmea_uint(const char *t)
    {
        if (t == nullptr || *t == '\0')
            return -1;
        int v = 0;
        for (const char *p = t; *p != '\0'; ++p)
        {
            if (*p < '0' || *p > '9' || v > 9999)
                return -1;
            v = v * 10 + (*p - '0');
        }
        return v;
    }

    // "2.77" -> 277 (value x100); -1 for empty or malformed fields.
    static int32_t parse_nmea_x100(const char *t)
    {
        if (t == nullptr || *t < '0' || *t > '9')
            return -1;
        int32_t whole = 0, frac = 0;
        int frac_digits = 0;
        const char *p = t;
        for (; *p >= '0' && *p <= '9'; ++p)
        {
            if (whole > 100000)
                return -1;
            whole = whole * 10 + (*p - '0');
        }
        if (*p == '.')
            for (++p; *p >= '0' && *p <= '9'; ++p)
                if (frac_digits < 2)
                {
                    frac = frac * 10 + (*p - '0');
                    frac_digits++;
                }
        if (*p != '\0')
            return -1;
        for (; frac_digits < 2; frac_digits++)
            frac *= 10;
        return whole * 100 + frac;
    }

    static constexpr int kGsvTalkers = 7;

    static int gsv_talker_index(const char *type)
    {
        static const char talkers[kGsvTalkers][3] = {"GP", "GL", "GA", "GB", "BD", "GQ", "GI"};
        for (int i = 0; i < kGsvTalkers; ++i)
            if (type[0] == talkers[i][0] && type[1] == talkers[i][1])
                return i;
        return -1;
    }

    struct nmea_status_t
    {
        int gga_quality = -1;
        int sats_used = -1;
        int32_t hdop_x100 = -1;
        int gsa_mode = -1;
        int32_t pdop_x100 = -1;
        int16_t in_view[kGsvTalkers] = {-1, -1, -1, -1, -1, -1, -1};
    };

    static void handle_nmea_status_sentence(const char *s, nmea_status_t &st)
    {
        if (!nmea_checksum_ok(s))
            return;
        char type[8] = "";
        char f[12] = "";
        if (!get_nmea_field(s, 0, type, sizeof(type)))
            return;
        size_t len = strlen(type);
        if (len != 5)
            return;
        const char *kind = type + 2;
        if (strcmp(kind, "GGA") == 0)
        {
            // 6 fix quality, 7 satellites used, 8 HDOP. Fields 1-5 (time, position) are skipped.
            if (get_nmea_field(s, 6, f, sizeof(f)))
                st.gga_quality = parse_nmea_uint(f);
            if (get_nmea_field(s, 7, f, sizeof(f)))
                st.sats_used = parse_nmea_uint(f);
            if (get_nmea_field(s, 8, f, sizeof(f)))
                st.hdop_x100 = parse_nmea_x100(f);
        }
        else if (strcmp(kind, "GSA") == 0)
        {
            // 2 mode (1 none, 2 2D, 3 3D), 15 PDOP, 16 HDOP
            if (get_nmea_field(s, 2, f, sizeof(f)))
                st.gsa_mode = parse_nmea_uint(f);
            if (get_nmea_field(s, 15, f, sizeof(f)))
                st.pdop_x100 = parse_nmea_x100(f);
            if (st.hdop_x100 < 0 && get_nmea_field(s, 16, f, sizeof(f)))
                st.hdop_x100 = parse_nmea_x100(f);
        }
        else if (strcmp(kind, "GSV") == 0)
        {
            // 3 satellites in view for this constellation
            int idx = gsv_talker_index(type);
            if (idx >= 0 && get_nmea_field(s, 3, f, sizeof(f)))
            {
                int v = parse_nmea_uint(f);
                if (v >= 0 && v <= 99)
                    st.in_view[idx] = static_cast<int16_t>(v);
            }
        }
    }

    static bool read_nmea_status(uint32_t window_ms, Metrics::GnssSnapshot *out)
    {
        discard_stale_gps_input();
        nmea_status_t st;
        char sentence[100];
        size_t index = 0;
        bool collecting = false;
        uint32_t start_ms = millis();
        while ((millis() - start_ms) < window_ms)
        {
            while (s_gps_serial.available() > 0)
            {
                int value = s_gps_serial.read();
                if (value < 0)
                    break;
                char ch = static_cast<char>(value);
                if (ch == '$')
                {
                    collecting = true;
                    index = 0;
                    sentence[index++] = ch;
                }
                else if (!collecting)
                {
                    continue;
                }
                else if (ch == '\r' || ch == '\n')
                {
                    sentence[index] = '\0';
                    handle_nmea_status_sentence(sentence, st);
                    collecting = false;
                }
                else if (ch >= 32 && ch <= 126 && index < sizeof(sentence) - 1)
                {
                    sentence[index++] = ch;
                }
                else
                {
                    collecting = false; // garbage or oversized
                }
            }
            vTaskDelay(pdMS_TO_TICKS(20));
        }
        if (st.gga_quality < 0 && st.gsa_mode < 0)
            return false;

        Metrics::GnssSnapshot g{};
        g.valid = true;
        g.from_nmea = true;
        g.fix_ok = st.gga_quality > 0 || st.gsa_mode >= 2;
        if (st.gsa_mode >= 2 && st.gsa_mode <= 3)
            g.fix_type = static_cast<uint8_t>(st.gsa_mode);
        else if (st.gga_quality > 0)
            g.fix_type = (st.sats_used >= 4) ? 3 : 2;
        g.sats_used = static_cast<int16_t>(st.sats_used);
        int in_view = -1;
        for (int i = 0; i < kGsvTalkers; ++i)
            if (st.in_view[i] >= 0)
                in_view = (in_view < 0 ? 0 : in_view) + st.in_view[i];
        g.sats_in_view = static_cast<int16_t>(in_view);
        g.pdop_x100 = st.pdop_x100;
        g.hdop_x100 = st.hdop_x100;
        g.updated_us = esp_timer_get_time();
        *out = g;
        return true;
    }

    // Refresh the snapshot /api/metrics publishes. On failure the previous
    // snapshot is kept; its growing age shows it is stale.
    static void poll_gnss_snapshot()
    {
        Metrics::GnssSnapshot g{};
        if (SystemState::use_nmea_fallback)
        {
            if (read_nmea_status(1200UL, &g))
                Metrics::set_gnss(g);
            return;
        }
        if (s_gps.getPVT() && s_gps.packetUBXNAVPVT != nullptr)
        {
            const auto &pvt = s_gps.packetUBXNAVPVT->data;
            g.valid = true;
            g.fix_type = pvt.fixType;
            g.fix_ok = pvt.flags.bits.gnssFixOK;
            g.sats_used = pvt.numSV;
            g.pdop_x100 = pvt.pDOP;
            g.t_acc_ns = pvt.tAcc;
            g.time_resolved = pvt.valid.bits.fullyResolved ? 1 : 0;
            g.updated_us = esp_timer_get_time();
            Metrics::set_gnss(g);
        }
    }

    // ---- GNSS time sync ---------------------------------------------------------

    // The receiver sends RMC for UTC second N shortly after the PPS edge that
    // marks N (about 150 ms later at 9600 baud). So the edge is caught first,
    // and only an RMC that is read before the next edge labels it. A late RMC
    // could belong to the next second and would put the clock a second out.
    static constexpr int64_t kRmcWindowUs = 950000;
    // Whole-second disagreements in a row before the sanity check fails anyway.
    static constexpr int kMaxSecondMismatches = 10;

    enum class Acquire
    {
        Ok,
        NoPps,
        NoTime,
    };

    static Acquire acquire_nmea_candidate(time_t *candidate, int64_t *edge_us_out, int64_t *rmc_delay_us)
    {
        TimeManager::clear_pps_events();
        if (xSemaphoreTake(SystemState::pps_semaphore, pdMS_TO_TICKS(SystemState::PPS_WAIT_TIMEOUT_MS)) != pdTRUE)
            return Acquire::NoPps;
        const int64_t edge_us = __atomic_load_n(&SystemState::pps_edge_us, __ATOMIC_RELAXED);
        // Whatever is buffered predates this edge (the UART buffer is never
        // flushed on its own), so only sentences sent after it are read.
        discard_stale_gps_input();
        const int64_t remaining_us = kRmcWindowUs - (esp_timer_get_time() - edge_us);
        nmea_rmc_time_t t{};
        if (remaining_us <= 0 || !wait_for_nmea_rmc_time(&t, static_cast<uint32_t>(remaining_us / 1000)))
            return Acquire::NoTime;
        const int64_t delay_us = esp_timer_get_time() - edge_us;
        // A newer edge means this RMC may belong to it: the label would be ambiguous.
        if (delay_us > kRmcWindowUs || __atomic_load_n(&SystemState::pps_edge_us, __ATOMIC_RELAXED) != edge_us)
            return Acquire::NoTime;
        *candidate = TimeManager::epoch_from_utc(t.year, t.month, t.day, t.hour, t.minute, t.second);
        *edge_us_out = edge_us;
        *rmc_delay_us = delay_us;
        return Acquire::Ok;
    }

    // Only when allowFallbackProcessingWithoutPPS is set: the RMC time as read,
    // with no edge to align it to.
    static bool acquire_nmea_without_pps(time_t *candidate)
    {
        nmea_rmc_time_t t{};
        discard_stale_gps_input();
        if (!wait_for_nmea_rmc_time(&t, 3000UL))
            return false;
        *candidate = TimeManager::epoch_from_utc(t.year, t.month, t.day, t.hour, t.minute, t.second);
        return true;
    }

    static void handle_sanity_failure(const char *reason)
    {
        SystemState::safe_guard_tripped = true;
        if (isLoggingEnabled)
            ESP_LOGE(TAG, "GNSS time failed the sanity check (%s)%s", reason, rebootIfSanityCheckFails ? "; rebooting" : "");
        if (rebootIfSanityCheckFails)
        {
            vTaskDelay(pdMS_TO_TICKS(200));
            esp_restart();
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }

    void time_sync_task(void *parameter)
    {
        bool first_sync = true;
        bool have_previous = false;
        TimingRules::Candidate previous{0, 0};
        TimingRules::StepGuard guard(static_cast<int64_t>(safeguardThresholdInSeconds), kMaxSecondMismatches);
        uint32_t rmc_misses = 0;
        for (;;)
        {
            time_t candidate_time = 0;
            bool use_pps_alignment = false;
            int64_t edge_us = 0;
            int64_t rmc_delay_us = -1;
            if (SystemState::use_nmea_fallback)
            {
                Acquire result = acquire_nmea_candidate(&candidate_time, &edge_us, &rmc_delay_us);
                if (result == Acquire::NoPps)
                {
                    if (!allowFallbackProcessingWithoutPPS)
                    {
                        DisplayManager::display_line(2, "GPS PPS unavailable");
                        if (isLoggingEnabled)
                            ESP_LOGW(TAG, "PPS not received within %lu ms during NMEA resync; skipping cycle and retrying", (unsigned long)SystemState::PPS_WAIT_TIMEOUT_MS);
                        vTaskDelay(pdMS_TO_TICKS(1000));
                        continue;
                    }
                    if (!acquire_nmea_without_pps(&candidate_time))
                    {
                        vTaskDelay(pdMS_TO_TICKS(200));
                        continue;
                    }
                }
                else if (result == Acquire::NoTime)
                {
                    if (isLoggingEnabled && (rmc_misses++ % 30) == 0)
                        ESP_LOGW(TAG, "No valid RMC within %lld ms of a PPS edge (%lu misses); retrying", (long long)(kRmcWindowUs / 1000), (unsigned long)rmc_misses);
                    continue;
                }
                else
                {
                    use_pps_alignment = true;
                    rmc_misses = 0;
                }
            }
            else
            {
                TimeManager::clear_pps_events();
                if (xSemaphoreTake(SystemState::pps_semaphore, pdMS_TO_TICKS(SystemState::PPS_WAIT_TIMEOUT_MS)) != pdTRUE)
                {
                    if (!allowFallbackProcessingWithoutPPS)
                    {
                        DisplayManager::display_line(2, "GPS PPS unavailable");
                        if (isLoggingEnabled)
                            ESP_LOGW(TAG, "PPS not received within %lu ms; skipping cycle and retrying", (unsigned long)SystemState::PPS_WAIT_TIMEOUT_MS);
                        vTaskDelay(pdMS_TO_TICKS(1000));
                        continue;
                    }
                    SystemState::use_nmea_fallback = true;
                    continue;
                }
                if (!s_gps.getPVT() || !s_gps.getDateValid() || !s_gps.getTimeValid())
                    continue;
                int y = s_gps.getYear(), m = s_gps.getMonth(), d = s_gps.getDay(), h = s_gps.getHour(), mi = s_gps.getMinute(), s = s_gps.getSecond();
                if (y <= 2022 || m < 1 || m > 12 || d < 1 || d > 31 || h < 0 || h > 23 || mi < 0 || mi > 59 || s < 0 || s > 60)
                    continue;
                candidate_time = TimeManager::epoch_from_utc(y, m, d, h, mi, s) + 1;
                if (esp_log_level_get(TAG) >= ESP_LOG_INFO)
                    ESP_LOGI(TAG, "Parsed UBX UTC %04d-%02d-%02d %02d:%02d:%02d -> epoch %lld", y, m, d, h, mi, s, (long long)candidate_time);
                vTaskDelay(pdMS_TO_TICKS(200));
                TimeManager::clear_pps_events();
                if (xSemaphoreTake(SystemState::pps_semaphore, pdMS_TO_TICKS(SystemState::PPS_WAIT_TIMEOUT_MS)) != pdTRUE)
                {
                    SystemState::use_nmea_fallback = true;
                    continue;
                }
                edge_us = __atomic_load_n(&SystemState::pps_edge_us, __ATOMIC_RELAXED);
                use_pps_alignment = true;
            }

            // Decide whether to trust the reading before touching the clock.
            int64_t delta_us = 0;
            bool have_delta = false;
            if (use_pps_alignment && first_sync)
            {
                // No clock to compare with yet: require two readings that agree.
                const TimingRules::Candidate current{static_cast<int64_t>(candidate_time), edge_us};
                const bool agree = have_previous && TimingRules::candidates_agree(previous, current);
                previous = current;
                have_previous = true;
                if (!agree)
                    continue;
            }
            else if (use_pps_alignment)
            {
                // Compare with the running clock at the same PPS edge, to the microsecond.
                delta_us = static_cast<int64_t>(candidate_time) * 1000000LL - TimeManager::wall_us_at(edge_us);
                have_delta = true;
                const int64_t delta_s = TimingRules::nearest_second(delta_us);
                const TimingRules::Verdict verdict = guard.evaluate(delta_us);
                if (verdict == TimingRules::Verdict::Confirm)
                {
                    if (isLoggingEnabled)
                        ESP_LOGW(TAG, "GNSS time differs from the clock by %+lld s; waiting for the next reading to confirm", (long long)delta_s);
                    continue;
                }
                if (verdict == TimingRules::Verdict::Fail)
                {
                    handle_sanity_failure("confirmed whole-second difference beyond the threshold, or readings that keep disagreeing");
                    continue;
                }
                if (verdict == TimingRules::Verdict::Step && isLoggingEnabled)
                    ESP_LOGW(TAG, "Confirmed by two readings: stepping the clock by %+lld s", (long long)delta_s);
            }
            else if (!first_sync)
            {
                // No PPS alignment: whole-second comparison, as before.
                time_t delta = time(nullptr) - candidate_time;
                if (delta < -safeguardThresholdInSeconds || delta > safeguardThresholdInSeconds)
                {
                    handle_sanity_failure("no PPS; difference beyond the threshold");
                    continue;
                }
            }

            SystemState::time_setting_in_progress = true;
            if (xSemaphoreTake(SystemState::time_mutex, portMAX_DELAY) == pdTRUE)
            {
                int64_t elapsed_us = use_pps_alignment ? (esp_timer_get_time() - edge_us) : 0;
                if (elapsed_us < 0)
                    elapsed_us = 0;
                const int64_t candidate_us = static_cast<int64_t>(candidate_time) * 1000000LL;
                struct timeval tv{};
                tv.tv_sec = candidate_time + static_cast<time_t>(elapsed_us / 1000000LL);
                tv.tv_usec = static_cast<suseconds_t>(elapsed_us % 1000000LL);
                settimeofday(&tv, nullptr);
                if (use_pps_alignment)
                {
                    SystemState::store_time_reference(edge_us, candidate_us);
                    __atomic_store_n(&SystemState::last_locked_edge_wall_us, candidate_us, __ATOMIC_RELAXED);
                    __atomic_store_n(&SystemState::last_locked_edge_mono_us, edge_us, __ATOMIC_RELAXED);
                }
                else
                {
                    SystemState::store_time_reference(esp_timer_get_time(), candidate_us);
                }
                __atomic_store_n(&SystemState::ref_valid, true, __ATOMIC_RELAXED);
                SystemState::ntp_reference_time_64 = TimeManager::get_current_time_in_ntp64_format();
                SystemState::ntp_reference_valid = true;
                xSemaphoreGive(SystemState::time_mutex);
                SystemState::safe_guard_tripped = false;
                SystemState::time_setting_in_progress = false;
                SystemState::time_has_been_set = true;
                first_sync = false;
                have_previous = false;
                // An RMC is only accepted with status 'A' (valid fix).
                if (SystemState::use_nmea_fallback)
                    __atomic_store_n(&SystemState::last_gnss_fix_ok_mono_us, esp_timer_get_time(), __ATOMIC_RELAXED);
                if (s_attempt_no_signal_recovery)
                {
                    save_attempt_no_signal_recovery_setting(false);
                    s_attempt_no_signal_recovery = false;
                }
                Metrics::note_gps_sync();
                if (isLoggingEnabled)
                {
                    // RMC: how long after the PPS edge the RMC sentence arrived.
                    // Offset: the running clock's error at that edge.
                    if (rmc_delay_us >= 0 && have_delta)
                        ESP_LOGI(TAG, "GNSS sync: RMC %lld ms, offset %+lld us",
                                 (long long)(rmc_delay_us / 1000), (long long)delta_us);
                    else if (rmc_delay_us >= 0)
                        ESP_LOGI(TAG, "GNSS sync: RMC %lld ms, first sync, epoch %lld",
                                 (long long)(rmc_delay_us / 1000), (long long)candidate_time);
                    else
                        ESP_LOGI(TAG, "GNSS sync: no PPS, epoch %lld", (long long)candidate_time);
                    // The high-water mark only falls, so log it when it does.
                    static unsigned s_logged_headroom = 0;
                    unsigned headroom = static_cast<unsigned>(uxTaskGetStackHighWaterMark(nullptr));
                    if (headroom != s_logged_headroom)
                    {
                        ESP_LOGI(TAG, "GPS task stack headroom: %u bytes", headroom);
                        s_logged_headroom = headroom;
                    }
                }
                // Wait until the next resync, refreshing the GNSS snapshot
                // that /api/metrics publishes. The receiver is only ever
                // accessed from this task.
                const int64_t wait_until_us = esp_timer_get_time() +
                    static_cast<int64_t>(periodicGPSRefreshEveryThisNumberOfMinutes) * 60LL * 1000000LL;
                for (;;)
                {
                    poll_gnss_snapshot();
                    int64_t remaining_ms = (wait_until_us - esp_timer_get_time()) / 1000;
                    if (remaining_ms <= 0)
                        break;
                    vTaskDelay(pdMS_TO_TICKS(remaining_ms < 10000 ? remaining_ms : 10000));
                }
            }
            else
            {
                SystemState::time_setting_in_progress = false;
            }
        }
    }

    void setup()
    {
        DisplayManager::display_line(1, "GPS setup underway");
        DisplayManager::display_line(2, "");
        TimeManager::setup_pps();
        gps_nvs_data_t stored{};
        bool nvs_ok = load_gps_nvs_data(&stored);
        s_attempt_no_signal_recovery = (stored.has_attempt_no_signal_recovery) ? stored.attempt_no_signal_recovery : !stored.has_id_type;
        if (nvs_ok && !stored.has_attempt_no_signal_recovery)
            save_attempt_no_signal_recovery_setting(s_attempt_no_signal_recovery);
        uint32_t startup_baud = (nvs_ok && stored.has_id_type && stored.max_baud > 0) ? stored.max_baud : get_highest_candidate_gps_baud();
        s_gps_target_baud = startup_baud;
        if (!set_gps_baud_rate(s_gps_target_baud, 10, !stored.has_id_type ? 9600 : startup_baud))
        {
            halt_with_display("GPS comms failed", "Check TX/RX + power", "See serial log");
        }
        gps_identity_t current = query_gps_identity();
        if (nvs_ok && stored.has_id_type && !gps_identity_matches(stored, current))
        {
            s_gps_target_baud = get_highest_candidate_gps_baud();
            if (!set_gps_baud_rate(s_gps_target_baud, 10, s_gps_target_baud))
                halt_with_display("GPS comms failed", "Check TX/RX + power", "See serial log");
            current = query_gps_identity();
        }
        if (SystemState::detected_gps_baud > 0)
            save_gps_nvs_data(current, SystemState::detected_gps_baud);
        bool u1_ok = false;
        configure_gps_outputs(&u1_ok);
        SystemState::use_nmea_fallback = s_gps_required_assume_success || !u1_ok;
        if (SystemState::use_nmea_fallback && !allowFallbackProcessing)
            halt_with_display("GPS fallback required", "Fallback not allowed", "Check settings");

        DisplayManager::display_line(1, "Waiting for GPS fix");
        DisplayManager::display_line(2, "");
        uint32_t wait_start = millis();
        bool recovery_done = false;
        for (;;)
        {
            bool fix_ok = false;
            if (!SystemState::use_nmea_fallback)
            {
                fix_ok = (s_gps.getFixType() > 0 && s_gps.getFixType() < 6) && s_gps.getGnssFixOk() && s_gps.getDateValid() && s_gps.getTimeValid();
                char siv[20];
                snprintf(siv, sizeof(siv), "Satellites: %u", (unsigned)s_gps.getSIV());
                DisplayManager::display_line(2, siv);
            }
            if (!fix_ok && !SystemState::use_nmea_fallback && allowFallbackProcessing && (millis() - wait_start) >= 120000UL)
                SystemState::use_nmea_fallback = true;
            if (!fix_ok && !SystemState::use_nmea_fallback && !recovery_done && s_attempt_no_signal_recovery && s_gps.getSIV() == 0 && (millis() - wait_start) >= 180000UL)
            {
                recovery_done = true;
                if (perform_extended_no_signal_recovery())
                {
                    wait_start = millis();
                    continue;
                }
            }
            if (!fix_ok && SystemState::use_nmea_fallback)
            {
                nmea_rmc_time_t nt{};
                fix_ok = wait_for_nmea_rmc_time(&nt, 1200UL);
            }
            if (fix_ok)
            {
                DisplayManager::display_line(1, "GPS fix obtained");
                DisplayManager::display_line(2, SystemState::use_nmea_fallback ? "NMEA fallback" : fix_type_to_text(s_gps.getFixType()));
                vTaskDelay(pdMS_TO_TICKS(5000));
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
        DisplayManager::display_line(1, "Getting date & time");
        DisplayManager::display_line(2, "");
        // 4 KB: the resync path plus the periodic NMEA status reader peaked at ~2.2 KB at -Og.
        xTaskCreatePinnedToCore(time_sync_task, "gps_time_sync", 4096, nullptr, 15, nullptr, tskNO_AFFINITY);
        // Priority 21 keeps the PPS wake-up ahead of the NTP task (20) and
        // lwIP (18) under heavy request load, but below OTA/esp_timer (22).
        xTaskCreatePinnedToCore(TimeManager::pps_discipline_task, "pps_discipline", 3072, nullptr, 21, nullptr, tskNO_AFFINITY);
        while (!SystemState::time_has_been_set)
            vTaskDelay(pdMS_TO_TICKS(100));
    }

} // namespace GPSManager
