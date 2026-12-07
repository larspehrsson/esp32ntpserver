#include "NetworkManager.h"
#include "SystemState.h"
#include "DisplayManager.h"
#include "ESP32TimeServerSettings.h"
#include "ETH.h"
#include "mqtt_client.h"
#include "esp_log.h"
#include <cinttypes>
#include "esp_mac.h"
#include "esp_event.h"
#include "lwip/inet.h"
#include "soc/emac_dma_struct.h"
#include "esp_system.h"
#include <cstdio>
#include <cstring>

namespace AppNetworkManager
{

    static const char *TAG = "AppNetworkManager";

    static esp_mqtt_client_handle_t s_mqtt_client = nullptr;
    static volatile bool s_mqtt_connected = false;
    static char s_mqtt_state_topic[96] = "";
    static char s_mqtt_availability_topic[96] = "";
    static char s_mqtt_device_uid[48] = "";
    static volatile bool s_eth_started = false;

    struct mqtt_entity_t
    {
        const char *component;
        const char *key;
        const char *name;
        const char *device_class;
        const char *state_class;
        const char *unit;
        const char *icon;
        bool is_binary;
    };

    static const mqtt_entity_t s_mqtt_entities[] = {
        {"sensor", "clock_offset_us", "Clock Offset", nullptr, "measurement", "µs", "mdi:clock-fast", false},
        {"sensor", "freq_correction_ppb", "Freq Correction", nullptr, "measurement", "ppb", "mdi:sine-wave", false},
        {"sensor", "pps_corrections", "PPS Corrections", nullptr, "total_increasing", nullptr, "mdi:counter", false},
        {"sensor", "ntp_requests", "NTP Requests", nullptr, "total_increasing", nullptr, "mdi:server-network", false},
        {"sensor", "ntp_requests_per_minute", "NTP Requests/min", nullptr, "measurement", "1/min", "mdi:server-network", false},
        {"sensor", "gps_mode", "GPS Mode", "enum", nullptr, nullptr, "mdi:satellite-variant", false},
        {"sensor", "gps_baud", "GPS Baud", nullptr, "measurement", "Bd", "mdi:speedometer", false},
        {"sensor", "uptime", "Uptime", nullptr, nullptr, nullptr, "mdi:timer-outline", false},
        {"sensor", "ip", "IP Address", nullptr, nullptr, nullptr, "mdi:ip-network", false},
        {"binary_sensor", "pps_active", "PPS Discipline", "running", nullptr, nullptr, nullptr, true},
        {"binary_sensor", "time_set", "Time Set", "running", nullptr, nullptr, nullptr, true},
        {"binary_sensor", "time_setting_in_progress", "Sync In Progress", "running", nullptr, nullptr, nullptr, true},
        {"binary_sensor", "safeguard_tripped", "Safeguard Tripped", "problem", nullptr, nullptr, nullptr, true},
    };
    static constexpr size_t MQTT_ENTITY_COUNT = sizeof(s_mqtt_entities) / sizeof(s_mqtt_entities[0]);

    static void arduino_eth_event_handler(arduino_event_id_t event, arduino_event_info_t info)
    {
        switch (event)
        {
        case ARDUINO_EVENT_ETH_START:
            if (isLoggingEnabled)
                ESP_LOGI(TAG, "Ethernet driver started");
            ETH.setHostname(DeviceName);
            DisplayManager::display_line(1, "Ethernet started");
            break;
        case ARDUINO_EVENT_ETH_CONNECTED:
            if (isLoggingEnabled)
                ESP_LOGI(TAG, "Ethernet link connected");
            xEventGroupSetBits(SystemState::net_event_group, SystemState::ETH_CONNECTED_BIT);
            DisplayManager::display_line(1, "Ethernet connected");
            break;
        case ARDUINO_EVENT_ETH_GOT_IP:
            snprintf(SystemState::ip_address, sizeof(SystemState::ip_address), IPSTR, IP2STR(&info.got_ip.ip_info.ip));
            if (isLoggingEnabled)
                ESP_LOGI(TAG, "Ethernet IP acquired: %s", SystemState::ip_address);
            xEventGroupSetBits(SystemState::net_event_group, SystemState::ETH_GOT_IP_BIT);
            DisplayManager::display_line(3, SystemState::ip_address);
            break;
        case ARDUINO_EVENT_ETH_LOST_IP:
            if (isLoggingEnabled)
                ESP_LOGW(TAG, "Ethernet lost IP address");
            xEventGroupClearBits(SystemState::net_event_group, SystemState::ETH_GOT_IP_BIT);
            SystemState::ip_address[0] = '\0';
            DisplayManager::display_line(1, "Ethernet lost IP");
            DisplayManager::display_line(3, "");
            break;
        case ARDUINO_EVENT_ETH_DISCONNECTED:
            if (isLoggingEnabled)
                ESP_LOGW(TAG, "Ethernet link disconnected");
            xEventGroupClearBits(SystemState::net_event_group, SystemState::ETH_CONNECTED_BIT | SystemState::ETH_GOT_IP_BIT);
            SystemState::ip_address[0] = '\0';
            DisplayManager::display_line(1, "Ethernet disconnect");
            DisplayManager::display_line(3, "");
            break;
        default:
            break;
        }
    }

    // esp_restart() resets only the CPU cores, and nothing in ESP-IDF or
    // Arduino stops the Ethernet controller first, so its DMA keeps writing
    // received frames into RAM while the restart runs. A restart under NTP load
    // has ended in a watchdog reset ("WDT (other)") instead of a software one,
    // most likely the 1 s RTC watchdog that esp_restart() arms as a backstop.
    // That reset also clears the RTC-kept clock, so the device boots at 1970.
    // Stopping the controller first rules its DMA out as the cause; the boot
    // log's chip code shows which watchdog fired if it happens again.
    // esp_eth_stop() busy-waits at most 2.5 ms for the MAC to go idle and posts
    // its events without blocking.
    static void eth_shutdown_handler()
    {
        esp_eth_handle_t handle = ETH.handle();
        if (handle != nullptr)
            esp_eth_stop(handle);
    }

    void setup_ethernet()
    {
        if (SystemState::net_event_group == nullptr)
            SystemState::net_event_group = xEventGroupCreate();
        SystemState::ip_address[0] = '\0';
        xEventGroupClearBits(SystemState::net_event_group, SystemState::ETH_CONNECTED_BIT | SystemState::ETH_GOT_IP_BIT);
        Network.onEvent(arduino_eth_event_handler);
        static constexpr gpio_num_t ETH_MDC_GPIO = GPIO_NUM_31;
        static constexpr gpio_num_t ETH_MDIO_GPIO = GPIO_NUM_52;
        static constexpr gpio_num_t ETH_PHY_RST_GPIO = GPIO_NUM_51;
        static constexpr int ETH_PHY_ADDRESS = 1;
        if (!ETH.begin(ETH_PHY_IP101, ETH_PHY_ADDRESS, static_cast<int>(ETH_MDC_GPIO), static_cast<int>(ETH_MDIO_GPIO), static_cast<int>(ETH_PHY_RST_GPIO), EMAC_CLK_EXT_IN))
        {
            if (isLoggingEnabled)
                ESP_LOGE(TAG, "ETH.begin() failed");
            return;
        }
        s_eth_started = true;
        if (esp_register_shutdown_handler(eth_shutdown_handler) != ESP_OK && isLoggingEnabled)
            ESP_LOGW(TAG, "Could not register Ethernet shutdown handler");
        xEventGroupWaitBits(SystemState::net_event_group, SystemState::ETH_GOT_IP_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    }

    uint32_t take_eth_rx_missed()
    {
        // The EMAC is only clocked once ETH.begin() has installed the driver.
        if (!s_eth_started)
            return 0;
        // Missed Frame and Buffer Overflow Counter register, cleared by this read
        // (nothing in ESP-IDF reads it). Bits 0-15: frames discarded because no
        // receive DMA buffer was free, bit 16: that count wrapped. Bits 17-27:
        // frames lost to an RX FIFO overflow, bit 28: that count wrapped.
        uint32_t v = EMAC_DMA.dmamissedfr.val;
        uint32_t missed = (v & 0xFFFFu) + (((v >> 16) & 1u) ? 0x10000u : 0u);
        uint32_t overflow = ((v >> 17) & 0x7FFu) + (((v >> 28) & 1u) ? 0x800u : 0u);
        return missed + overflow;
    }

    static void mqtt_build_device_uid()
    {
        uint8_t mac[6] = {0};
        esp_efuse_mac_get_default(mac);
        snprintf(s_mqtt_device_uid, sizeof(s_mqtt_device_uid), "%s_%02x%02x%02x", DeviceName, mac[3], mac[4], mac[5]);
    }

    static int mqtt_append_device_block(char *buf, size_t buf_size, int pos)
    {
        return pos + snprintf(buf + pos, buf_size - pos, ",\"dev\":{\"ids\":[\"%s\"],\"name\":\"%s\",\"mf\":\"Rob Latour\",\"mdl\":\"ESP32-P4-ETH\",\"sw\":\"ESP32TimeServer v2\"}", s_mqtt_device_uid, DeviceName);
    }

    static void mqtt_publish_discovery()
    {
        if (s_mqtt_client == nullptr)
            return;
        char topic[192];
        char payload[640];
        for (size_t i = 0; i < MQTT_ENTITY_COUNT; ++i)
        {
            const mqtt_entity_t &e = s_mqtt_entities[i];
            snprintf(topic, sizeof(topic), "%s/%s/%s/%s/config", MQTT_HA_DISCOVERY_PREFIX, e.component, s_mqtt_device_uid, e.key);
            int n = snprintf(payload, sizeof(payload), "{\"name\":\"%s\",\"uniq_id\":\"%s_%s\",\"stat_t\":\"%s\",\"avty_t\":\"%s\",\"pl_avail\":\"online\",\"pl_not_avail\":\"offline\",\"val_tpl\":\"{{ value_json.%s }}\"", e.name, s_mqtt_device_uid, e.key, s_mqtt_state_topic, s_mqtt_availability_topic, e.key);
            if (e.is_binary)
                n += snprintf(payload + n, sizeof(payload) - n, ",\"pl_on\":\"true\",\"pl_off\":\"false\"");
            if (e.device_class)
                n += snprintf(payload + n, sizeof(payload) - n, ",\"dev_cla\":\"%s\"", e.device_class);
            if (e.state_class)
                n += snprintf(payload + n, sizeof(payload) - n, ",\"stat_cla\":\"%s\"", e.state_class);
            if (e.unit)
                n += snprintf(payload + n, sizeof(payload) - n, ",\"unit_of_meas\":\"%s\"", e.unit);
            if (e.icon)
                n += snprintf(payload + n, sizeof(payload) - n, ",\"ic\":\"%s\"", e.icon);
            n = mqtt_append_device_block(payload, sizeof(payload), n);
            n += snprintf(payload + n, sizeof(payload) - n, "}");
            if (n > 0 && n < static_cast<int>(sizeof(payload)))
                esp_mqtt_client_publish(s_mqtt_client, topic, payload, n, 0, 1);
        }
    }

    static int mqtt_build_state_payload(char *buf, size_t buf_size)
    {
        char uptime_str[32];
        DisplayManager::get_uptime(uptime_str, sizeof(uptime_str));
        uint64_t ntp_requests = __atomic_load_n(&SystemState::ntp_request_count, __ATOMIC_RELAXED);
        uint32_t ntp_requests_per_min = __atomic_load_n(&SystemState::ntp_requests_per_minute, __ATOMIC_RELAXED);
        bool phase_valid = __atomic_load_n(&SystemState::phase_error_valid, __ATOMIC_RELAXED);
        int32_t phase_err = __atomic_load_n(&SystemState::last_phase_error_us, __ATOMIC_RELAXED);
        uint32_t pps_corrections = __atomic_load_n(&SystemState::pps_correction_count, __ATOMIC_RELAXED);
        int32_t freq_correction = __atomic_load_n(&SystemState::freq_correction_ppb, __ATOMIC_RELAXED);
        char offset_field[32];
        if (phase_valid)
            snprintf(offset_field, sizeof(offset_field), "%d", static_cast<int>(phase_err));
        else
            snprintf(offset_field, sizeof(offset_field), "null");

        return snprintf(buf, buf_size, "{\"clock_offset_us\":%s,\"freq_correction_ppb\":%d,\"pps_corrections\":%u,\"ntp_requests\":%" PRIu64 ",\"ntp_requests_per_minute\":%u,\"gps_mode\":\"%s\",\"gps_baud\":%u,\"uptime\":\"%s\",\"ip\":\"%s\",\"pps_active\":%s,\"time_set\":%s,\"time_setting_in_progress\":%s,\"safeguard_tripped\":%s}",
                        offset_field, static_cast<int>(freq_correction), static_cast<unsigned>(pps_corrections), ntp_requests, static_cast<unsigned>(ntp_requests_per_min), SystemState::use_nmea_fallback ? "nmea" : "ubx", static_cast<unsigned>(SystemState::detected_gps_baud), uptime_str, SystemState::ip_address, SystemState::pps_discipline_active ? "true" : "false", SystemState::time_has_been_set ? "true" : "false", SystemState::time_setting_in_progress ? "true" : "false", SystemState::safe_guard_tripped ? "true" : "false");
    }

    static void mqtt_publish_state()
    {
        if (s_mqtt_client == nullptr || !s_mqtt_connected)
            return;
        char payload[768];
        int n = mqtt_build_state_payload(payload, sizeof(payload));
        if (n > 0 && n < static_cast<int>(sizeof(payload)))
            esp_mqtt_client_publish(s_mqtt_client, s_mqtt_state_topic, payload, n, 0, 0);
    }

    static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data)
    {
        auto *event = static_cast<esp_mqtt_event_handle_t>(event_data);
        switch (static_cast<esp_mqtt_event_id_t>(event_id))
        {
        case MQTT_EVENT_CONNECTED:
            s_mqtt_connected = true;
            ESP_LOGI(TAG, "MQTT connected.");
            esp_mqtt_client_publish(s_mqtt_client, s_mqtt_availability_topic, "online", 0, 1, 1);
            mqtt_publish_discovery();
            mqtt_publish_state();
            break;
        case MQTT_EVENT_DISCONNECTED:
            s_mqtt_connected = false;
            ESP_LOGW(TAG, "MQTT disconnected.");
            break;
        case MQTT_EVENT_ERROR:
            if (event && event->error_handle)
                ESP_LOGE(TAG, "MQTT error: type=%d tls=0x%x sock_errno=%d", event->error_handle->error_type, event->error_handle->esp_tls_last_esp_err, event->error_handle->esp_transport_sock_errno);
            break;
        default:
            break;
        }
    }

    static void mqtt_publish_task(void *parameter)
    {
        const TickType_t interval = pdMS_TO_TICKS(mqttPublishEverySeconds * 1000UL);
        while (true)
        {
            vTaskDelay(interval);
            mqtt_publish_state();
        }
    }

    void setup_mqtt()
    {
        if (!supportForMQTT)
            return;
        mqtt_build_device_uid();
        snprintf(s_mqtt_state_topic, sizeof(s_mqtt_state_topic), "%s/state", MQTT_BASE_TOPIC);
        snprintf(s_mqtt_availability_topic, sizeof(s_mqtt_availability_topic), "%s/availability", MQTT_BASE_TOPIC);
        char broker_uri[64];
        snprintf(broker_uri, sizeof(broker_uri), "mqtt://%s:%u", MQTT_HOST, static_cast<unsigned>(MQTT_PORT));
        esp_mqtt_client_config_t cfg = {};
        cfg.broker.address.uri = broker_uri;
        cfg.credentials.client_id = s_mqtt_device_uid;
        cfg.credentials.username = MQTT_USER;
        cfg.credentials.authentication.password = MQTT_PASSWD;
        cfg.session.keepalive = 30;
        cfg.session.last_will.topic = s_mqtt_availability_topic;
        cfg.session.last_will.msg = "offline";
        cfg.session.last_will.msg_len = 7;
        cfg.session.last_will.qos = 1;
        cfg.session.last_will.retain = 1;
        s_mqtt_client = esp_mqtt_client_init(&cfg);
        if (s_mqtt_client == nullptr)
        {
            ESP_LOGE(TAG, "esp_mqtt_client_init failed");
            return;
        }
        esp_mqtt_client_register_event(s_mqtt_client, static_cast<esp_mqtt_event_id_t>(ESP_EVENT_ANY_ID), mqtt_event_handler, nullptr);
        esp_mqtt_client_start(s_mqtt_client);
        xTaskCreatePinnedToCore(mqtt_publish_task, "mqtt_pub", 4096, nullptr, 5, nullptr, tskNO_AFFINITY);
    }

} // namespace NetworkManager
