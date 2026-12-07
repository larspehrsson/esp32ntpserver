idf_component_register(SRCS "main.cpp"
                    "SystemState.cpp"
                    "DisplayManager.cpp"
                    "NetworkManager.cpp"
                    "OTAManager.cpp"
                    "WebServer.cpp"
                    "GPSManager.cpp"
                    "TimeManager.cpp"
                    "NTPServer.cpp"
                    "Metrics.cpp"
                    "lwip_hook/ntp_lwip_hook.c"
                    INCLUDE_DIRS "."
                    REQUIRES esp_eth esp_event esp_netif esp_hw_support esp_http_server esp_timer esp_driver_tsens mqtt nvs_flash driver lwip hd44780 pcf8574 arduino-esp32 SparkFun_u-blox_GNSS_v3
                    EMBED_TXTFILES "web/index.html")

# lwIP calls ntp_ip4_input_hook() for every IPv4 packet it receives, so the
# firmware can count NTP requests that are dropped inside the stack
# (see lwip_hook/ntp_lwip_hook.h).
idf_component_get_property(lwip lwip COMPONENT_LIB)
target_include_directories(${lwip} PRIVATE "${CMAKE_CURRENT_LIST_DIR}/lwip_hook")
target_compile_definitions(${lwip} PRIVATE "ESP_IDF_LWIP_HOOK_FILENAME=\"ntp_lwip_hook.h\"")
