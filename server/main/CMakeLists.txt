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
                    INCLUDE_DIRS "."
                    REQUIRES esp_eth esp_event esp_netif esp_hw_support esp_http_server esp_timer esp_driver_tsens mqtt nvs_flash driver lwip hd44780 pcf8574 arduino-esp32 SparkFun_u-blox_GNSS_v3
                    EMBED_TXTFILES "web/index.html")
