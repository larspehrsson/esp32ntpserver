#pragma once

#include <cstdint>
#include <ctime>

// Copy main/secrets.h.example to main/secrets.h and fill in your credentials.
// secrets.h is git-ignored — it will never be committed to the repository.
#include "secrets.h"

// debug displays
static constexpr bool isLoggingEnabled = true;
static constexpr int serialMonitorSpeed = 115200;

// support for an (optional) up time / reset momentary button
static constexpr bool supportForAnUpTimeRestartButton = false;
static constexpr int upTimeRestartPin = 3;
static constexpr unsigned long holdUpTimeRestartButtonForThisManySecondsToTriggerAReset = 10UL;
static constexpr int upTimeDisplayWillStayActiveForThisManySeconds = 10;

// support for an (optional) attached LCD
static constexpr bool supportForLiquidCrystalDisplay = false;
static constexpr int lcdI2CAddressPrimary = 0x27;
static constexpr int lcdI2CAddressSecondary = 0x3F;
static constexpr int lcdColumns = 16;
static constexpr int lcdRows = 0;
static constexpr bool displayTimeZone = false;

// support for (optional) over the ethernet updates
static constexpr bool supportForOTEUpdates = true;
static constexpr char DeviceName[] = "ESP32TimeServer";
// OTA_Password is defined in secrets.h
static constexpr uint16_t OTA_Port = 3232;

// support for (optional) status/log web server (browse to http://<device-ip>/)
// Captures ESP_LOGx output into a ring buffer and serves it alongside a live
// status page. No authentication — intended for trusted LAN use only.
static constexpr bool supportForWebServer = true;
static constexpr uint16_t webServerPort = 80;
static constexpr size_t webServerLogBufferSize = 16384;

// support for (optional) MQTT publishing to Home Assistant.
// When enabled the device publishes drift/sync metrics to an MQTT broker and
// announces itself to Home Assistant via MQTT Discovery, which auto-creates
// the corresponding sensors and binary_sensors under the device entry.
static constexpr bool supportForMQTT = true;
// MQTT_HOST, MQTT_USER, and MQTT_PASSWD are defined in secrets.h
static constexpr uint16_t MQTT_PORT = 1883;
// Base topic for state/availability — final topics will be
// "<MQTT_BASE_TOPIC>/state" and "<MQTT_BASE_TOPIC>/availability".
static constexpr char MQTT_BASE_TOPIC[] = "esp32timeserver";
// Home Assistant Discovery prefix (HA default is "homeassistant").
static constexpr char MQTT_HA_DISCOVERY_PREFIX[] = "homeassistant";
// How often to publish the state payload.
static constexpr uint32_t mqttPublishEverySeconds = 10UL;

// GPS support (required)
// Note: on the WaveShare ESP32-P4-ETH, GPIO 14-19 are reserved by the
// ESP-Hosted SDIO bus to the onboard Wi-Fi co-processor and cannot be used
// for general I/O. GPIO 20/21/22 are free on the right header.
static constexpr int TXPin = 20;
static constexpr int RXPin = 21;
static constexpr int PPSPin = 22;

// This code was designed and tested to work with a SparkFun GNSS Receiver Breakout board which uses a u-blox - MAX-M10S module.
// ( https://www.sparkfun.com/sparkfun-gnss-receiver-breakout-max-m10s-qwiic.html )
// However, the code has fallback logic for non/cloned/older u-blox gps modules and has been tested with one such device as well.
//
// The setting below determines if the code should provide processing for other (than the MAX-M10S) gps module - even if they are less capable/potentially less accurate.

// Note: even if fallback processing is set to true below, accuracy should  still be fine as long as PPS is also supported by the hardware and used.
// For more information here are some detailed timing accuracy notes:
// - This firmware timestamps NTP responses using gettimeofday() system call, which is backed by the ESP32-P4's high-resolution timer
//   driven by the built-in 40 MHz external XTAL via the APB clock (~10 ppm). This is the most accurate clock available
//   on this chip; no external 32.768 kHz RTC crystal is needed or beneficial for NTP timestamping purposes.
// - Without PPS: time is corrected only at each GPS resync (every 5 min by default). The ~10 ppm APB drift yields up to ~3 ms of
//   accumulated error between syncs; temperature variation can push this toward ~6-9 ms worst case.
// - With PPS: the PPS discipline task applies continuous sub-second corrections via adjtime() on every GPS pulse.
//   This reduces inter-sync error to well under 1 ms, limited mainly by interrupt latency (~10-100 us).
// - Preferred GPS (MAX-M10S) connects at 921600 baud, minimizing serial latency and enabling faster, more precise time
//   message processing. Fallback modules may be limited to 9600 baud, introducing additional parsing delay and reducing
//   the accuracy of the time set at each GPS resync.

static constexpr bool allowFallbackProcessing = true;

// Determines if processing should proceed without PPS support; processing without PPS will be less accurate (as described above)
static constexpr bool allowFallbackProcessingWithoutPPS = false;

static constexpr uint32_t periodicGPSRefreshEveryThisNumberOfMinutes = 5UL; // resync with GPS every 5 minutes (recommended)

// a reboot during setup may be required to facilitate initial setup of non/clone/older u-blox gps modules;
// recommend leaving it set to true unless code continually restarts when this setting is used
static constexpr bool rebootIfGpsBaudChangeCommandSucceedsButImmediateReconnectFails = true;

static constexpr time_t safeguardThresholdInSeconds = 1; // When a new GPS reading is taken the difference between it and the last reading
                                                         // should be sub-second, if not a sanity check safeguard flag is tripped

static constexpr bool rebootIfSanityCheckFails = true; // Further to the above,
                                                       // if the sanity check fails, the system will either:
                                                       // - automatically reboot if this setting is set to true, or
                                                       // - display double asterisks'**' on the LCD screen to indicate an issue with the GPS
                                                       //   and then will providing the esp32's time, unsynced by the GPS, moving forward.

// Frequency discipline settings
static constexpr int32_t initialFrequencyCorrectionPPB = 25000;

// Time zone setting for your region - for more information see https://gist.github.com/alwynallan/24d96091655391107939
static constexpr const char *timeZoneSpec = "AEST-10AEDT,M10.1.0,M4.1.0/3";
