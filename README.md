# ESP32 GNSS Time Server

A stratum 1 NTP server on a WaveShare ESP32-P4-ETH, disciplined by the PPS signal from a GPS receiver, plus a
public status dashboard for it.

It is a fork of [Rob Latour's ESP32TimeServer](https://github.com/roblatour/ESP32TimeServer).

## How this differs from Rob Latour's version

This fork started from Rob's **version 2 release (April 2026)** and has been developed separately since. The
comparison below is against that version. Rob's project has moved on a lot since then: version 4.1 adds PTP, NTP
authentication, hardware timestamping, MQTT and its own frequency tracking. None of that is included here.

- **Refactored code.** Version 2 kept all of the firmware in one `main.cpp` (about 2,600 lines; upstream's has
  since grown past 12,000). Here it is split into focused modules: GPS, timekeeping, NTP server, network and MQTT,
  OTA, display, web server, metrics and system state.
- **Drift control against PPS.** Version 2 corrected only the phase: on each PPS pulse it nudged the system clock
  back towards the second. This fork also measures the oscillator's frequency error, by comparing the ESP32's
  microsecond timer with the PPS pulses over 30-second windows, smooths it with a time constant of about 10 minutes,
  and applies it when working out the time between pulses. The correction is saved to flash so it survives a
  restart, and it keeps the clock on time while GPS is lost.
- **Metrics API.** Version 2 had no web server. This fork adds `/api/metrics`, with per-minute PPS statistics for
  the last hour, the frequency correction, NTP request counts, GNSS status and what NTP clients are currently being
  told.
- **Web pages.** A status page on the device, with a live log, log-level switch and reboot button (LAN only), and a
  separate public dashboard ([`dashboard/`](dashboard/)) that keeps long-term history, shows availability and
  compares the server against public NTP servers.
- **NTP replies that reflect the real state.** Version 2 always advertised stratum 1 with fixed values. Here the
  advertised error grows while GPS is lost, and after an hour (or before the first lock) the server reports
  stratum 16 so clients stop using it.
- **Also:** MQTT with Home Assistant discovery, a 64-bit NTP request counter, GPS fixes (stale NMEA input is
  discarded before setting the clock, and a missing PPS pulse no longer stops time sync for good), and credentials
  in a git-ignored `secrets.h`.

## Screenshots

The public dashboard ([`dashboard/`](dashboard/)), which keeps long-term history and compares the server with
public NTP servers. Over 7 days, the oscillator's frequency correction follows the chip temperature:

<img src="docs/dashboard.png" width="600" alt="Public dashboard: live UTC clock, lock status, PPS offset, frequency correction, accuracy and dropped-request statistics, a 30-day availability strip, and history charts">

The status page served by the ESP32 itself, on the LAN, with a live log:

![Status page on the ESP32: lock and sync state, clock offset, frequency correction, NTP request, drop and ignored-packet counts, and a live log](docs/device-status-page.png)

## Repository layout

| Folder | Contents |
| --- | --- |
| [`server/`](server/) | ESP-IDF firmware. [`server/README.md`](server/README.md) covers hardware, wiring, configuration and flashing; [`server/Setup.md`](server/Setup.md) covers pointing your network and computers at it. |
| [`dashboard/`](dashboard/) | Status dashboard: Python standard library and one HTML page, run in Docker. See [`dashboard/README.md`](dashboard/README.md). |
| [`misc/`](misc/) | Reference images and notes. |

The PCB and the 3D-printable case are in the [original project](https://github.com/roblatour/ESP32TimeServer).

## Hardware

- [WaveShare ESP32-P4-ETH](https://www.waveshare.com/esp32-p4-eth.htm), powered by PoE or USB-C (never both at once).
- A GNSS module with a PPS output. The SparkFun MAX-M10S is recommended; generic NMEA-only modules also work.

## Quick start

1. Copy `server/main/secrets.h.example` to `server/main/secrets.h` and set your OTA password, plus MQTT credentials
   if you use MQTT. `secrets.h` is git-ignored.
2. Build and flash the firmware with ESP-IDF v5.5.4, as described in [`server/README.md`](server/README.md).
3. Optionally, run the dashboard as described in [`dashboard/README.md`](dashboard/README.md).

Keep the ESP32 on your LAN. Its web UI has unauthenticated reboot and log-level endpoints, so it must never be
exposed to the internet; publish only the dashboard.

## License

MIT, see [`LICENSE`](LICENSE). The firmware is based on Rob Latour's MIT-licensed ESP32TimeServer. The dashboard is
inspired by Jeff Geerling's [time-pi](https://github.com/geerlingguy/time-pi) but is a separate implementation.

Bundled third-party code keeps its own license: the SparkFun u-blox GNSS library
(`server/components/SparkFun_u-blox_GNSS_v3/`) and `server/tools/espota.py` from arduino-esp32.
