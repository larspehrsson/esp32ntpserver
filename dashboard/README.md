# ESP32 Time Server – public dashboard

A small public status page for the ESP32 GNSS NTP server, in the spirit of
[time.jeffgeerling.com](https://time.jeffgeerling.com/) ([geerlingguy/time-pi](https://github.com/geerlingguy/time-pi)).
It runs in Docker (e.g. a Portainer stack) instead of on the ESP32.

It shows:

- status (locked to GPS / PPS, holdover, unreachable) and a live UTC clock, plus how far the visitor's clock is off
- PPS phase error now, and mean / std dev / RMS / max for 1h, 24h, 7d and 30d
- time locked per window, a 30-day availability strip, and "locked since"
- history charts: PPS phase error (with min–max band), oscillator frequency correction, chip temperature,
  NTP requests per minute, satellites used, dropped requests (worst minute and total per interval), and offsets
  of public NTP servers relative to the ESP32
- GNSS fix, satellites, PDOP, and the receiver's time-accuracy estimate

<img src="../docs/dashboard.png" width="600" alt="The dashboard: live UTC clock, lock status, PPS offset, frequency correction, accuracy and dropped-request statistics, a 30-day availability strip, and history charts">

```
            LAN only                       public
ESP32 ── /api/metrics (HTTP) ──▶ container ──▶ :8123 ──▶ reverse proxy (TLS) ──▶ https://time.example.com
      ◀─ NTP probes (UDP 123) ──     │
                                    └─ SQLite on the /data volume (per-minute history)
```

The browser never talks to the ESP32. Its web UI has unauthenticated reboot and log-level endpoints, so keep it
off the internet. Only the container's port should be published.

## Data sources

| What | Where |
| --- | --- |
| PPS phase error per minute (count, locked count, sum, sum², min, max) | `/api/metrics` on the ESP32. The device keeps the last 60 completed minutes, so the collector loses nothing if it's down for under an hour. |
| Frequency correction, NTP requests and dropped requests, lock state, chip temperature | `/api/metrics` |
| GNSS fix, satellites used / in view, PDOP, HDOP, tAcc | `/api/metrics`. The GPS task refreshes these every ~10 s, from UBX NAV-PVT, or in NMEA fallback mode from GGA/GSA/GSV (checksum-validated; no time accuracy then). Position fields are never parsed. |
| NTP round trip and comparisons | The container sends SNTP queries to the ESP32 and to `NTP_COMPARE` servers every `DASH_NTP_POLL` seconds. A comparison is that server's offset minus the ESP32's offset, so the host's own clock error cancels out. Network asymmetry does not, so a few ms is normal. |

"Locked" for a minute means at least half of its PPS edges had a valid phase error within the discipline window
(±250 ms) with the safeguard not tripped, and at least 30 edges were seen.

Not ported from time-pi: the Allan deviation chart. The ESP32's frequency correction is EWMA-smoothed
(τ ≈ 10 min), so an ADEV computed from it would look misleadingly good. Location data is never collected.

## Install on Portainer

First flash the updated firmware (adds `/api/metrics`), and check it with `curl http://<esp32-ip>/api/metrics`.

### Option A: single-file stack (no image build, no git)

1. Generate the stack file. It embeds the dashboard code, so re-run this after changing it:
   ```
   python3 make_portainer_stack.py      # writes dist/portainer-stack-standalone.yml
   ```
2. Portainer → **Stacks → Add stack → Web editor**, paste `dist/portainer-stack-standalone.yml`, check `ESP32_URL`
   and the titles, then **Deploy**. It runs on the stock `python:3.13-slim` image and unpacks the embedded code into
   a tmpfs at start-up.
3. Browse to `http://<docker-host>:8123/`.

To update: regenerate the file, then in Portainer open the stack → **Editor**, paste the new contents, and
**Update the stack**. History in the `time-dashboard-data` volume is kept.

### Option B: build an image

1. Portainer → **Images → Build a new image**, name it `esp32-time-dashboard:latest`, choose **Upload**, and select
   `dist/esp32-time-dashboard-build.tar`. Create that file from this folder with:
   ```
   COPYFILE_DISABLE=1 tar --no-xattrs -cf dist/esp32-time-dashboard-build.tar Dockerfile time_dashboard.py index.html
   ```
2. **Stacks → Add stack → Web editor**, paste [`portainer-stack.yml`](portainer-stack.yml), then **Deploy**.

To update, rebuild the image the same way, then **Recreate** the container with "Re-pull image" off.
If you use a bind mount for `/data` instead of the named volume, `chown 10001` it first (the image runs as uid 10001).

### Publishing it

Put a TLS-terminating reverse proxy (HAProxy, nginx, Caddy, Traefik, …) in front of the container:

- **Backend:** `<docker-host>:8123`, with an HTTP health check `GET /healthz`.
- **Frontend:** HTTPS on 443 for your hostname (e.g. `time.example.com`), routed to that backend.

If NTP clients use the same hostname, don't put it behind a CDN proxy (on Cloudflare, use "DNS only"): those
proxies carry HTTP(S) but not NTP (UDP 123).

Each probe round sends 4 NTP queries to the ESP32 (it keeps the lowest-delay one). That adds about 4 requests a
minute to the device's own counter.

Or without Portainer:

```
cd dashboard
docker compose up -d --build
```

## Configuration (environment)

| Variable | Default | |
| --- | --- | --- |
| `ESP32_URL` | `http://10.0.0.5` | ESP32 web server (LAN) |
| `ESP32_NTP_HOST` / `ESP32_NTP_PORT` | host from `ESP32_URL` / `123` | where to send NTP probes |
| `NTP_COMPARE` | `time.cloudflare.com,time.google.com,time.nist.gov` | comparison servers; empty to disable |
| `DASH_TITLE`, `DASH_SUBTITLE` | | page heading |
| `DASH_RETENTION` | `90` | days of history |
| `DASH_POLL` / `DASH_NTP_POLL` | `15` / `64` | seconds |
| `DASH_PORT` | `8080` | |
| `DASH_INFO` | `/data/info.html` | optional HTML snippet shown below the stats (e.g. "use `time.example.com` as your NTP server"); scripts and styles in it are blocked by the CSP |

## Security notes

- Fixed routes only: `/`, `/api/status`, `/api/history?range=1h|24h|7d|30d`, `/healthz`. GET/HEAD only, parameterised SQL.
- Strict Content-Security-Policy (hash-pinned inline script and style, `connect-src 'self'`). All API strings are
  inserted with `textContent`.
- The ESP32's IP address and the device log are not published. Untrusted JSON from the device is type- and range-checked.
- The container runs as a non-root user with a read-only root filesystem, no capabilities, and memory/CPU limits.
  At most 32 concurrent connections, with a 10 s socket timeout. `/api/history` is cached for 30 s.

## Local development

```
python3 dev/mock_esp32.py 8099 12399      # fake ESP32: HTTP on 8099, NTP on 12399
ESP32_URL=http://127.0.0.1:8099 ESP32_NTP_HOST=127.0.0.1 ESP32_NTP_PORT=12399 \
  DASH_DB=/tmp/td.db python3 time_dashboard.py
```

## Credits and license

The layout and the ideas (per-minute aggregates, windowed stats, availability strip, NTP comparison, visitor clock
check, CSP hardening) follow Jeff Geerling's
[time-status](https://github.com/geerlingguy/time-pi/tree/master/time-status) dashboard. The code here is a separate
implementation and is not copied from time-pi (which is GPLv3), so it stays under this project's MIT license.
