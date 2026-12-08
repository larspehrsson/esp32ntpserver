#!/usr/bin/env python3
"""Fake ESP32 for local dashboard testing: serves /api/metrics on HTTP and answers NTP.

    python3 dev/mock_esp32.py 8099 12399
"""
import json
import random
import socket
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HTTP_PORT = int(sys.argv[1]) if len(sys.argv) > 1 else 8099
NTP_PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 12399
BOOT = time.time()
NTP_EPOCH = 2208988800


def minute(ts):
    rnd = random.Random(ts)
    vals = [rnd.gauss(0, 3) for _ in range(60)]
    return [ts, 60, 60, round(sum(vals)), round(sum(v * v for v in vals)), round(min(vals)), round(max(vals)),
            24000 + round(800 * __import__("math").sin(ts / 7200)), rnd.randint(20, 90),
            rnd.choice((0,) * 19 + (rnd.randint(1, 40),)),
            rnd.choice((0,) * 29 + (rnd.randint(500, 3000),))]  # Ethernet frames missed, in bursts


class H(BaseHTTPRequestHandler):
    def do_GET(self):
        now = int(time.time())
        cur = now - now % 60
        body = json.dumps({
            "schema": 1, "device": "ESP32TimeServer", "uptime_s": int(time.time() - BOOT),
            "device_time_us": int(time.time() * 1e6), "time_set": True, "pps_active": True, "locked": True,
            "safeguard_tripped": False, "sync_in_progress": False, "gps_mode": "ubx",
            "phase_error_us": random.randint(-6, 6), "freq_correction_ppb": 24150, "pps_latency_us": 12,
            "pps_corrections": 1234, "ntp_requests": 5_000_000_000, "ntp_requests_per_minute": 28600, "gps_syncs": 12,
            "ntp_arrived": 5_000_001_000, "ntp_dropped": 230, "ntp_ignored": 770, "ntp_send_failed": 0,
            "eth_rx_missed": 0,
            "ntp_leap": 0, "ntp_stratum": 1, "root_dispersion_us": 244, "holdover_s": 0,
            "last_gps_sync_age_s": 42, "chip_temp_c": 41.5, "heap_free": 300000,
            "gnss": {"source": "nmea", "fix_type": 3, "fix_ok": True, "sats_used": random.randint(4, 9),
                     "sats_in_view": random.randint(10, 16), "pdop": 2.1, "hdop": 1.35, "t_acc_ns": None,
                     "time_resolved": None, "age_s": 3},
            "minute_fields": ["minute", "total", "locked", "sum_us", "sumsq_us2", "min_us", "max_us",
                              "freq_mean_ppb", "ntp_requests", "ntp_dropped", "eth_rx_missed"],
            "minutes": [minute(cur - 60 * i) for i in range(60, 0, -1)],
        }).encode()
        self.send_response(200 if self.path == "/api/metrics" else 404)
        self.send_header("Content-Type", "application/json")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *a):
        pass


def ntp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", NTP_PORT))
    while True:
        data, addr = s.recvfrom(512)
        t = time.time()
        ts = struct.pack("!II", int(t) + NTP_EPOCH, int((t % 1) * 2**32))
        s.sendto(bytes([0x24, 1, 4, 0xF7]) + b"\0" * 8 + b"GPS\0" + ts + data[40:48] + ts + ts, addr)


threading.Thread(target=ntp, daemon=True).start()
ThreadingHTTPServer(("0.0.0.0", HTTP_PORT), H).serve_forever()
