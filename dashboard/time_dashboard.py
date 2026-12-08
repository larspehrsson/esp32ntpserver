#!/usr/bin/env python3
"""Public status dashboard for the ESP32 GNSS NTP time server.

Polls the ESP32's LAN-only /api/metrics endpoint, probes the ESP32 (and a few
public NTP servers for comparison) over NTP, keeps per-minute history in
SQLite and serves a small public web page. Python 3 stdlib only.

Public visitors only ever talk to this process; the ESP32 itself (with its
unauthenticated admin endpoints) stays on the LAN.
"""

import base64
import hashlib
import html
import json
import math
import os
import re
import socket
import sqlite3
import struct
import sys
import threading
import time
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlsplit

# ----------------------------------------------------------------- config ----

ESP32_URL = os.environ.get("ESP32_URL", "http://10.0.0.5").rstrip("/")
ESP32_NTP_HOST = os.environ.get("ESP32_NTP_HOST", urlsplit(ESP32_URL).hostname or "")
ESP32_NTP_PORT = int(os.environ.get("ESP32_NTP_PORT", "123"))
COMPARE = [h.strip() for h in os.environ.get(
    "NTP_COMPARE", "time.cloudflare.com,time.google.com,time.nist.gov").split(",") if h.strip()]
BIND = os.environ.get("DASH_BIND", "")
PORT = int(os.environ.get("DASH_PORT", "8080"))
TITLE = os.environ.get("DASH_TITLE", "ESP32 Time Server")
SUBTITLE = os.environ.get("DASH_SUBTITLE", "Stratum 1 NTP server, disciplined by GPS")
RETENTION_DAYS = int(os.environ.get("DASH_RETENTION", "90"))
DB_PATH = os.environ.get("DASH_DB", "/data/time-dashboard.db")
INFO_PATH = os.environ.get("DASH_INFO", "/data/info.html")
POLL = int(os.environ.get("DASH_POLL", "15"))           # seconds between /api/metrics polls
NTP_POLL = int(os.environ.get("DASH_NTP_POLL", "64"))   # seconds between NTP probe rounds

STALE = max(60, 4 * POLL)  # seconds before the ESP32 counts as unreachable
CACHE_TTL = 30
MAX_CONN = 32
MAX_BODY = 64 * 1024
WINDOWS = {"1h": 3600, "24h": 86400, "7d": 7 * 86400, "30d": 30 * 86400}
HISTORY_QUERIES = {f"range={k}": v for k, v in WINDOWS.items()}
STEPS = (60, 300, 900, 1800, 3600, 7200, 10800, 21600)
NTP_EPOCH = 2208988800
HOST_RE = re.compile(r"[A-Za-z0-9.-]{1,64}")

lock = threading.Lock()
live = {"metrics": None, "metrics_ts": 0.0, "error": None, "ntp": {}, "ntp_ts": 0.0}
db_lock = threading.Lock()
cache_lock = threading.Lock()
cache = {}
state = {"db": None, "page": b"", "csp": ""}


def log(msg):
    print(f"{time.strftime('%Y-%m-%d %H:%M:%S')} {msg}", file=sys.stderr, flush=True)


def num(x, lo=-1e15, hi=1e15):
    """x as a finite float within [lo, hi], else None (untrusted input)."""
    if isinstance(x, bool) or not isinstance(x, (int, float)):
        return None
    x = float(x)
    return x if math.isfinite(x) and lo <= x <= hi else None


# ---------------------------------------------------------------- storage ----

SCHEMA = """
CREATE TABLE IF NOT EXISTS minutes (  -- PPS phase error stats per minute, in microseconds
  ts INTEGER PRIMARY KEY, total INTEGER, locked INTEGER, sum REAL, sumsq REAL, min REAL, max REAL,
  freq REAL, ntp INTEGER,
  dropped INTEGER, missed INTEGER);  -- NTP requests dropped in the network stack; Ethernet frames missed
CREATE TABLE IF NOT EXISTS env (      -- last GNSS / chip readings seen in each minute
  ts INTEGER PRIMARY KEY, temp REAL, sats INTEGER, tacc REAL, pdop REAL, fix INTEGER, view INTEGER, hdop REAL);
CREATE TABLE IF NOT EXISTS ntp (      -- NTP probes: offset/delay vs this host; rel = offset minus the ESP32's
  ts INTEGER, name TEXT, offset REAL, delay REAL, rel REAL);
CREATE INDEX IF NOT EXISTS ntp_name_ts ON ntp (name, ts);
CREATE INDEX IF NOT EXISTS ntp_ts ON ntp (ts);
"""


MIGRATIONS = ("ALTER TABLE env ADD COLUMN view INTEGER", "ALTER TABLE env ADD COLUMN hdop REAL",
              "ALTER TABLE minutes ADD COLUMN dropped INTEGER", "ALTER TABLE minutes ADD COLUMN missed INTEGER")
GNSS_STALE = 120  # seconds before the device's GNSS snapshot is ignored


def gnss_of(m):
    """The device's GNSS snapshot, or None if missing or stale."""
    g = m.get("gnss")
    if not isinstance(g, dict):
        return None
    age = num(g.get("age_s"), -10, 1e9)
    return g if age is not None and age <= GNSS_STALE else None


def db(sql, args=(), many=False):
    with db_lock:
        conn = state["db"]
        cur = conn.executemany(sql, args) if many else conn.execute(sql, args)
        rows = cur.fetchall()
        conn.commit()
        return rows


# ------------------------------------------------------------ ESP32 poller ----

def fetch_metrics():
    req = urllib.request.Request(ESP32_URL + "/api/metrics", headers={"User-Agent": "time-dashboard"})
    with urllib.request.urlopen(req, timeout=5) as r:  # nosec B310 - URL comes from our own config
        body = r.read(MAX_BODY + 1)
    if len(body) > MAX_BODY:
        raise ValueError("metrics response too large")
    m = json.loads(body)
    if not isinstance(m, dict) or m.get("schema") != 1:
        raise ValueError("unexpected metrics schema")
    return m


def store_metrics(m, now):
    rows = []
    fields = m.get("minute_fields")
    minutes = m.get("minutes")
    if isinstance(fields, list) and isinstance(minutes, list):
        idx = {f: i for i, f in enumerate(fields) if isinstance(f, str)}
        need = ("minute", "total", "locked", "sum_us", "sumsq_us2", "min_us", "max_us", "freq_mean_ppb", "ntp_requests")
        if all(k in idx for k in need):
            for r in minutes[:120]:
                if not isinstance(r, list) or len(r) < len(fields):
                    continue
                v = [num(r[idx[k]]) for k in need]
                if None in v or not now - 86400 < v[0] <= now + 120 or v[0] % 60:
                    continue
                ts, total, locked, s, sq, lo, hi, freq, ntp = v
                # Drop counters are optional: older firmware doesn't report them.
                dropped, missed = (num(r[idx[k]], 0, 1e9) if k in idx else None
                                   for k in ("ntp_dropped", "eth_rx_missed"))
                rows.append((int(ts), int(total), int(locked), s, sq,
                             lo if locked else None, hi if locked else None, freq, int(ntp),
                             None if dropped is None else int(dropped), None if missed is None else int(missed)))
    if rows:
        db("INSERT OR REPLACE INTO minutes (ts, total, locked, sum, sumsq, min, max, freq, ntp, dropped, missed) "
           "VALUES (?,?,?,?,?,?,?,?,?,?,?)", rows, many=True)
    g = gnss_of(m) or {}
    db("INSERT OR REPLACE INTO env (ts, temp, sats, tacc, pdop, fix, view, hdop) VALUES (?,?,?,?,?,?,?,?)",
       (int(now) // 60 * 60, num(m.get("chip_temp_c"), -50, 150), num(g.get("sats_used"), 0, 255),
        num(g.get("t_acc_ns"), 0, 1e12), num(g.get("pdop"), 0, 100), num(g.get("fix_type"), 0, 10),
        num(g.get("sats_in_view"), 0, 999), num(g.get("hdop"), 0, 100)))


def metrics_poller():
    last_prune = 0
    while True:
        now = time.time()
        try:
            m = fetch_metrics()
            store_metrics(m, now)
            with lock:
                live.update(metrics=m, metrics_ts=now, error=None)
        except (OSError, ValueError) as e:
            with lock:
                live["error"] = type(e).__name__
            log(f"metrics: {e}")
        except sqlite3.Error as e:
            log(f"db: {e}")
        if now - last_prune > 86400:
            try:
                cutoff = int(now - RETENTION_DAYS * 86400)
                for table in ("minutes", "env", "ntp"):
                    db(f"DELETE FROM {table} WHERE ts < ?", (cutoff,))  # nosec B608 - fixed table names
                last_prune = now
            except sqlite3.Error as e:
                log(f"prune: {e}")
        time.sleep(POLL - time.time() % POLL)


# ------------------------------------------------------------ NTP prober ----

def ntp_query(host, port=123, timeout=2.0):
    """One SNTP exchange. Returns (offset_s, delay_s, stratum) relative to this host's clock."""
    addr = socket.getaddrinfo(host, port, socket.AF_INET, socket.SOCK_DGRAM)[0][4]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(timeout)
        t1 = time.time_ns()
        sec, frac = divmod(t1, 1_000_000_000)
        xmt = struct.pack("!II", sec + NTP_EPOCH, frac * (1 << 32) // 1_000_000_000)
        s.sendto(b"\x23" + b"\0" * 39 + xmt, addr)  # LI 0, VN 4, mode 3 (client)
        while True:
            data, src = s.recvfrom(512)
            t4 = time.time_ns()
            if src[0] == addr[0] and len(data) >= 48 and data[24:32] == xmt:
                break
    li, mode, stratum = data[0] >> 6, data[0] & 7, data[1]
    if mode != 4 or li == 3 or not 1 <= stratum <= 15:
        raise ValueError(f"unsynchronised reply (li={li} mode={mode} stratum={stratum})")

    def ts(off):
        s_, f_ = struct.unpack("!II", data[off:off + 8])
        return (s_ - NTP_EPOCH) + f_ / (1 << 32)

    t1s, t4s = t1 / 1e9, t4 / 1e9
    t2, t3 = ts(32), ts(40)
    return ((t2 - t1s) + (t3 - t4s)) / 2, (t4s - t1s) - (t3 - t2), stratum


def best_of(host, n=4, port=123):
    """Lowest-delay sample out of n, which filters out queueing noise."""
    best, err = None, None
    for _ in range(n):
        try:
            r = ntp_query(host, port)
            if best is None or r[1] < best[1]:
                best = r
        except (OSError, ValueError, struct.error) as e:
            err = e
        time.sleep(0.2)
    if best is None:
        raise err or OSError("no reply")
    return best


def ntp_prober():
    while True:
        now = int(time.time())
        results, rows = {}, []
        esp = None
        if ESP32_NTP_HOST:
            try:
                esp = best_of(ESP32_NTP_HOST, port=ESP32_NTP_PORT)
                results["esp32"] = {"offset": esp[0], "delay": esp[1], "stratum": esp[2], "ok": True}
                rows.append((now, "esp32", esp[0], esp[1], None))
            except (OSError, ValueError) as e:
                results["esp32"] = {"ok": False}
                log(f"ntp esp32: {e}")
        for host in COMPARE:
            name = host if HOST_RE.fullmatch(host) else "server"
            try:
                off, delay, stratum = best_of(host, 2)
                rel = off - esp[0] if esp else None
                results[name] = {"offset": off, "delay": delay, "stratum": stratum, "rel": rel, "ok": True}
                rows.append((now, name, off, delay, rel))
            except (OSError, ValueError) as e:
                results[name] = {"ok": False}
                log(f"ntp {name}: {e}")
        try:
            if rows:
                db("INSERT INTO ntp VALUES (?,?,?,?,?)", rows, many=True)
        except sqlite3.Error as e:
            log(f"db: {e}")
        with lock:
            live.update(ntp=results, ntp_ts=time.time())
        time.sleep(max(5, NTP_POLL - (time.time() - now)))


# -------------------------------------------------------------------- api ----

def cached(key, fn):
    with cache_lock:
        hit = cache.get(key)
        if not hit or time.time() - hit[0] >= CACHE_TTL:
            hit = cache[key] = (time.time(), fn())
        return hit[1]


MINUTE_OK = "(locked * 2 >= total AND total >= 30)"


def window_stats():
    now, out = int(time.time()), {}
    # Windows cover whole minutes only, ending at the last one that should already be stored: the
    # ESP32 reports a minute once it is complete, and the poller may miss one poll. Counting a
    # partial or not-yet-polled minute as expected would cap the 1h figure at 59/60.
    end = (now - 2 * POLL - 5) // 60 * 60
    first = db("SELECT MIN(ts) FROM minutes")[0][0]
    for label, span in WINDOWS.items():
        since = end - span
        n, s, sq, lo, hi, ok, served, lost, counted = db(
            f"SELECT SUM(locked), SUM(sum), SUM(sumsq), MIN(min), MAX(max), SUM({MINUTE_OK}), "  # nosec B608
            "SUM(CASE WHEN dropped IS NOT NULL THEN ntp END), SUM(dropped + COALESCE(missed, 0)), COUNT(dropped) "
            "FROM minutes WHERE ts >= ? AND ts < ?", (since, end))[0]
        w = {}
        if n:
            mean = s / n
            w.update(mean=mean, sd=math.sqrt(max(0.0, sq / n - mean * mean)), rms=math.sqrt(sq / n),
                     max=max(abs(lo), abs(hi)))
        expected = (end - max(since, first)) // 60 if first else 0
        w["avail"] = min(1.0, (ok or 0) / expected) if expected > 0 else None
        w["minutes"] = expected
        if counted:  # only minutes from firmware that counts drops
            lost, served = lost or 0, served or 0
            w["dropped"] = lost
            w["drop_rate"] = lost / (lost + served) if lost + served else 0.0
        out[label] = w
    today = now // 86400
    days = {d: (ok, c) for d, ok, c in db(
        f"SELECT ts / 86400, SUM({MINUTE_OK}), COUNT(*) FROM minutes WHERE ts >= ? AND ts < ? GROUP BY 1",  # nosec B608
        ((today - 29) * 86400, end))}
    out["days"] = []
    for d in range(today - 29, today + 1):
        if d not in days:
            out["days"].append([d * 86400, None])
            continue
        start = max(d * 86400, first or 0)
        expected = max(1, (min((d + 1) * 86400, end) - start) // 60)
        out["days"].append([d * 86400, min(1.0, days[d][0] / expected)])
    # Lock streak: since the last not-locked minute, or the last gap of more than 2 minutes. If the
    # device has stopped reporting minutes (offline, or no PPS) for that long, there is no streak.
    row = db(f"SELECT ts, ok FROM (SELECT ts, {MINUTE_OK} AS ok, ts - LAG(ts) OVER (ORDER BY ts) AS gap "  # nosec B608
             "FROM minutes) WHERE ok = 0 OR gap > 120 OR gap IS NULL ORDER BY ts DESC LIMIT 1")
    last = db("SELECT MAX(ts) FROM minutes")[0][0]
    live = last is not None and end - last <= 120
    out["locked_since"] = (row[0][0] + (0 if row[0][1] else 60)) if row and live else None
    return out


def api_status():
    now = time.time()
    with lock:
        m, m_ts, err = live["metrics"], live["metrics_ts"], live["error"]
        ntp, ntp_ts = dict(live["ntp"]), live["ntp_ts"]
    reachable = m is not None and now - m_ts < STALE
    esp_ntp = ntp.get("esp32") or {}
    ntp_ok = bool(esp_ntp.get("ok")) and now - ntp_ts < 3 * NTP_POLL

    dev = {}
    if m:
        g = gnss_of(m)
        dev = {
            "time_set": m.get("time_set") is True, "pps": m.get("pps_active") is True,
            "locked": m.get("locked") is True, "safeguard": m.get("safeguard_tripped") is True,
            "mode": "UBX" if m.get("gps_mode") == "ubx" else "NMEA",
            "phase_us": num(m.get("phase_error_us")), "freq_ppb": num(m.get("freq_correction_ppb")),
            "latency_us": num(m.get("pps_latency_us")), "req_min": num(m.get("ntp_requests_per_minute")),
            "requests": num(m.get("ntp_requests")), "temp": num(m.get("chip_temp_c"), -50, 150),
            "sync_age": num(m.get("last_gps_sync_age_s")), "syncs": num(m.get("gps_syncs")),
            "stratum": num(m.get("ntp_stratum"), 0, 16), "holdover_s": num(m.get("holdover_s"), 0, 1e12),
            "gnss": None if not g else {
                "source": "NMEA" if g.get("source") == "nmea" else "UBX",
                "fix": num(g.get("fix_type"), 0, 10), "fix_ok": g.get("fix_ok") is True,
                "sats": num(g.get("sats_used"), 0, 255), "view": num(g.get("sats_in_view"), 0, 999),
                "pdop": num(g.get("pdop"), 0, 100), "hdop": num(g.get("hdop"), 0, 100),
                "tacc_ns": num(g.get("t_acc_ns"), 0, 1e12), "resolved": g.get("time_resolved") is True},
        }

    if not reachable and not ntp_ok:
        status = ("bad", "Time server unreachable")
    elif not reachable:
        status = ("warn", "Serving time; metrics unavailable")
    elif not dev["time_set"]:
        status = ("bad", "Not synchronised yet")
    elif dev["stratum"] == 16:
        status = ("bad", "Unsynchronised: clients told not to use it")
    elif dev["holdover_s"]:
        status = ("warn", f"Holdover for {int(dev['holdover_s'] // 60)} min: GPS lock lost")
    elif dev["locked"] and dev["gnss"] and dev["gnss"]["fix_ok"]:
        status = ("ok", "Locked to GPS")
    elif dev["locked"]:
        status = ("ok", "Locked to GPS PPS")
    elif not dev["pps"]:
        status = ("warn", "Holdover: no PPS signal")
    else:
        status = ("warn", "Holdover")

    compare = [{"name": k, "rel": v.get("rel"), "delay": v.get("delay"), "stratum": v.get("stratum"), "ok": v["ok"]}
               for k, v in ntp.items() if k != "esp32"]
    sources = [{"name": "metrics API", "ok": reachable},
               {"name": "NTP", "ok": ntp_ok}]
    # Estimate of the ESP32's clock, so visitors compare against it rather than this host.
    esp_now = now + esp_ntp["offset"] if ntp_ok else now
    return {"status": status[0], "status_text": status[1], "device": dev if reachable else None,
            "ntp": {"delay": esp_ntp.get("delay") if ntp_ok else None,
                    "host_offset": esp_ntp.get("offset") if ntp_ok else None},
            "compare": compare, "sources": sources, "stats": cached("stats", window_stats),
            "now": esp_now}


def api_history(span):
    now = int(time.time())
    step = next((s for s in STEPS if s * 360 >= span), STEPS[-1])
    since = now - span
    out = {"step": step, "since": since, "now": now}
    out["offset"] = [[b, s / n, lo, hi] for b, n, s, lo, hi in db(
        "SELECT ts / ? * ? AS b, SUM(locked), SUM(sum), MIN(min), MAX(max) FROM minutes "
        "WHERE ts >= ? AND locked > 0 GROUP BY b ORDER BY b", (step, step, since))]
    out["freq"] = [list(r) for r in db(
        "SELECT ts / ? * ? AS b, AVG(freq) FROM minutes WHERE ts >= ? AND total > 0 GROUP BY b ORDER BY b",
        (step, step, since))]
    out["requests"] = [list(r) for r in db(
        "SELECT ts / ? * ? AS b, AVG(ntp) FROM minutes WHERE ts >= ? GROUP BY b ORDER BY b",
        (step, step, since))]
    # Dropped requests, counted as in window_stats, from firmware that reports them: [bucket, worst
    # minute, interval total]. When the two are close, the interval's drops came in one burst.
    out["dropped"] = [list(r) for r in db(
        "SELECT ts / ? * ? AS b, MAX(dropped + COALESCE(missed, 0)), SUM(dropped + COALESCE(missed, 0)) "
        "FROM minutes WHERE ts >= ? AND dropped IS NOT NULL GROUP BY b ORDER BY b", (step, step, since))]
    env = db("SELECT ts / ? * ? AS b, AVG(temp), AVG(sats), AVG(view) FROM env WHERE ts >= ? GROUP BY b ORDER BY b",
             (step, step, since))
    out["temp"] = [[b, t] for b, t, _, _ in env if t is not None]
    out["sats"] = [[b, s] for b, _, s, _ in env if s is not None]
    out["sats_view"] = [[b, v] for b, _, _, v in env if v is not None]
    out["compare"] = {}
    for (name,) in db("SELECT DISTINCT name FROM ntp WHERE ts >= ? AND rel IS NOT NULL", (since,)):
        out["compare"][name] = [list(r) for r in db(
            "SELECT ts / ? * ? AS b, AVG(rel) FROM ntp WHERE name = ? AND ts >= ? AND rel IS NOT NULL "
            "GROUP BY b ORDER BY b", (step, step, name, since))]
    out["rtt"] = [list(r) for r in db(
        "SELECT ts / ? * ? AS b, AVG(delay) FROM ntp WHERE name = 'esp32' AND ts >= ? GROUP BY b ORDER BY b",
        (step, step, since))]
    return out


def to_json(obj):
    return json.dumps(obj, allow_nan=False, separators=(",", ":")).encode()


# ------------------------------------------------------------------- http ----

class Server(ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 128
    slots = threading.BoundedSemaphore(MAX_CONN)

    def process_request(self, request, client_address):
        if not self.slots.acquire(blocking=False):  # pylint: disable=consider-using-with
            self.shutdown_request(request)
            return
        super().process_request(request, client_address)

    def process_request_thread(self, request, client_address):
        try:
            super().process_request_thread(request, client_address)
        finally:
            self.slots.release()


class Handler(BaseHTTPRequestHandler):
    server_version = "time-dashboard"
    sys_version = ""
    timeout = 10

    def send(self, code, body, ctype, cache_control):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", cache_control)
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header("Content-Security-Policy", state["csp"])
        self.end_headers()
        if self.command != "HEAD":
            self.wfile.write(body)

    def do_GET(self):  # pylint: disable=invalid-name
        url = urlsplit(self.path)
        try:
            if url.path == "/":
                self.send(200, state["page"], "text/html; charset=utf-8", "max-age=300")
            elif url.path == "/api/status" and not url.query:
                self.send(200, to_json(api_status()), "application/json", "no-store")
            elif url.path == "/api/history" and url.query in HISTORY_QUERIES:
                span = HISTORY_QUERIES[url.query]
                self.send(200, cached(f"hist-{span}", lambda: to_json(api_history(span))),
                          "application/json", "max-age=30")
            elif url.path == "/healthz":
                self.send(200, b"ok\n", "text/plain", "no-store")
            else:
                self.send(404, b"Not found\n", "text/plain; charset=utf-8", "max-age=300")
        except (BrokenPipeError, ConnectionResetError, TimeoutError):
            pass
        except Exception as e:  # pylint: disable=broad-exception-caught
            log(f"http: {type(e).__name__}: {e}")
            try:
                self.send(500, b"Internal error\n", "text/plain; charset=utf-8", "no-store")
            except OSError:
                pass

    do_HEAD = do_GET

    def send_error(self, code, message=None, explain=None):
        self.close_connection = True
        try:
            self.send(code, b"Bad request\n", "text/plain; charset=utf-8", "no-store")
        except OSError:
            pass

    def log_message(self, format, *args):  # pylint: disable=redefined-builtin
        pass


def csp_hash(page, tag):
    body = re.search(rf"<{tag}>(.*?)</{tag}>", page, re.S)[1]
    return "'sha256-" + base64.b64encode(hashlib.sha256(body.encode()).digest()).decode() + "'"


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    with open(os.path.join(here, "index.html"), encoding="utf-8") as f:
        page = f.read().replace("__TITLE__", html.escape(TITLE)).replace("__SUBTITLE__", html.escape(SUBTITLE))
    # Hash before inserting info.html so the CSP never allows scripts or styles from it.
    state["csp"] = (f"default-src 'none'; script-src {csp_hash(page, 'script')}; "
                    f"style-src {csp_hash(page, 'style')}; connect-src 'self'; img-src data:; "
                    "base-uri 'none'; form-action 'none'; frame-ancestors 'none'")
    try:
        with open(INFO_PATH, encoding="utf-8") as f:
            info = f.read().strip()
    except OSError:
        info = ""
    page = page.replace("__INFO__", f'<section class="info">\n{info}\n</section>' if info else "")
    state["page"] = page.encode()
    os.makedirs(os.path.dirname(os.path.abspath(DB_PATH)), exist_ok=True)
    state["db"] = sqlite3.connect(DB_PATH, check_same_thread=False)
    state["db"].execute("PRAGMA journal_mode=WAL")
    state["db"].executescript(SCHEMA)
    for sql in MIGRATIONS:  # add columns to databases created by older versions
        try:
            state["db"].execute(sql)
        except sqlite3.OperationalError:
            pass  # column already exists
    for fn in (metrics_poller, ntp_prober):
        threading.Thread(target=fn, daemon=True).start()
    log(f"time-dashboard on {BIND or '*'}:{PORT}, polling {ESP32_URL}, db {DB_PATH}")
    Server((BIND, PORT), Handler).serve_forever()


if __name__ == "__main__":
    main()
