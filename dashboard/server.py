"""Team 39 inventory dashboard server.

Stores every event from the ESP32 in a local SQLite database and serves the web page.

Run:      python server.py
Open:     http://localhost:8000
Standard library only, so nothing needs installing.
"""
import json
import os
import threading
from contextlib import contextmanager
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse
import sqlite3

HERE = os.path.dirname(os.path.abspath(__file__))
DB_PATH = os.path.join(HERE, "inventory.db")
PORT = int(os.environ.get("PORT", "8000"))
# The ESP32 must send this key. Change it, and put the same value in the ESP32 code.
API_KEY = os.environ.get("TEAM39_API_KEY", "team39-change-me")
KINDS = {"store", "production", "theft_alert", "low_stock", "reading"}
WRITE_LOCK = threading.Lock()


@contextmanager
def db():
    conn = sqlite3.connect(DB_PATH, timeout=10)
    conn.row_factory = sqlite3.Row
    try:
        yield conn
        conn.commit()
    finally:
        conn.close()


def init_db():
    with db() as c:
        c.executescript("""
        CREATE TABLE IF NOT EXISTS events (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            ts TEXT NOT NULL,
            kind TEXT NOT NULL,
            item TEXT,
            quantity INTEGER,
            height_mm REAL,
            ir_in INTEGER,
            ir_out INTEGER,
            message TEXT
        );
        CREATE TABLE IF NOT EXISTS stock (
            item TEXT PRIMARY KEY,
            expected_qty INTEGER NOT NULL,
            updated TEXT NOT NULL
        );
        """)
        # Add the box columns to an older database if they are missing.
        have = {row["name"] for row in c.execute("PRAGMA table_info(stock)")}
        for col, kind in (("tag_uid", "TEXT"), ("thickness_mm", "REAL"),
                          ("start_qty", "INTEGER"), ("production_total", "INTEGER")):
            if col not in have:
                c.execute("ALTER TABLE stock ADD COLUMN %s %s" % (col, kind))


def optional(data, key, cast):
    """Return data[key] converted with cast, or None if it is missing or empty."""
    value = data.get(key)
    if value is None or value == "":
        return None
    return cast(value)


def clean_event(data):
    """Check one event from the ESP32 and return it in a safe form."""
    kind = str(data.get("kind", "")).strip()
    if kind not in KINDS:
        raise ValueError("kind must be one of: " + ", ".join(sorted(KINDS)))
    item = str(data.get("item", "") or "")[:40] or None
    message = str(data.get("message", "") or "")[:200] or None

    def number(key, cast):
        value = data.get(key)
        if value is None or value == "":
            return None
        return cast(value)

    return {
        "kind": kind,
        "item": item,
        "quantity": number("quantity", int),
        "height_mm": number("height_mm", float),
        "ir_in": number("ir_in", int),
        "ir_out": number("ir_out", int),
        "message": message,
    }


def now():
    return datetime.now().isoformat(timespec="seconds")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass  # keep the console quiet

    def send_json(self, status, payload):
        body = json.dumps(payload).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_file(self, path, content_type):
        with open(path, "rb") as f:
            body = f.read()
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def read_json(self):
        length = int(self.headers.get("Content-Length", 0))
        if length > 20000:
            raise ValueError("request too large")
        return json.loads(self.rfile.read(length) or b"{}")

    def do_GET(self):
        url = urlparse(self.path)
        if url.path in ("/", "/index.html"):
            return self.send_file(os.path.join(HERE, "index.html"), "text/html; charset=utf-8")

        if url.path.startswith("/fonts/"):
            # Only plain font file names inside the fonts folder (no sub-folders, no "..").
            name = os.path.basename(url.path)
            kinds = {".ttf": "font/ttf", ".otf": "font/otf", ".woff": "font/woff", ".woff2": "font/woff2"}
            ext = os.path.splitext(name)[1].lower()
            path = os.path.join(HERE, "fonts", name)
            if ext in kinds and os.path.isfile(path):
                return self.send_file(path, kinds[ext])
            return self.send_json(404, {"error": "font not found"})

        if url.path.startswith("/media/"):
            # Optional background video: dashboard/media/background.mp4 or background.webm only.
            name = os.path.basename(url.path)
            kinds = {"background.mp4": "video/mp4", "background.webm": "video/webm",
                     "background.mp3": "audio/mpeg"}
            path = os.path.join(HERE, "media", name)
            if name in kinds and os.path.isfile(path):
                return self.send_file(path, kinds[name])
            return self.send_json(404, {"error": "no video"})

        if url.path == "/api/events":
            query = parse_qs(url.query)
            only_alerts = query.get("alerts", ["0"])[0] == "1"
            limit = min(max(int(query.get("limit", ["100"])[0]), 1), 500)
            sql = "SELECT * FROM events"
            if only_alerts:
                sql += " WHERE kind = 'theft_alert'"
            sql += " ORDER BY id DESC LIMIT ?"
            with db() as c:
                rows = [dict(r) for r in c.execute(sql, (limit,))]
            return self.send_json(200, rows)

        if url.path == "/api/summary":
            with db() as c:
                stock = [dict(r) for r in c.execute("SELECT * FROM stock ORDER BY item")]
                counts = {r["kind"]: r["n"] for r in
                          c.execute("SELECT kind, COUNT(*) AS n FROM events GROUP BY kind")}
                last = c.execute("SELECT ts FROM events ORDER BY id DESC LIMIT 1").fetchone()
            return self.send_json(200, {
                "stock": stock,
                "counts": counts,
                "last_seen": last["ts"] if last else None,
            })

        self.send_json(404, {"error": "not found"})

    def do_POST(self):
        url = urlparse(self.path)
        try:
            data = self.read_json()
        except (ValueError, json.JSONDecodeError) as err:
            return self.send_json(400, {"error": "bad JSON: %s" % err})

        if url.path == "/api/events":
            if self.headers.get("X-API-Key") != API_KEY:
                return self.send_json(401, {"error": "wrong or missing X-API-Key"})
            try:
                event = clean_event(data)
            except (ValueError, TypeError) as err:
                return self.send_json(400, {"error": str(err)})

            with WRITE_LOCK, db() as c:
                cur = c.execute(
                    "INSERT INTO events (ts, kind, item, quantity, height_mm, ir_in, ir_out, message)"
                    " VALUES (?, ?, ?, ?, ?, ?, ?, ?)",
                    (now(), event["kind"], event["item"], event["quantity"], event["height_mm"],
                     event["ir_in"], event["ir_out"], event["message"]))
                new_id = cur.lastrowid
                # Store adds to the expected stock, production takes away from it.
                if event["item"] and event["quantity"] and event["kind"] in ("store", "production"):
                    change = event["quantity"] if event["kind"] == "store" else -event["quantity"]
                    c.execute(
                        "INSERT INTO stock (item, expected_qty, updated) VALUES (?, MAX(?, 0), ?)"
                        " ON CONFLICT(item) DO UPDATE SET"
                        " expected_qty = MAX(expected_qty + ?, 0), updated = excluded.updated",
                        (event["item"], change, now(), change))
            return self.send_json(201, {"id": new_id})

        if url.path == "/api/stock":
            # Set the expected quantity from the dashboard page (local use).
            try:
                item = str(data["item"]).strip()[:40]
                qty = int(data["expected_qty"])
                if not item or qty < 0:
                    raise ValueError
                tag_uid = str(data.get("tag_uid") or "")[:20] or None
                thickness = optional(data, "thickness_mm", float)
                start = optional(data, "start_qty", int)
                produced = optional(data, "production_total", int)
            except (KeyError, ValueError, TypeError):
                return self.send_json(400, {"error": "need item (text) and expected_qty (0 or more)"})
            with WRITE_LOCK, db() as c:
                c.execute(
                    "INSERT INTO stock (item, expected_qty, updated, tag_uid, thickness_mm, start_qty,"
                    " production_total) VALUES (?, ?, ?, ?, ?, ?, ?)"
                    " ON CONFLICT(item) DO UPDATE SET expected_qty = excluded.expected_qty,"
                    " updated = excluded.updated,"
                    " tag_uid = COALESCE(excluded.tag_uid, stock.tag_uid),"
                    " thickness_mm = COALESCE(excluded.thickness_mm, stock.thickness_mm),"
                    " start_qty = COALESCE(excluded.start_qty, stock.start_qty),"
                    " production_total = COALESCE(excluded.production_total, stock.production_total)",
                    (item, qty, now(), tag_uid, thickness, start, produced))
            return self.send_json(200, {"ok": True})

        self.send_json(404, {"error": "not found"})


if __name__ == "__main__":
    init_db()
    server = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    print("Dashboard running: http://localhost:%d" % PORT)
    print("Database file:     %s" % DB_PATH)
    server.serve_forever()
