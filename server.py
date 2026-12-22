#!/usr/bin/env python3
"""LifeRoute server: web dashboard (desktop + mobile) for the ESP32 fire panel gateway.

  python server.py                 # listen for the ESP32 on tcp/9000 (Wi-Fi), dashboard on http://<pc>:8080
  python server.py --direct        # no hardware: built-in panel simulator
Worker dashboard and RESET authentication: --user/--password. ACK/SILENCE need an authenticated worker session.
State, log and the fault-sensor ticket table persist in bridge.db.
States: ALARM, SUPERVISORY, TROUBLE.  The ESP32 sends changes at once and ONE status/poll report every 30 s
(per panel: up/down + counts, ticket summary).  Link rules shown on the website:
  * gateway offline  = nothing received from the ESP32 for 90 s
  * panel offline    = the ESP32 reports no POLL from the panel for 10 s (panel_link event, at once)
  * temporary serial = the ESP32 lost Wi-Fi/server and talks through the PC relay (panel_to_esp32.py)
"""
import argparse
import csv
import hmac
from http.cookies import SimpleCookie
import secrets
import hashlib
import os
import re
import io
import json
import queue
import socket
import sqlite3
import threading
import time
from collections import defaultdict, deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse
from urllib.request import Request, urlopen

from panel_sim import PanelSim
from fire_safety import FireSafetyModel
import random
from protocol import (DETECTORS_PER_LOOP, LOOPS, MODULES_PER_LOOP, POINT_EVENTS, ZONES_PER_LOOP, ZONES_PER_NODE,
                      LineParser, latency_us, make_addr, state_key, zone_points)

HERE = Path(__file__).parent
ACTIONS = ("ACK", "SILENCE", "RESET")
ORDER = {"ALARM": 0, "SUPERVISORY": 1, "TROUBLE": 2}
FLAG = {"ACK": "acked", "SILENCE": "silenced", "RESET": "reset"}
GW_OFFLINE_S = 90       # no message from the gateway for this long = gateway offline (1 min 30 s)
PANEL_OFFLINE_S = 10    # no POLL from the panel for this long = panel offline
ROOM_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._/-]{0,11}$")


class Bridge:
    def __init__(self, db, user, password, nodes, mode, residents_file=None, gateway_token=""):
        self.lock = threading.RLock()
        self.user, self.password, self.nodes, self.mode = user, password, nodes, mode
        self.path, self.gw_ip = "", ""                  # wifi / serial / direct, and the gateway address
        self.resident_fails = {}   # ip -> (wrong tries, locked-until); resident password throttle
        self.panel, self.sensors, self.fails = {}, {}, {}   # node -> (up, since); addr -> ticket row; ip -> (n, until)
        self.conns, self.conn_lock = [], threading.Lock()
        self.active, self.silenced, self.clients = {}, {}, []
        self.public_clients = []
        self.sessions = {}  # opaque worker sessions: token -> (worker ID, expiry)
        self.recent = deque(maxlen=300)
        self.last_rx, self.stats = 0.0, {}
        self.poll, self.sync = {}, {}                  # node -> last poll time / counts matched?
        self.cmdq = queue.Queue()
        # Latest compact fire-model summary for the ESP32 OLED. A new TCP/serial
        # gateway connection receives the latest sequence even if it connected late.
        self.gateway_telemetry_lock = threading.Lock()
        self.gateway_telemetry_seq = 0
        self.gateway_telemetry_fingerprint = None
        self.gateway_telemetry_line = None
        self.series, self.evt = deque(maxlen=360), deque(maxlen=5000)
        self.emergency = FireSafetyModel()
        self.gateway_token = gateway_token
        self.resident_registry = {}  # only entries with a password hash can use normal sign-in
        self.room_nodes = {}         # room -> graph node; room-only emergency access does not require a password
        self.resident_reports = {}   # room number only; in-memory self-reported status/location
        self.help_requests = deque(maxlen=200)
        self.manual_acks = {}        # room -> route version its device confirmed (delivery counter)
        self.sms_number = os.environ.get("FIRE_SMS_FALLBACK_NUMBER", "").strip()
        self.telegram_token = os.environ.get("FIRE_TELEGRAM_BOT_TOKEN", "").strip()
        self.telegram_chat = os.environ.get("FIRE_TELEGRAM_CHAT_ID", "").strip()
        self.telegram_ready = bool(self.telegram_token and self.telegram_chat)
        self.notified_incident = False
        self._load_residents(residents_file)
        self.routing_test = self.emergency.test_random_scenarios(1000)
        self.db = sqlite3.connect(db, check_same_thread=False)
        self.db.execute("create table if not exists log(id integer primary key, ts real, kind text, body text)")
        self.db.execute("create table if not exists active(k text primary key, body text)")
        self.db.execute("create table if not exists sensors(addr text primary key, body text)")
        for _, body in self.db.execute("select addr, body from sensors"):
            r = json.loads(body)
            self.sensors[r["addr"]] = r
        for _, body in self.db.execute("select k, body from active"):
            e = json.loads(body)
            if e.get("state") in ORDER:                # ignore points saved by the old version
                self.active[e["key"]] = e
        # Map the whole inventory before any alarm can arrive, then replay alarms saved before a restart.
        rows = json.loads((HERE / "aurelia_points.json").read_text(encoding="utf-8"))
        self.mapped_points = self.emergency.register_sensor_map(
            [{"addr": r["addr"], "node": r["graph_node"]} for r in rows])
        for ev in self.active.values():
            if ev.get("state") == "ALARM":
                self.emergency.set_alarm(ev)
        for (body,) in self.db.execute("select body from log order by id desc limit 300"):
            self.recent.append(json.loads(body))
        # Rescue-team overrides survive a server restart in the middle of an incident.
        self.db.execute("create table if not exists evac(k text primary key, body text)")
        row = self.db.execute("select body from evac where k='state'").fetchone()
        if row:
            try:
                self.emergency.restore_manual(json.loads(row[0]))
            except (ValueError, TypeError) as ex:
                print("rescue state not restored:", ex, flush=True)

    def create_session(self, user):
        now = time.time()
        self.sessions = {k: v for k, v in self.sessions.items() if v[1] > now}
        token = secrets.token_urlsafe(32)
        self.sessions[token] = (str(user)[:32], now + 8 * 3600)
        return token

    def session_user(self, headers):
        cookie = SimpleCookie()
        try:
            cookie.load(headers.get("Cookie", ""))
            morsel = cookie.get("liferoute_worker")
            token = morsel.value if morsel else ""
        except Exception:
            token = ""
        session = self.sessions.get(token)
        if not session or session[1] <= time.time():
            self.sessions.pop(token, None)
            return None
        return session[0]

    def _load_residents(self, residents_file):
        """Optional room-only registry: {room: {node, password_salt, password_pbkdf2}}; no names or contacts."""
        if not residents_file:
            return
        path = Path(residents_file)
        if not path.is_absolute():
            path = HERE / path
        if not path.exists():
            return
        try:
            raw = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(raw, dict):
                raise ValueError("registry root must be an object")
            for room, profile in raw.items():
                if not isinstance(room, str) or not ROOM_RE.fullmatch(room) or not isinstance(profile, dict):
                    continue
                node = self.emergency.canonical_node(profile.get("node"))
                if not isinstance(node, str) or node not in self.emergency.nodes:
                    continue
                self.room_nodes[room] = node
                salt_hex = profile.get("password_salt", "")
                digest = profile.get("password_pbkdf2", "")
                # Password hashes remain optional for emergency access, but both are
                # required before this room can use the separate normal-login endpoint.
                if (isinstance(salt_hex, str) and re.fullmatch(r"[0-9a-fA-F]{32}", salt_hex)
                        and isinstance(digest, str) and re.fullmatch(r"[0-9a-fA-F]{64}", digest)):
                    self.resident_registry[room] = {"room": room, "node": node,
                                                    "password_salt": salt_hex.lower(),
                                                    "password_pbkdf2": digest.lower()}
        except (OSError, ValueError) as ex:
            print("resident registry not loaded:", ex, flush=True)

    def resolve_room_node(self, room):
        """Resolve a flat number to its graph node. Each flat is one node at its main door.

        Order: exact registry entry, then the flat number itself (the building has a fixed set of
        25 flats: 101-104 and 201-203 ... 801-803), then floor-only inference for odd numbers.
        """
        node = self.room_nodes.get(room)
        if node:
            return node, "registered"
        node = self.emergency.flat_node(room)
        if node:
            return node, "registered"
        digits = re.sub(r"\D", "", room or "")
        floor = None
        if len(digits) == 3:
            candidate = int(digits[0])
            if 1 <= candidate <= 8:
                floor = candidate
        elif len(digits) == 4:
            candidate = int(digits[:2])
            if 1 <= candidate <= 8:
                floor = candidate
        if floor is not None:
            return f"L{floor}:A_flat", "floor-inferred"
        return None, "unmapped"

    def resident_login(self, room, password):
        if not isinstance(room, str) or not ROOM_RE.fullmatch(room) or not isinstance(password, str):
            return None
        profile = self.resident_registry.get(room)
        if not profile:
            return None
        salt = bytes.fromhex(profile["password_salt"])
        digest = hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, 260_000).hex()
        if not hmac.compare_digest(digest, profile["password_pbkdf2"]):
            return None
        return {"room": room, "node": profile["node"]}

    def fire_active(self):
        """True only for a real panel ALARM or a modelled fire. A resident help request does NOT count,
        otherwise anyone could unlock password-free access by sending a fake SOS."""
        return self.emergency.has_alarm()

    def resident_throttle(self, ip):
        """Seconds left on a lockout for this address (0 = not locked)."""
        now = time.time()
        with self.lock:
            _, until = self.resident_fails.get(ip, (0, 0))
        return int(until - now) + 1 if until > now else 0

    def resident_record(self, ip, ok):
        """Five wrong passwords from one address lock resident sign-in for 30 s."""
        now = time.time()
        with self.lock:
            if ok:
                self.resident_fails.pop(ip, None)
                return
            n, until = self.resident_fails.get(ip, (0, 0))
            if until and until <= now:
                n = 0
            n += 1
            self.resident_fails[ip] = (n, now + 30 if n >= 5 else 0)

    def resident_access(self, room, password, ip="local"):
        status, payload = self._resident_access(room, password, ip)
        if status == 200 and self.sms_number:
            payload["sms_number"] = self.sms_number
        return status, payload

    def _resident_access(self, room, password, ip):
        """Returns (http_status, payload). Password needed normally; optional while a fire is active."""
        if not isinstance(room, str) or not ROOM_RE.fullmatch(room):
            return 400, {"error": "Enter a valid room number"}
        password = password if isinstance(password, str) else ""
        if self.fire_active():
            # Emergency: never block anyone, never count tries, ignore a wrong password.
            node, source = self.resolve_room_node(room)
            return 200, {"ok": True, "room": room, "node": node, "registered": source == "registered",
                         "location_source": source, "mode": "fire access", "password_required": False}
        wait = self.resident_throttle(ip)
        if wait:
            return 429, {"error": "Too many wrong attempts - wait %d s" % wait}
        if not password:
            return 401, {"error": "Enter your password. It is only optional while a fire alarm is active.",
                         "password_required": True}
        session = self.resident_login(room, password)
        self.resident_record(ip, bool(session))
        if not session:
            return 401, {"error": "Room number or password not recognised. Rooms must be registered by building management.",
                         "password_required": True}
        return 200, {"ok": True, **session, "registered": True, "location_source": "registered",
                     "mode": "password sign-in", "password_required": True}

    def emergency_location(self, room, node, status="unaccounted", source="self-reported"):
        if not isinstance(room, str) or not ROOM_RE.fullmatch(room):
            return False
        node = self.emergency.canonical_node(node)
        if node is not None and node not in self.emergency.nodes:
            return False
        if source not in ("self-reported", "registered", "floor-inferred"):
            source = "self-reported"
        node = node or self.room_nodes.get(room)
        self.resident_reports[room] = {"room": room, "node": node, "status": status,
                                       "source": source, "updated_at": time.time()}
        self.push()
        return True

    def resident_help(self, room, node=None):
        if not self.emergency_location(room, node, "needs_help"):
            return False
        event = {"room": room, "node": self.resident_reports[room].get("node"),
                 "status": "needs_help", "ts": time.time()}
        self.help_requests.appendleft(event)
        self.notify_telegram("SOS · ROOM " + room)
        self.push()
        return True

    def resident_checkin(self, room, status):
        if status not in ("safe", "out", "assembly"):
            return False
        if not isinstance(room, str) or not ROOM_RE.fullmatch(room):
            return False
        profile = self.resident_reports.get(room, {})
        self.resident_reports[room] = {"room": room, "node": profile.get("node") or
                                       (self.resident_registry.get(room) or {}).get("node"),
                                       "status": status, "source": "self-reported", "updated_at": time.time()}
        self.notify_telegram(status.upper() + " CHECK-IN · ROOM " + room)
        self.push()
        return True

    # ---- rescue-team routes -------------------------------------------------------------
    @staticmethod
    def _clean_floors(floors):
        return sorted({f for f in floors if isinstance(f, int) and not isinstance(f, bool) and 0 <= f <= 9}) \
            if isinstance(floors, list) else []

    def _evac_save(self):
        self.db.execute("replace into evac values('state', ?)", (json.dumps(self.emergency.export_manual()),))
        self.db.commit()

    def evac_preview(self, waypoints, room=None, complete=False, floors=None):
        """Stitch a draft route and grade it green / amber / red. Nothing is stored or sent."""
        with self.lock:
            model = self.emergency
            wps, err = model.validate_waypoints(waypoints)
            if err:
                return 400, {"error": err}
            if complete:
                wps = model.complete_to_exit(wps)
            res = model.stitch(wps)
            if not res["ok"]:
                return 409, {"error": res["error"]}
            scope = self._clean_floors(floors) or res["floors"]
            res["scope_floors"] = scope
            if room:
                if not isinstance(room, str) or not ROOM_RE.fullmatch(room):
                    return 400, {"error": "Enter a valid flat number"}
                node, source = self.resolve_room_node(room)
                if not node:
                    return 404, {"error": "Flat %s is not mapped to a floor" % room}
                res["resident"] = dict(model.preview_for(node, res, scope), room=room, source=source)
            return 200, res

    def evac_publish(self, waypoints, floors, who, ip):
        with self.lock:
            res = self.emergency.publish_manual(waypoints, self._clean_floors(floors))
            if not res["ok"]:
                return 409, {"error": res["error"]}
            self.manual_acks = {}                      # new version: the delivery counter restarts at 0
            self._evac_save()
            delivery = self.evac_delivery()
        self.handle({"type": "evac", "action": "PUBLISH", "version": res["version"], "by": ip, "user": who,
                     "text": "route v%d · %d points · floors %s · %s" % (
                         res["version"], len(res["waypoints"]), ",".join(map(str, res["scope_floors"])),
                         res["level_name"].upper())})
        return 200, {"ok": True, "version": res["version"], "scope_floors": res["scope_floors"],
                     "level_name": res["level_name"], "targeted": (delivery or {}).get("targeted", 0)}

    def evac_revoke(self, who, ip):
        with self.lock:
            had = self.emergency.revoke_manual()
            self.manual_acks = {}
            self._evac_save()
        if had:
            self.handle({"type": "evac", "action": "REVOKE", "by": ip, "user": who, "text": "rescue route removed"})
        return 200, {"ok": True, "revoked": had}

    def evac_block(self, node, blocked, who, ip):
        with self.lock:
            ok, err = self.emergency.set_manual_block(node, bool(blocked))
            if not ok:
                return 400, {"error": err}
            self._evac_save()
            label = self.emergency.nodes[node].label
        self.handle({"type": "evac", "action": "CLOSE" if blocked else "OPEN", "by": ip, "user": who, "text": label})
        return 200, {"ok": True, "node": node, "blocked": bool(blocked)}

    def evac_ack(self, room, version):
        """A resident device confirms it is showing the current rescue route."""
        if not isinstance(room, str) or not ROOM_RE.fullmatch(room) or isinstance(version, bool) \
                or not isinstance(version, int):
            return False
        with self.lock:
            mr = self.emergency.manual_route
            if not mr or mr["version"] != version or len(self.manual_acks) > 2000:
                return False
            new = self.manual_acks.get(room) != version
            self.manual_acks[room] = version
        if new:
            self.push()
        return True

    def evac_delivery(self):
        """Delivered / targeted counter for the live route. Device-reported, not a read receipt from a person."""
        mr = self.emergency.manual_route
        if not mr:
            return None
        scope, version = set(mr["scope_floors"]), mr["version"]
        delivered = {r for r, v in self.manual_acks.items() if v == version}
        targeted = set(delivered)
        for room in set(self.room_nodes) | set(self.resident_reports):
            node = (self.resident_reports.get(room) or {}).get("node") or self.resolve_room_node(room)[0]
            n = self.emergency.nodes.get(node)
            if n and n.floor in scope:
                targeted.add(room)
        return {"version": version, "targeted": len(targeted), "delivered": len(delivered),
                "pending": sorted(targeted - delivered)[:60], "connected": len(self.public_clients),
                "published_at": mr["published_at"]}

    def notify_telegram(self, message):
        """Send room/status-only notifications; never include resident names or profile fields."""
        if not self.telegram_ready:
            return False
        token, chat = self.telegram_token, self.telegram_chat
        payload = json.dumps({"chat_id": chat, "text": str(message)[:180],
                              "disable_web_page_preview": True}).encode("utf-8")

        def send_message():
            try:
                req = Request("https://api.telegram.org/bot" + token + "/sendMessage", data=payload,
                              headers={"Content-Type": "application/json"}, method="POST")
                with urlopen(req, timeout=5) as response:
                    response.read(128)
            except Exception as ex:
                print("Telegram notification failed:", ex, flush=True)
        threading.Thread(target=send_message, daemon=True).start()
        return True

    def emergency_snapshot(self):
        data = self.emergency.snapshot(self.resident_reports, list(self.help_requests))
        data["fire_active"] = self.fire_active()
        data["sms_fallback"] = {"configured": bool(self.sms_number)}
        data["telegram"] = {"configured": self.telegram_ready}
        data["routing_test"] = self.routing_test
        data["manual_delivery"] = self.evac_delivery()
        data["registered_rooms"] = len(self.room_nodes)
        data["registered_room_numbers"] = sorted(self.room_nodes)
        data["registered_room_locations"] = dict(self.room_nodes)
        data["assembly_point"] = os.environ.get("FIRE_ASSEMBLY_POINT", "").strip()
        data["maps_origin"] = os.environ.get("FIRE_MAPS_ORIGIN", "").strip()
        return data

    def public_emergency_snapshot(self):
        """Resident stream: building hazards/routes only, never room rosters or status reports."""
        data = self.emergency_snapshot()
        data.pop("residents", None)
        data.pop("help_requests", None)
        data.pop("registered_room_numbers", None)
        data.pop("registered_room_locations", None)
        data.pop("registered_rooms", None)
        data.pop("manual_delivery", None)       # resident devices never see who has / has not received the route
        return data

    def refresh_gateway_telemetry(self):
        """Build a compact, PII-free fire-model summary for the ESP32.

        Wire format (one newline-terminated command):
          !EMG seq active floor fire_count smoke_count blocked_count alarm_count max_smoke_pct source

        This is advisory model telemetry. It never changes panel ALARM states or controls evacuation.
        """
        model = self.emergency
        fire_items = sorted(model.flames.items(), key=lambda item: item[1])
        fire_ids = [node_id for node_id, _ in fire_items]
        alarm_ids = sorted(model.alarm_nodes)
        smoke_ids = sorted(
            node_id for node_id, level in model.smoke.items()
            if level >= 0.35 and node_id not in model.flames and node_id not in model.alarm_nodes
        )
        blocked_ids = sorted(model.blocked_nodes())
        incident = bool(fire_ids or alarm_ids or model.manual_calls)
        source = fire_ids[0] if fire_ids else (alarm_ids[0] if alarm_ids else "-")
        source = re.sub(r"[^A-Za-z0-9:_-]", "_", str(source))[:31] or "-"
        source_node = model.nodes.get(source)
        floor = int(source_node.floor) if source_node else -1
        max_smoke_pct = max(0, min(100, int(round(max(model.smoke.values(), default=0.0) * 100))))

        fingerprint = (
            incident, floor, tuple(fire_ids), tuple(smoke_ids), tuple(blocked_ids),
            tuple(alarm_ids), max_smoke_pct, source,
        )
        with self.gateway_telemetry_lock:
            if fingerprint == self.gateway_telemetry_fingerprint:
                return
            self.gateway_telemetry_fingerprint = fingerprint
            self.gateway_telemetry_seq = (self.gateway_telemetry_seq + 1) & 0xFFFFFFFF
            if self.gateway_telemetry_seq == 0:
                self.gateway_telemetry_seq = 1
            self.gateway_telemetry_line = (
                "!EMG %u %d %d %d %d %d %d %d %s\n" % (
                    self.gateway_telemetry_seq, 1 if incident else 0, floor,
                    len(fire_ids), len(smoke_ids), len(blocked_ids), len(alarm_ids),
                    max_smoke_pct, source,
                )
            )

    def gateway_telemetry(self):
        with self.gateway_telemetry_lock:
            if not self.gateway_telemetry_line:
                return None, None
            return self.gateway_telemetry_seq, self.gateway_telemetry_line

    def counts(self, node):
        c = {k: 0 for k in ORDER}
        for v in self.active.values():
            if v["node"] == node and v["state"] in c:
                c[v["state"]] += 1
        return c

    def ticket(self, e):
        """One spike ticket from the gateway: count it against the sensor."""
        addr = e.get("addr")
        if not isinstance(addr, str):
            return
        r = self.sensors.setdefault(addr, {"addr": addr, "tickets": 0, "hist": []})
        r.update(node=e.get("node"), zone=e.get("zone"), device=e.get("device", ""))
        r["tickets"] += 1
        r.update(last_ts=e["ts"], panel_ts=e.get("panel_ts"), peak=e.get("peak"), dur=e.get("duration_s"),
                 window=e.get("count"), limit=e.get("limit"), window_s=e.get("window_s"))
        r["hist"] = (r["hist"] + [[e["ts"], e.get("peak"), e.get("duration_s")]])[-8:]
        self.db.execute("replace into sensors values(?,?)", (addr, json.dumps(r)))

    def merge_tickets(self, tk, ts):
        """The 30 s report lists the busiest sensors: a ticket lost on the way is made up here.
        Sensors missing from a complete list have no ticket inside the window any more."""
        tk = tk if isinstance(tk, list) else []
        if len(tk) < 8:
            listed = {x.get("a") for x in tk}
            for r in self.sensors.values():
                if r["addr"] not in listed:
                    r["window"] = 0
        for x in tk:
            addr, c = x.get("a"), x.get("c")
            if not isinstance(addr, str) or not isinstance(c, int):
                continue
            r = self.sensors.setdefault(addr, {"addr": addr, "tickets": 0, "hist": [], "last_ts": ts,
                                               "node": int(addr[1:3]) if addr[1:3].isdigit() else None,
                                               "zone": None, "device": "", "peak": x.get("p"), "dur": x.get("d")})
            r["tickets"] = max(r["tickets"], c)
            r["window"] = c
            self.db.execute("replace into sensors values(?,?)", (addr, json.dumps(r)))

    def handle(self, e, path=None):
        """path is set only for messages that really came from the gateway (wifi / serial / direct)."""
        with self.lock:
            e["ts"] = time.time()
            if path:
                self.last_rx, self.path = e["ts"], path
            t = e.get("type")
            if t in ("point", "panel") and e.get("state") == "ALARM":
                self.emergency.set_alarm(e)
                if not self.notified_incident:
                    self.notify_telegram("FIRE ALARM · " + str(e.get("addr", "PANEL"))[:40])
                    self.notified_incident = True
            if t == "reading":
                self.emergency.add_reading(e)
                self.emergency.update(e["ts"])
                self.push()
                return
            if t in ("point", "panel"):
                self.evt.append((e["ts"], e["state"]))
                key = e["addr"] if t == "point" else e["addr"] + "|" + e["text"]
                if e["state"] == "NORMAL":
                    self.active.pop(key, None)
                    self.db.execute("delete from active where k=?", (key,))
                elif e["state"] in ORDER:
                    e["key"], e["acked"], e["silenced"], e["reset"] = key, False, False, False
                    self.active[key] = e
                    self.db.execute("replace into active values(?,?)", (key, json.dumps(e)))
                    if e["state"] == "ALARM":
                        self.silenced[e["node"]] = False   # new alarm re-sounds the node
            elif t == "operator":
                if e["action"] == "ACK":
                    for v in self.active.values():
                        if v["node"] == e["node"]:
                            v["acked"] = True
                elif e["action"] == "SILENCE":
                    self.silenced[e["node"]] = True
                    for v in self.active.values():
                        if v["node"] == e["node"]:
                            v["silenced"] = True
                elif e["action"] == "RESET":           # reset sent: points stay shown until the panel's RESTORE arrives
                    for v in self.active.values():
                        if v["node"] == e["node"]:
                            v["reset"] = True
            elif t == "ticket":
                self.ticket(e)
            elif t == "panel_link":                    # sent at once when the panel stops / starts answering
                n = e.get("node")
                if isinstance(n, int) and 1 <= n <= self.nodes:
                    self.panel[n] = (bool(e.get("up")), e["ts"])
            elif t == "status":                        # the 30 s poll report: path, per-panel state + counts, tickets
                self.stats = e
                for x in e.get("nodes", []):
                    n = x.get("n")
                    if not isinstance(n, int) or not 1 <= n <= self.nodes:
                        continue
                    if x.get("age", -1) >= 0:
                        self.poll[n] = e["ts"] - x["age"]
                    up = x.get("up")
                    if up in (0, 1):
                        if n not in self.panel or self.panel[n][0] != bool(up):
                            self.panel[n] = (bool(up), e["ts"])
                    elif up == -1:
                        self.panel.pop(n, None)
                    c = self.counts(n)
                    self.sync[n] = (x.get("a"), x.get("t"), x.get("s")) == (c["ALARM"], c["TROUBLE"], c["SUPERVISORY"])
                self.merge_tickets(e.get("tk"), e["ts"])
                self.db.commit()
                self.push()
                return
            self.recent.appendleft(e)
            self.db.execute("insert into log(ts, kind, body) values(?,?,?)", (e["ts"], t, json.dumps(e)))
            self.db.commit()
            self.push()

    def item(self, act, key):
        """Mark one active point acked/silenced/reset. Returns (node, all_done) or None."""
        with self.lock:
            v = self.active.get(key)
            if not v:
                return None
            v[FLAG[act]] = True
            self.db.execute("replace into active values(?,?)", (key, json.dumps(v)))
            self.db.commit()
            done = all(x.get(FLAG[act]) for x in self.active.values() if x["node"] == v["node"])
            return v["node"], done

    def snapshot(self):
        with self.lock:
            act = sorted(self.active.values(), key=lambda v: (ORDER.get(v["state"], 9), -v["ts"]))
            now = time.time()
            rate = {k: [0] * 30 for k in ORDER}
            for t, st in self.evt:
                i = int((now - t) // 60)
                if i < 30 and st in rate:
                    rate[st][29 - i] += 1
            rd = lambda heat: max([v["value"] for v in act if v.get("value") is not None and (v["device"] == "HEAT") == heat] or [0])
            online = bool(self.last_rx) and now - self.last_rx < GW_OFFLINE_S
            health = {}
            for n in range(1, self.nodes + 1):
                since = None
                if not online:
                    up = None                          # gateway silent: the panel state is unknown
                elif self.mode == "simulator":
                    up = n in self.poll and now - self.poll[n] < PANEL_OFFLINE_S
                else:
                    up, since = self.panel.get(n, (None, None))
                health[n] = {"up": up, "since": since, "sync": self.sync.get(n)}
            sensors = [dict(r, nuisance=(r.get("window") or 0) > (r.get("limit") or 5)) for r in self.sensors.values()]
            sensors.sort(key=lambda r: (-r["tickets"], -(r.get("last_ts") or 0)))
            return {"series": list(self.series), "rate": rate, "readings": {"smoke": rd(False), "heat": rd(True)},
                    "gw": {"online": online, "path": self.path if online else None, "ip": self.gw_ip,
                           "age": now - self.last_rx if self.last_rx else None},
                    "active": act, "recent": list(self.recent)[:120], "silenced": self.silenced,
                    "link": online, "stats": self.stats, "nodes": self.nodes, "health": health,
                    "sensors": sensors, "mode": self.mode, "now": now,
                    "emergency": self.emergency_snapshot()}

    def sample(self):
        with self.lock:
            c = {k: 0 for k in ORDER}
            for v in self.active.values():
                if v["state"] in c:
                    c[v["state"]] += 1
            c["t"] = time.time()
            self.series.append(c)

    def push(self):
        self.refresh_gateway_telemetry()
        data = json.dumps(self.snapshot())
        public_data = json.dumps(self.public_emergency_snapshot())
        for q in list(self.clients):
            try:
                q.put_nowait(data)
            except queue.Full:
                pass
        for q in list(self.public_clients):
            try:
                q.put_nowait(public_data)
            except queue.Full:
                pass


def to_event(m, prev):
    """Direct mode: turn a protocol.py message into the same JSON the ESP32 sends."""
    ev = m["event"]
    if ev in ("ACK", "SILENCE", "RESET"):
        return {"type": "operator", "action": ev, "node": m["node"], "panel_ts": m["panel_ts"]}
    if ev not in POINT_EVENTS:
        return None
    key, new = state_key(m), POINT_EVENTS[ev]
    old = prev.get(key, "NORMAL")
    if old == new:
        return None
    prev[key] = new
    return {"type": "point" if m["loop"] else "panel", "node": m["node"], "addr": m["addr"],
            "zone": m["zone"], "device": m["dev"], "state": new, "prev": old, "value": m["value"],
            "text": m["text"], "panel_ts": m["panel_ts"]}


VERIFY_READINGS, VERIFY_GRACE_S, VERIFY_TIMEOUT_S = 2, 3.0, 12.0   # same spike watch as the ESP32
HEAT_ALARM_C, SMOKE_ALARM_OBSC = 57.0, 2.5


def direct_worker(b, a, sim):
    """Simulator mode: the panel verifies alarms itself; this worker runs the ESP32's spike watch + tickets."""
    lp, prev = LineParser(), {}
    cand, started, spikes, resets = {}, {}, defaultdict(list), {}   # cand: addr -> [first reading, count, t0, t_done]
    b.path = "direct"

    def ticket(m, now, t0):
        h = spikes[m["addr"]] = [t for t in spikes[m["addr"]] if now - t < 86400] + [now]
        b.handle({"type": "ticket", "kind": "SPIKE", "node": m["node"], "addr": m["addr"], "zone": m["zone"],
                  "device": m["dev"], "peak": m["value"] or 0, "duration_s": round(now - t0), "count": len(h),
                  "limit": 5, "window_s": 86400, "nuisance": len(h) > 5, "panel_ts": m["panel_ts"]})

    def apply(m, now):                                   # a state line from the panel: update the dashboard
        e = to_event(m, prev)
        if not e:
            return
        b.handle(e)
        if e["type"] != "point":
            return
        if e["state"] == "ALARM":
            started[e["addr"]] = (now, m)
        elif e["prev"] == "ALARM" and e["addr"] in started:   # alarm that cleared by itself quickly
            t0, m0 = started.pop(e["addr"])
            if e["state"] == "NORMAL" and now - t0 <= 15 and resets.get(e["node"], 0) < t0:
                ticket(m0, now, t0)

    while True:
        now = time.time()
        b.last_rx = now
        while not b.cmdq.empty():
            act, node = b.cmdq.get()
            if act == "RESET":
                resets[node] = now
            sim.command(now, act, node)
            b.handle({"type": "cmd", "action": act, "node": node, "ok": True})
        for m in lp.feed(sim.tick(now)):
            ev, addr = m["event"], m["addr"]
            if ev == "POLL":
                b.poll[m["node"]] = now
                continue
            if ev == "READING":
                if m["kind"] == "D" and m["value"] is not None:
                    b.handle({"type": "reading", "addr": addr, "node": m["node"],
                              "zone": m["zone"], "device": m["dev"], "value": m["value"],
                              "panel_ts": m["panel_ts"]})
                if m["kind"] != "D" or m["value"] is None:
                    continue
                level = HEAT_ALARM_C if m["dev"] == "HEAT" else SMOKE_ALARM_OBSC
                c = cand.get(addr)
                if not c:
                    if m["value"] >= level and prev.get(addr, "NORMAL") != "ALARM":
                        cand[addr] = [m, 1, now, None]
                    continue
                c[1] += 1
                if m["value"] < level:                   # dropped back: the panel will not alarm
                    ticket(*cand.pop(addr)[:1], now, c[2])
                elif c[1] > VERIFY_READINGS and not c[3]:
                    c[3] = now
                continue
            if m["loop"]:
                cand.pop(addr, None)                     # the panel decided
            apply(m, now)
        for addr, c in list(cand.items()):               # the panel stayed silent: ticket
            if (c[3] and now - c[3] > VERIFY_GRACE_S) or now - c[2] > VERIFY_TIMEOUT_S:
                ticket(cand.pop(addr)[0], now, c[2])
        time.sleep(0.05)


def gw_conn(b, sock, ip):
    """One TCP connection from the ESP32 (Wi-Fi) or from the PC relay (temporary serial)."""
    c = type("Conn", (), {})()
    c.sock, c.path, c.last, c.lock = sock, "wifi", time.time(), threading.Lock()
    c.last_emergency_seq = 0
    sock.settimeout(1.0)
    authed, opened = False, time.time()
    buf = b""
    try:
        while time.time() - c.last < GW_OFFLINE_S:     # status report arrives every 30 s
            if not authed and (time.time() - opened > 10 or len(buf) > 4096):
                break
            try:
                d = sock.recv(4096)
            except socket.timeout:
                continue
            if not d:
                break
            buf, c.last = buf + d, time.time()
            while b"\n" in buf:
                raw, buf = buf.split(b"\n", 1)
                line = raw.decode("utf-8", "replace").strip()
                if not line.startswith("@ "):
                    continue
                try:
                    msg = json.loads(line[2:])
                except ValueError:
                    continue
                if not isinstance(msg, dict):
                    continue
                token = msg.pop("token", None)
                if not authed:
                    if not (b.gateway_token and msg.get("type") == "hello" and isinstance(token, str)
                            and hmac.compare_digest(token.encode(), b.gateway_token.encode())):
                        print("gateway rejected (bad or missing token) from", ip, flush=True)
                        return
                    authed = True
                    with b.conn_lock:
                        b.conns.append(c)
                    print("gateway connected from", ip, flush=True)
                if msg.get("type") == "hello":
                    c.path = "serial" if msg.get("path") == "serial" else "wifi"
                b.gw_ip = ip
                try:
                    b.handle(msg, c.path)
                except Exception as ex:                # one bad message must not drop the link
                    print("bad message:", ex, flush=True)
    except OSError:
        pass
    finally:
        with b.conn_lock:
            if c in b.conns:
                b.conns.remove(c)
        sock.close()
        print("gateway disconnected (%s)" % ip, flush=True)


def dispatcher(b):
    """Send operator commands plus the latest compact emergency summary to gateways.

    The same line protocol works over direct ESP32 Wi-Fi TCP and the PC's temporary
    USB-serial relay. Telemetry is sent once per sequence per connection; reconnects
    automatically receive the latest state.
    """
    while True:
        with b.conn_lock:
            conns = list(b.conns)
        if not conns:
            time.sleep(0.1)
            continue

        try:
            act, node = b.cmdq.get_nowait()
        except queue.Empty:
            act, node = None, None

        emg_seq, emg_line = b.gateway_telemetry()
        sent_any = False
        for c in conns:
            try:
                with c.lock:
                    if act is not None:
                        c.sock.sendall(("!%s %d\n" % (act, node)).encode("ascii"))
                        sent_any = True
                    if emg_line and emg_seq > c.last_emergency_seq:
                        c.sock.sendall(emg_line.encode("ascii"))
                        c.last_emergency_seq = emg_seq
                        sent_any = True
            except OSError:
                pass

        if not sent_any:
            time.sleep(0.1)


def tcp_worker(b, a, sim):
    srv = socket.socket()
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind(("0.0.0.0", a.gw_port))
    srv.listen(5)
    print("waiting for the ESP32 (Wi-Fi) or the PC relay (serial) on tcp/%d" % a.gw_port, flush=True)
    threading.Thread(target=dispatcher, args=(b,), daemon=True).start()
    while True:
        conn, addr = srv.accept()
        threading.Thread(target=gw_conn, args=(b, conn, addr[0]), daemon=True).start()


def supervised(fn, *args):
    while True:
        try:
            fn(*args)
        except Exception as ex:                    # port unplugged, etc.
            print("worker error:", ex, "- retrying in 3 s", flush=True)
            time.sleep(3)


B = None


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def send(self, code, body, ctype="application/json", headers=None):
        if not isinstance(body, (bytes, str)):
            body = json.dumps(body)
        body = body.encode() if isinstance(body, str) else body
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        for key, value in (headers or {}).items():
            self.send_header(key, value)
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        p = self.path.split("?")[0]
        if p == "/":
            try:
                self.send(200, (HERE / "index.html").read_bytes(), "text/html; charset=utf-8")
            except FileNotFoundError:
                self.send(500, "index.html is missing. Put it in the same folder as server.py: %s" % HERE, "text/plain")
        elif p == "/api/state":
            if not B.session_user(self.headers):
                return self.send(401, {"error": "worker sign-in required"})
            self.send(200, B.snapshot())
        elif p == "/api/emergency":
            self.send(200, B.public_emergency_snapshot())
        elif p == "/service-worker.js":
            try:
                body = (HERE / "service-worker.js").read_bytes()
                self.send(200, body, "application/javascript; charset=utf-8")
            except FileNotFoundError:
                self.send(404, "service worker not installed", "text/plain")
        elif p == "/manifest.webmanifest":
            try:
                body = (HERE / "manifest.webmanifest").read_bytes()
                self.send(200, body, "application/manifest+json")
            except FileNotFoundError:
                self.send(404, "manifest not installed", "text/plain")
        elif p == "/vendor/three.min.js":
            self.send(200, (HERE / "vendor" / "three.min.js").read_bytes(), "application/javascript")
        elif p == "/liferoute-icon.svg":
            try:
                body = (HERE / "liferoute-icon.svg").read_bytes()
                self.send(200, body, "image/svg+xml; charset=utf-8")
            except FileNotFoundError:
                self.send(404, "icon not installed", "text/plain")
        elif p == "/api/latency":                  # loop response latency per device (us), 5 samples each
            q = parse_qs(urlparse(self.path).query)
            try:
                n = int(q["node"][0])
            except (KeyError, IndexError, ValueError):
                return self.send(400, {"error": "node required"})
            if not 1 <= n <= B.nodes:
                return self.send(400, {"error": "node out of range"})
            rng, pts = random.Random(n), {}
            for lp in range(1, LOOPS + 1):
                for k, lim in (("D", DETECTORS_PER_LOOP), ("M", MODULES_PER_LOOP)):
                    for num in range(1, lim + 1):
                        pts[make_addr(n, lp, k, num)] = [latency_us(n, lp, k, num, rng) for _ in range(5)]
            self.send(200, {"node": n, "unit": "us", "loops": LOOPS, "points": pts})
        elif p == "/api/zone":                     # all sensors + modules of one zone
            q = parse_qs(urlparse(self.path).query)
            try:
                n, z = int(q["node"][0]), int(q["zone"][0])
            except (KeyError, IndexError, ValueError):
                return self.send(400, {"error": "node and zone required"})
            if not (1 <= n <= B.nodes and 1 <= z <= ZONES_PER_NODE):
                return self.send(400, {"error": "node or zone out of range"})
            self.send(200, {"node": n, "zone": z, "loop": (z - 1) // ZONES_PER_LOOP + 1, "points": zone_points(n, z)})
        elif p == "/api/export.csv":
            if not B.session_user(self.headers):
                return self.send(401, {"error": "worker sign-in required"})
            out = io.StringIO()
            w = csv.writer(out)
            w.writerow(["time", "type", "node", "addr", "state", "device", "text", "action", "panel_ts", "peak", "duration_s"])
            with B.lock:
                rows = B.db.execute("select body from log order by id").fetchall()
            for (body,) in rows:
                e = json.loads(body)
                w.writerow([datetime.fromtimestamp(e["ts"]).isoformat(" ", "seconds"), e.get("type"),
                            e.get("node"), e.get("addr"), e.get("state"), e.get("device"), e.get("text"),
                            e.get("action"), e.get("panel_ts"), e.get("peak"), e.get("duration_s")])
            self.send(200, out.getvalue(), "text/csv")
        elif p == "/stream":
            if not B.session_user(self.headers):
                return self.send(401, {"error": "worker sign-in required"})
            q = queue.Queue(maxsize=20)
            B.clients.append(q)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            try:
                q.put(json.dumps(B.snapshot()))
                while True:
                    try:
                        self.wfile.write(("data: %s\n\n" % q.get(timeout=5)).encode())
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                if q in B.clients:
                    B.clients.remove(q)
        elif p == "/resident-stream":
            q = queue.Queue(maxsize=20)
            B.public_clients.append(q)
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-cache")
            self.send_header("X-Accel-Buffering", "no")
            self.end_headers()
            try:
                q.put(json.dumps(B.public_emergency_snapshot()))
                while True:
                    try:
                        self.wfile.write(("data: %s\n\n" % q.get(timeout=5)).encode())
                    except queue.Empty:
                        self.wfile.write(b": ping\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                if q in B.public_clients:
                    B.public_clients.remove(q)
        else:
            self.send(404, {"error": "not found"})

    def authed(self, req):
        """RESET needs the ID and password. Five wrong tries from one address lock it for 30 s."""
        ip, now = self.client_address[0], time.time()
        with B.lock:
            n, until = B.fails.get(ip, (0, 0))
            if until > now:
                return False, "Too many wrong attempts - wait %d s" % (until - now + 1)
        u, p = str(req.get("user", "")).encode(), str(req.get("pass", "")).encode()
        ok_u, ok_p = hmac.compare_digest(u, B.user.encode()), hmac.compare_digest(p, B.password.encode())
        ok = ok_u and ok_p
        with B.lock:
            if ok:
                B.fails.pop(ip, None)
            else:
                B.fails[ip] = (n + 1, now + 30 if n + 1 >= 5 else 0)
        return ok, "" if ok else "Wrong ID or password"

    def evac_post(self, req):
        """Rescue planner API. Ack comes from resident devices; preview needs a worker session;
        publish / revoke / block additionally need the worker ID + password (same check as RESET)."""
        p = self.path
        if p == "/api/evac/route/ack":
            ok = B.evac_ack(req.get("room"), req.get("version"))
            return self.send(200 if ok else 400, {"ok": ok})
        if not B.session_user(self.headers):
            return self.send(401, {"error": "worker sign-in required"})
        if p == "/api/evac/route/preview":
            status, payload = B.evac_preview(req.get("waypoints"), req.get("room"), bool(req.get("complete")),
                                             req.get("floors"))
            return self.send(status, payload)
        ok, err = self.authed(req)
        if not ok:
            return self.send(401, {"error": err})
        who, ip = str(req.get("user", ""))[:32], self.client_address[0]
        if p == "/api/evac/route/publish":
            status, payload = B.evac_publish(req.get("waypoints"), req.get("floors"), who, ip)
        elif p == "/api/evac/route/revoke":
            status, payload = B.evac_revoke(who, ip)
        else:
            status, payload = B.evac_block(req.get("node"), req.get("blocked"), who, ip)
        return self.send(status, payload)

    def do_POST(self):
        allowed = ("/api/login", "/api/item", "/api/cmd",
                   "/api/resident/login", "/api/emergency/access", "/api/emergency/location",
                   "/api/emergency/request", "/api/emergency/checkin", "/api/emergency/clear",
                   "/api/evac/route/preview", "/api/evac/route/publish", "/api/evac/route/revoke",
                   "/api/evac/block", "/api/evac/route/ack")
        if self.path not in allowed:
            return self.send(404, {"error": "not found"})
        try:
            req = json.loads(self.rfile.read(int(self.headers.get("Content-Length", 0))))
            assert isinstance(req, dict)
        except (ValueError, AssertionError):
            return self.send(400, {"error": "bad json"})

        if self.path.startswith("/api/evac/"):
            return self.evac_post(req)

        if self.path in ("/api/resident/login", "/api/emergency/access"):
            status, payload = B.resident_access(req.get("room"), req.get("password"), self.client_address[0])
            return self.send(status, payload)

        if self.path == "/api/emergency/location":
            if not B.emergency_location(req.get("room"), req.get("node"), "unaccounted",
                                        req.get("source", "self-reported")):
                return self.send(400, {"error": "Invalid room or map zone"})
            return self.send(200, {"ok": True})

        if self.path == "/api/emergency/request":
            if not B.resident_help(req.get("room"), req.get("node")):
                return self.send(400, {"error": "Invalid room or map zone"})
            return self.send(200, {"ok": True, "notified": B.telegram_ready})

        if self.path == "/api/emergency/checkin":
            if not B.resident_checkin(req.get("room"), req.get("status")):
                return self.send(400, {"error": "Invalid room or check-in status"})
            return self.send(200, {"ok": True, "notified": B.telegram_ready})

        if self.path == "/api/emergency/clear":
            ok, err = self.authed(req)
            if not ok:
                return self.send(401, {"error": err})
            with B.lock:
                if any(v.get("state") == "ALARM" for v in B.active.values()):
                    return self.send(409, {"error": "Panel still reports an active ALARM. Do not clear the incident model."})
                B.emergency.clear_incident()
                B.manual_acks = {}
                B._evac_save()
                B.notified_incident = False
                B.resident_reports.clear()
                B.help_requests.clear()
                B.notify_telegram("INCIDENT CLEARED · ROOM STATUS RESET")
                B.push()
            return self.send(200, {"ok": True})

        act = str(req.get("action", "")).upper()
        if self.path in ("/api/item", "/api/cmd", "/api/emergency/clear") and not B.session_user(self.headers):
            return self.send(401, {"error": "authorised worker sign-in required"})
        if self.path == "/api/login" or act == "RESET":      # RESET (restore) needs ID + password
            ok, err = self.authed(req)
            if not ok:
                return self.send(401, {"error": err})
            if self.path == "/api/login":
                token = B.create_session(req.get("user", ""))
                secure = "; Secure" if self.headers.get("X-Forwarded-Proto", "").lower() == "https" else ""
                cookie = "liferoute_worker=%s; Path=/; HttpOnly; SameSite=Strict; Max-Age=28800%s" % (token, secure)
                return self.send(200, {"ok": True}, headers={"Set-Cookie": cookie})
        who = str(req.get("user", ""))[:32] if act == "RESET" else ""
        by = self.client_address[0]
        if self.path == "/api/item":
            key = req.get("key")
            if act not in ACTIONS or not isinstance(key, str):
                return self.send(400, {"error": "bad action or key"})
            r = B.item(act, key)
            if not r:
                return self.send(404, {"error": "point is no longer active"})
            node, done = r
            B.handle({"type": "audit", "action": act, "node": node, "by": by, "user": who, "item": key})
            if done:
                B.cmdq.put((act, node))
            return self.send(200, {"ok": True, "sent": done})
        node = req.get("node")
        targets = list(range(1, B.nodes + 1)) if node == "all" else [node]
        if act not in ACTIONS or not all(isinstance(n, int) and 1 <= n <= B.nodes for n in targets):
            return self.send(400, {"error": "bad action or node"})
        for n in targets:
            B.cmdq.put((act, n))
            B.handle({"type": "audit", "action": act, "node": n, "by": by, "user": who})
        self.send(200, {"ok": True, "sent": [[act, n] for n in targets]})


def ticker():
    while True:
        time.sleep(5)
        B.sample()
        B.emergency.update()
        B.refresh_gateway_telemetry()
        B.push()


def main():
    global B
    ap = argparse.ArgumentParser(description="LifeRoute server")
    ap.add_argument("--http", type=int, default=8080)
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--gw-port", type=int, default=9000, help="TCP port the ESP32 connects to")
    ap.add_argument("--gateway-token", default=os.environ.get("FIRE_GATEWAY_TOKEN", ""),
                    help="shared secret the ESP32 / relay must send (or set FIRE_GATEWAY_TOKEN)")
    ap.add_argument("--direct", action="store_true", help="no hardware: simulator straight into the server")
    ap.add_argument("--nodes", type=int, default=3, help="max 4; Aurelia layout uses three virtual panels")
    ap.add_argument("--inventory", default="aurelia_points.json",
                    help="optional exact point inventory for direct simulation (default: aurelia_points.json)")
    ap.add_argument("--min-gap", type=float, default=15.0)
    ap.add_argument("--max-gap", type=float, default=30.0)
    ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--noise", type=float, default=0.0)
    ap.add_argument("--glitch-weight", type=float, default=2.0, help="how often sensor spikes happen (0 = never)")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--user", default="admin", help="Worker ID required for the command dashboard")
    ap.add_argument("--password", default="fire1234", help="Worker password required for the command dashboard")
    ap.add_argument("--db", default="bridge.db")
    ap.add_argument("--residents", default="resident_rooms.json",
                    help="optional room-only registry JSON (room -> node + salted PBKDF2 hash)")
    ap.add_argument("--fresh", action="store_true", help="delete saved state/log at start (clears stuck points)")
    a = ap.parse_args()
    if not a.direct and len(a.gateway_token) < 16:
        ap.error("live mode needs --gateway-token / FIRE_GATEWAY_TOKEN of at least 16 characters")
    if not (HERE / "index.html").exists():
        print("WARNING: index.html not found in %s - the dashboard page will fail" % HERE, flush=True)
    if a.fresh:
        Path(a.db).unlink(missing_ok=True)
    if a.password == "fire1234":
        print("NOTE: default RESET password in use - start with --user NAME --password SECRET", flush=True)
    B = Bridge(a.db, a.user, a.password, a.nodes, "simulator" if a.direct else "live gateway", a.residents, a.gateway_token)
    inventory = a.inventory if a.inventory and (HERE / a.inventory).exists() else None
    sim = PanelSim(a.seed, a.noise, a.min_gap, a.max_gap, a.speed, a.nodes,
                   glitch_weight=a.glitch_weight, inventory=inventory) if a.direct else None
    target = direct_worker if a.direct else tcp_worker
    threading.Thread(target=supervised, args=(target, B, a, sim), daemon=True).start()
    threading.Thread(target=ticker, daemon=True).start()
    print("LifeRoute on http://localhost:%d  (mode: %s)" % (a.http, B.mode), flush=True)
    ThreadingHTTPServer((a.host, a.http), Handler).serve_forever()


if __name__ == "__main__":
    main()