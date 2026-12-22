"""Simulated addressable fire panel network (simple version).

  * States: ALARM (latched until RESET), TROUBLE (self-restoring), SUPERVISORY (self-restoring).
  * A new event happens every 15-30 s (random).
  * Every ~2 s each panel prints a POLL line = "all points were polled and still answer".
  * Operator actions (ACK, SILENCE, RESET) happen ONLY when commanded from the dashboard or the
    ESP32 physical buttons. command(node=0) means ALL panels.
  * Alarm verification is done BY THE PANEL: when a detector crosses its level the panel first shares the
    spike value as a READING line, then the 2nd and 3rd readings (one per poll). Only if all three are still
    over the level does it send ALARM (latched until RESET). Pull stations alarm at once.
  * GLITCH scenario: a heat detector reads ~80 C once and is back to ~25 C on the next readings. The panel
    never sends an ALARM, only the READING lines; the gateway turns that into a sensor-fault ticket. A couple of "flaky" detectors do this again and again, so the
    gateway's ticket / nuisance-trouble logic can be tested.
  * dead_poll: set of nodes whose status check (POLL) is not printed any more (panel fault).
    The ESP32 notices (no POLL for 10 s) and the website shows that panel as offline.
"""
import argparse
import json
from pathlib import Path
import heapq
import random
import socket
import time
from collections import defaultdict, namedtuple
from datetime import datetime

from protocol import (DETECTORS_PER_LOOP, LOOPS, MODULES_PER_LOOP, POINT_EVENTS, POINTS_PER_NODE,
                      dev_of, format_line, make_addr, zone_of)

POLL_S = 2.0            # a loop is polled in under 2 s, so a change shows up 0-2 s later
ALARM_OBSC = 2.5        # %/ft, illustrative

Point = namedtuple("Point", "node loop kind num addr zone dev")


class PanelSim:
    """Call tick(now) regularly; it returns the bytes the panel network would print."""

    def __init__(self, seed=1, noise=0.0, every_min=15.0, every_max=30.0, speed=1.0,
                 nodes=1, keepalive=0.0, poll=POLL_S, glitch_weight=2.0, inventory=None):
        self.rng = random.Random(seed)
        self.noise, self.nodes = noise, nodes
        # Optional Aurelia building inventory. The normal simulator is unchanged unless
        # an inventory is supplied. In Aurelia mode, only the exact configured building inventory exists.
        self.inventory = None
        self.by_addr = {}
        if inventory is not None:
            inventory_path = Path(inventory)
            raw = json.loads(inventory_path.read_text(encoding="utf-8"))
            points = []
            for item in raw:
                point = Point(
                    int(item["node"]), int(item["loop"]), str(item["kind"]),
                    int(item["num"]), str(item["addr"]), int(item["zone"]), str(item["dev"])
                )
                expected = make_addr(point.node, point.loop, point.kind, point.num)
                if point.addr != expected:
                    raise ValueError("Inventory address does not match its node/loop/type/number: " + point.addr)
                if point.kind not in ("D", "M"):
                    raise ValueError("Invalid point kind in inventory: " + point.kind)
                if not (1 <= point.node <= nodes and 1 <= point.loop <= LOOPS and
                        1 <= point.num <= (DETECTORS_PER_LOOP if point.kind == "D" else MODULES_PER_LOOP)):
                    raise ValueError("Inventory point is outside protocol.py limits: " + point.addr)
                points.append(point)
            if not points or len(points) > nodes * POINTS_PER_NODE or len({p.addr for p in points}) != len(points):
                raise ValueError("Inventory must contain unique point addresses within panel capacity")
            panel_nodes = {p.node for p in points}
            if panel_nodes != set(range(1, nodes + 1)):
                raise ValueError("Aurelia inventory must include every configured virtual panel")
            self.inventory = points
            self.by_addr = {p.addr: p for p in points}
            self.nodes = nodes
        self.k = 1.0 / speed                           # time compression for demos/tests
        self.gap = (every_min * self.k, every_max * self.k)
        self.keepalive = keepalive * self.k
        self.poll = poll * self.k
        self.glitch_weight = glitch_weight
        self.q, self.n = [], 0
        self.t0 = self.next_scn = self.next_ka = self.next_poll = None
        self.busy = set()                              # points/troubles currently in a scenario
        self.latched = defaultdict(dict)               # node -> {addr: Point} awaiting RESET
        self.fire_latched = False                       # only one physical fire origin until RESET
        self.fire_points = set()                         # detector addresses that hold the fire latch
        self.truth = {}                                # point addr -> state as last printed
        self.history = []
        self.dead_poll = set()                         # nodes whose POLL line has stopped
        self._out = bytearray()
        self.flaky = self._make_flaky(2)               # detectors that glitch again and again

    # ---- plumbing -------------------------------------------------------------
    def _d(self, a, b):
        return self.rng.uniform(a, b) * self.k

    def _at(self, t, fn, *args):
        self.n += 1
        heapq.heappush(self.q, (t, self.n, fn, args))

    def _noisy(self, data):
        if not (self.noise and self.rng.random() < self.noise):
            return data
        kind = self.rng.choice(["flip", "drop_char", "drop_line", "junk", "truncate"])
        b = bytearray(data)
        body = len(b) - 2                              # keep the CR LF intact
        if kind == "drop_line":
            return b""
        if kind == "flip":
            b[self.rng.randrange(body)] = self.rng.randrange(256)
        elif kind == "drop_char":
            del b[self.rng.randrange(body)]
        elif kind == "truncate":
            b = b[:self.rng.randrange(5, body)] + b"\r\n"
        else:
            b = bytearray(self.rng.randrange(256) for _ in range(self.rng.randint(1, 6))) + b
        return bytes(b)

    def _emit(self, t, event, addr, zone, dev, text=""):
        line = format_line(datetime.fromtimestamp(t), event, addr, zone, dev, text)
        self.history.append((event, addr, text))
        if event in POINT_EVENTS and dev != "PANEL":
            self.truth[addr] = POINT_EVENTS[event]
        self._out += self._noisy(line.encode("ascii"))

    def _ep(self, t, event, p, text=""):
        self._emit(t, event, p.addr, "Z%03d" % p.zone, p.dev, text)

    def _panel(self, t, event, node, text):
        self._emit(t, event, "N%02d" % node, "---", "PANEL", text)

    def _pick(self, kind=None, devs=None):
        if self.inventory is not None:
            pool = [p for p in self.inventory
                    if p.addr not in self.busy
                    and (kind is None or p.kind == kind)
                    and (devs is None or p.dev in devs)]
            return self.rng.choice(pool) if pool else None
        for _ in range(60):
            node, loop = self.rng.randint(1, self.nodes), self.rng.randint(1, LOOPS)
            k = kind or self.rng.choice("DM")
            num = self.rng.randint(1, DETECTORS_PER_LOOP if k == "D" else MODULES_PER_LOOP)
            dev = dev_of(k, loop, num)
            addr = make_addr(node, loop, k, num)
            if addr in self.busy or (devs and dev not in devs):
                continue
            return Point(node, loop, k, num, addr, zone_of(loop, num), dev)
        return None

    def _step(self):
        return self.poll or POLL_S * self.k

    def _reading(self, t, p, text):
        self._ep(t, "READING", p, text)

    def _alarm_text(self, dev):
        if dev == "HEAT":
            return "TEMP %dC" % self.rng.randint(57, 66)
        return "OBSC %.1f%%/ft" % self.rng.uniform(ALARM_OBSC, 4.0)

    def _make_flaky(self, count):
        pts = []
        for _ in range(500):
            p = self._pick("D", ("HEAT",))
            if p and all(p.addr != q.addr for q in pts):
                pts.append(p)
            if len(pts) == count:
                break
        return pts

    # ---- scenario: fire (detector) / pull station ---------------------------------
    def _fire(self, t):
        # One detector is the ignition source. The building graph (server-side)
        # propagates the fire through connected rooms; the simulator must not
        # manufacture a second random detector alarm as a fake spread event.
        if self.fire_latched:
            return
        p = self._pick("D", ("SMOKE-PHOTO", "HEAT", "MULTI-CO"))
        if not p:
            return
        self.fire_latched = True
        self.busy.add(p.addr)
        self._at(t + self.rng.uniform(0, POLL_S) * self.k, self._alarm, p, self._alarm_text(p.dev))

    def _alarm(self, t, p, text):
        if p.kind == "D":                              # verification: spike, 2nd and 3rd reading, then ALARM
            step = self._step()
            self._reading(t, p, text)
            self._at(t + step, self._reading, p, self._alarm_text(p.dev))
            self._at(t + 2 * step, self._reading, p, self._alarm_text(p.dev))
            self._at(t + 2 * step, self._latch, p, text)
        else:
            self._latch(t, p, text)

    def _latch(self, t, p, text):
        self._ep(t, "ALARM", p, text)
        self.latched[p.node][p.addr] = p               # stays latched until RESET command
        if p.kind == "D":
            self.fire_points.add(p.addr)
            # Subsequent values represent the same detector's continued reading,
            # not new room-to-room propagation alarms.
            for i in (1, 2):
                self._at(t + i * self._step(), self._reading, p, self._alarm_text(p.dev))

    def _pull(self, t):
        p = self._pick("M", ("PULL-STATION",))
        if not p:
            return
        self.busy.add(p.addr)
        self._at(t + self.rng.uniform(0, POLL_S) * self.k, self._alarm, p, "MANUAL STATION")

    # ---- scenario: glitch = sudden ~80 C for a few seconds, clears by itself -----------
    def _glitch(self, t):
        pool = [p for p in self.flaky if p.addr not in self.busy]
        if pool and self.rng.random() < 0.8:
            p = self.rng.choice(pool)
        else:
            p = self._pick("D", ("HEAT",))
        if not p or p.addr in self.busy:
            return
        self.busy.add(p.addr)
        t += self.rng.uniform(0, POLL_S) * self.k
        self._reading(t, p, "TEMP %dC" % self.rng.randint(78, 85))       # the spike, shared as a reading only
        for i in (1, 2):                                                  # a one-off: normal again, so no ALARM
            self._at(t + i * self._step(), self._reading, p, "TEMP %dC" % self.rng.randint(22, 28))
        self._at(t + 2 * self._step(), self._free, p)

    def _free(self, t, p):
        self.busy.discard(p.addr)

    # ---- operator actions: only on command (dashboard / ESP32 buttons) ---------------
    def _reset(self, t, node):
        self._panel(t, "RESET", node, "SYSTEM RESET")
        pts = sorted(self.latched[node].values())
        self.latched[node] = {}
        for p in pts:
            self.fire_points.discard(p.addr)
        if not self.fire_points:
            self.fire_latched = False
        for i, p in enumerate(pts):
            self._at(t + 0.3 * (i + 1) * self.k, self._restore, p)

    def _restore(self, t, p, text=""):
        self._ep(t, "RESTORE", p, text)
        self.busy.discard(p.addr)

    # ---- scenario: trouble (self-restoring) ----------------------------------------
    def _trouble(self, t):
        t += self.rng.uniform(0, POLL_S) * self.k
        if self.rng.random() < 0.15:                   # panel-level trouble
            node = self.rng.randint(1, self.nodes)
            text = self.rng.choice(["AC POWER FAIL", "GROUND FAULT", "BATTERY LOW"])
            key = "N%02d|%s" % (node, text)
            if key in self.busy:
                return
            self.busy.add(key)
            self._panel(t, "TROUBLE", node, text)
            self._at(t + self._d(15, 60), self._panel_restore, node, text, key)
            return
        p = self._pick()
        if not p:
            return
        self.busy.add(p.addr)
        texts = ["DEVICE MISSING", "DIRTY DETECTOR"] if p.kind == "D" else ["OPEN CIRCUIT", "DEVICE MISSING"]
        self._ep(t, "TROUBLE", p, self.rng.choice(texts))
        self._at(t + self._d(10, 40), self._restore, p)

    def _panel_restore(self, t, node, text, key):
        self._panel(t, "RESTORE", node, text)
        self.busy.discard(key)

    # ---- scenario: supervisory ------------------------------------------------------
    def _supervisory(self, t):
        p = self._pick("M", ("VALVE-TAMPER",))
        if not p:
            return
        self.busy.add(p.addr)
        t += self.rng.uniform(0, POLL_S) * self.k
        self._ep(t, "SUPERVISORY", p, "VALVE CLOSED")
        self._at(t + self._d(8, 25), self._restore, p)

    def _new_scenario(self, t):
        # The fire seed is deliberately uncommon and cannot recur until a RESET.
        # Once seeded, physical spread is shown by FireSafetyModel, not by random
        # extra panel alarms. Pull stations remain independent call points.
        fire_weight = 0 if self.fire_latched else 1
        kind = self.rng.choices(["fire", "pull", "trouble", "supervisory", "glitch"],
                                weights=[fire_weight, 0.5, 4, 2, self.glitch_weight])[0]
        getattr(self, "_" + kind)(t)

    # ---- API --------------------------------------------------------------------------
    def _start(self, now):
        if self.t0 is None:
            self.t0 = self.next_scn = self.next_ka = self.next_poll = now

    def command(self, now, action, node):
        """Operator command from the gateway (dashboard or ESP32 buttons).
        node 0 = ALL panels."""
        self._start(now)
        targets = range(1, self.nodes + 1) if node == 0 else [node]
        for n in targets:
            if not 1 <= n <= self.nodes:
                continue
            if action == "ACK":
                self._panel(now, "ACK", n, "OPERATOR ACKNOWLEDGE")
            elif action == "SILENCE":
                self._panel(now, "SILENCE", n, "SIGNAL SILENCE")
            elif action == "RESET":
                self._reset(now, n)

    def tick(self, now):
        self._start(now)
        while now >= self.next_scn:
            self._new_scenario(self.next_scn)
            self.next_scn += self.rng.uniform(*self.gap)
        while self.poll and now >= self.next_poll:      # "all points still answer"
            for n in range(1, self.nodes + 1):
                if n not in self.dead_poll:             # a dead panel prints no status check
                    self._panel(self.next_poll, "POLL", n, "ALL POINTS OK")
            self.next_poll += self.poll
        while self.keepalive and now >= self.next_ka:
            self._panel(self.next_ka, "TIMESYNC", 1, "CLOCK OK")
            self.next_ka += self.keepalive
        while self.q and self.q[0][0] <= now:
            t, _, fn, args = heapq.heappop(self.q)
            fn(t, *args)
        out, self._out = bytes(self._out), bytearray()
        return out


def run(write, sim):
    while True:
        data = sim.tick(time.time())
        i = 0
        while i < len(data):                           # serial arrives in small chunks
            step = sim.rng.randint(1, 20)
            write(data[i:i + step])
            i += step
        time.sleep(0.05)


def main():
    ap = argparse.ArgumentParser(description="Simulated fire panel network (ASCII event lines)")
    ap.add_argument("--tcp", type=int, help="listen on this TCP port (telnet-style)")
    ap.add_argument("--serial", help="serial port, e.g. /dev/ttyUSB0 or COM5")
    ap.add_argument("--baud", type=int, default=9600)
    ap.add_argument("--noise", type=float, default=0.0, help="per-line corruption probability")
    ap.add_argument("--min-gap", type=float, default=15.0, help="min seconds between new events")
    ap.add_argument("--max-gap", type=float, default=30.0, help="max seconds between new events")
    ap.add_argument("--speed", type=float, default=1.0, help="time compression, e.g. 10 = 10x faster")
    ap.add_argument("--nodes", type=int, default=1)
    ap.add_argument("--inventory", help="optional JSON inventory of addressed points (e.g. aurelia_points.json)")
    ap.add_argument("--poll", type=float, default=POLL_S, help="seconds between POLL lines")
    ap.add_argument("--glitch-weight", type=float, default=2.0, help="how often sensor spikes happen (0 = never)")
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args()
    sim = PanelSim(a.seed, a.noise, a.min_gap, a.max_gap, a.speed, a.nodes, poll=a.poll,
                   glitch_weight=a.glitch_weight, inventory=a.inventory)
    if a.tcp:
        srv = socket.socket()
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("127.0.0.1", a.tcp))
        srv.listen(1)
        print("panel listening on 127.0.0.1:%d" % a.tcp, flush=True)
        while True:
            conn, _ = srv.accept()
            print("gateway connected", flush=True)
            try:
                run(conn.sendall, sim)
            except (BrokenPipeError, ConnectionResetError):
                print("gateway disconnected", flush=True)
    elif a.serial:
        import serial
        ser = serial.Serial(a.serial, a.baud)
        run(ser.write, sim)
    else:
        ap.error("give --tcp PORT or --serial PORT")


if __name__ == "__main__":
    main()
