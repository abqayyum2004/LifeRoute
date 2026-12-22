"""Prototype fire-spread and evacuation-routing model for Aurelia Residency.

This is a schematic graph model, not CFD and not a certified life-safety system.
The flat-to-lobby links are assumptions pending a verified as-built fire plan.

Granularity: one node per FLAT (25 in total), placed at the flat's main entrance door. Individual
rooms inside a flat are deliberately not modelled; every route starts at the flat's main door.
"""
from __future__ import annotations

from dataclasses import dataclass
import heapq
import math
import random
import re
import time
from typing import Dict, Iterable, List, Optional, Tuple


@dataclass(frozen=True)
class Node:
    id: str
    label: str
    floor: int
    kind: str
    x: float
    z: float
    fuel: float = 0.7
    is_exit: bool = False


@dataclass(frozen=True)
class Edge:
    target: str
    distance: float
    vertical: bool = False


# 25 flats: Level 1 has four (A-D), Levels 2-8 have three (A-C). A flat is ONE graph node, placed at its
# main entrance door (x, z in plan metres, same frame as the 3D model). A/B doors open onto Lift Lobby 1,
# C/D doors onto Lift Lobby 2.
FLAT_DOORS = {
    "A": (10.0, 7.2, "lobby1"),
    "B": (12.1, 7.2, "lobby1"),
    "C": (11.0, 12.8, "lobby2"),   # Level 1 C door is at x=10.0, see _flat_door()
    "D": (12.1, 12.8, "lobby2"),
}
FLATS_PER_FLOOR = {1: "ABCD", **{f: "ABC" for f in range(2, 9)}}
DOOR_TO_LOBBY = 2.0     # schematic distance from a flat's main door to the lobby it opens onto
_FLAT_ID_RE = re.compile(r"^L(\d+):([ABCD])_(?!flat$)\w+$")


def flat_number(floor: int, letter: str) -> int:
    return floor * 100 + "ABCD".index(letter) + 1


def _flat_door(floor: int, letter: str) -> Tuple[float, float, str]:
    x, z, lobby = FLAT_DOORS[letter]
    if letter == "C" and floor == 1:
        x = 10.0
    return x, z, lobby


# Rescue-team routing -------------------------------------------------------------
MAX_WAYPOINTS = 12
MANUAL_STOP_KINDS = ("corridor", "stair", "exit")   # valid mid-route taps, and the only nodes a commander may close
SMOKE_WARN = 0.35                                    # same threshold the snapshot uses for state == "smoke"
HAZARD_PENALTY = 500.0                               # stitching avoids hazards when it can, but never fails because of one
SMOKE_BLOCK = 0.70                                   # at/over this, routing will not pass through a node
SENSOR_SMOKE_TTL = 60.0                              # an unrefreshed reading stops counting (spikes must not latch)
FIRE_DETECTORS = {"SMOKE-PHOTO", "HEAT", "MULTI-CO"}  # only these may start the fire model
LEVEL_NAMES = ("green", "amber", "red")


def _mid(a: float, b: float) -> float:
    return (a + b) / 2.0


class FireSafetyModel:
    """Graph, evolving fire/smoke estimate, and safe-exit route engine."""

    def __init__(self, seed: int = 27, spread_scale: float = 1.0):
        self.seed = seed
        self.spread_scale = max(0.1, float(spread_scale))
        self.nodes: Dict[str, Node] = {}
        self.edges: Dict[str, List[Edge]] = {}
        self.sensor_nodes: Dict[str, str] = {}
        self.alarm_sensors: Dict[str, dict] = {}
        self.alarm_nodes: set[str] = set()
        self.flames: Dict[str, float] = {}       # node -> ignition timestamp (reached so far)
        self.ignitions: Dict[str, float] = {}    # detector-confirmed origins -> timestamp
        self.arrivals: Dict[str, Tuple[float, Optional[str]]] = {}  # projected node -> (time, via)
        self.manual_calls: set[str] = set()      # pull stations: an alarm, not a fire location
        self.sensor_smoke: Dict[str, Tuple[str, float, float]] = {}  # addr -> (node, %/ft, ts)
        self.smoke: Dict[str, float] = {}        # normalized 0..1 hazard estimate
        self.last_update = time.time()
        self.route_cache: Dict[str, dict] = {}
        self.incident_started: Optional[float] = None
        # Rescue team overrides: closed nodes and one published evacuation route.
        self.manual_blocked: set[str] = set()
        self.manual_route: Optional[dict] = None
        self.manual_version = 0
        self._build_graph()

    def _add_node(self, node: Node) -> None:
        self.nodes[node.id] = node
        self.edges.setdefault(node.id, [])

    def _link(self, a: str, b: str, distance: float, vertical: bool = False) -> None:
        if a not in self.nodes or b not in self.nodes:
            return
        d = max(0.5, float(distance))
        self.edges[a].append(Edge(b, d, vertical))
        self.edges[b].append(Edge(a, d, vertical))

    def _build_graph(self) -> None:
        # Ground floor; only the three explicitly modelled ground-level nodes count as exits.
        ground = [
            Node("L0:parkW", "Parking West", 0, "zone", 4.5, 9.8, 0.35),
            Node("L0:parkE", "Parking East", 0, "zone", 17.5, 9.8, 0.35),
            Node("L0:guard", "Guard Room", 0, "zone", 11.0, 1.6, 0.65),
            Node("L0:lobby1", "Entry Lobby", 0, "corridor", 11.0, 4.8, 0.25),
            Node("L0:stair", "Staircase", 0, "stair", 11.0, 8.0, 0.15),
            Node("L0:lobby2", "Lift Lobby 2", 0, "corridor", 11.0, 13.7, 0.25),
            Node("L0:care", "Caretaker Room", 0, "zone", 11.0, 17.8, 0.6),
            Node("L0:exitW", "West Exit", 0, "exit", 0.0, 9.8, 0.0, True),
            Node("L0:exitE", "East Exit", 0, "exit", 22.0, 9.8, 0.0, True),
            Node("L0:exitMain", "Main Entrance Exit", 0, "exit", 11.0, 0.0, 0.0, True),
        ]
        for n in ground:
            self._add_node(n)
        self._link("L0:parkW", "L0:exitW", 4.5)
        self._link("L0:parkE", "L0:exitE", 4.5)
        self._link("L0:parkW", "L0:lobby1", 12.0)
        self._link("L0:parkE", "L0:lobby2", 12.0)
        self._link("L0:guard", "L0:lobby1", 3.0)
        self._link("L0:lobby1", "L0:stair", 3.0)
        self._link("L0:stair", "L0:lobby2", 5.2)
        self._link("L0:lobby2", "L0:care", 4.0)
        self._link("L0:lobby1", "L0:exitMain", 4.8)
        self._link("L0:lobby2", "L0:exitMain", 14.0)

        # Eight residential levels (25 flats). Stair and lobby nodes are added before the flats link to them.
        for floor in range(1, 9):
            self._add_node(Node(f"L{floor}:lobby1", f"Level {floor} · Lift Lobby 1",
                                floor, "corridor", 11.0, 3.25, 0.2))
            self._add_node(Node(f"L{floor}:stair", f"Level {floor} · Protected Staircase",
                                floor, "stair", 11.0, 8.0, 0.12))
            self._add_node(Node(f"L{floor}:lobby2", f"Level {floor} · Lift Lobby 2",
                                floor, "corridor", 11.0, 15.55, 0.2))
            # One node per flat, at its main door. No individual rooms, no apartment corridors.
            for letter in FLATS_PER_FLOOR[floor]:
                dx, dz, lobby = _flat_door(floor, letter)
                num = flat_number(floor, letter)
                flat_id = f"L{floor}:{letter}_flat"
                self._add_node(Node(flat_id, f"Level {floor} · Flat {num}", floor, "room", dx, dz, 0.95))
                self._link(flat_id, f"L{floor}:{lobby}", DOOR_TO_LOBBY)

            self._link(f"L{floor}:lobby1", f"L{floor}:stair", 4.8)
            self._link(f"L{floor}:lobby2", f"L{floor}:stair", 7.6)

        # Detector-only spaces. Spread and smoke can leave them; routes never pass through them.
        # Which lobby each shaft / the electrical room opens onto is an assumption to verify on site.
        for floor in range(0, 10):
            for car, x, lobby in (("A", 9.5, "lobby1"), ("B", 12.5, "lobby2")):
                nid = f"L{floor}:lift{car}"
                self._add_node(Node(nid, f"Level {floor} · Lift {car}", floor, "lift", x, 9.8, 0.2))
        self._add_node(Node("L0:elec", "Electrical Room", 0, "zone", 15.0, 16.0, 0.7))
        self._link("L0:elec", "L0:lobby2", 4.0)

        # Roof nodes: it is not an exit; the route engine must still reach a ground exit.
        for rid, label, kind, x, z, fuel in (
            ("comm", "Community Space", "room", 4.5, 7.2, 0.75),
            ("stair", "Roof Stair Head", "stair", 11.0, 8.0, 0.12),
            ("mach", "Lift Machine Room", "room", 11.0, 10.5, 0.45),
            ("terrace", "Terrace", "zone", 17.0, 9.8, 0.15),
        ):
            self._add_node(Node(f"L9:{rid}", f"Roof · {label}", 9, kind, x, z, fuel))
        self._link("L9:comm", "L9:stair", 7.0)
        self._link("L9:mach", "L9:stair", 3.0)
        self._link("L9:terrace", "L9:stair", 7.0)

        for floor in range(0, 10):
            for car, lobby in (("A", "lobby1"), ("B", "lobby2")):
                self._link(f"L{floor}:lift{car}", f"L{floor}:{lobby}" if floor < 9 else "L9:stair", 2.5)

        # Stairwell continuity between ground, residential floors, and roof.
        for floor in range(0, 9):
            self._link(f"L{floor}:stair", f"L{floor + 1}:stair", 4.2, vertical=True)

    def canonical_node(self, node):
        """Fold any legacy room id (L3:A_bed1, L3:A_hall, ...) into its flat node (L3:A_flat)."""
        if not isinstance(node, str):
            return node
        m = _FLAT_ID_RE.match(node)
        if m:
            flat = f"L{m.group(1)}:{m.group(2)}_flat"
            if flat in self.nodes:
                return flat
        return node

    def flat_node(self, room) -> Optional[str]:
        """Flat number (e.g. '304') -> its graph node, or None if no such flat."""
        digits = re.sub(r"\D", "", str(room or ""))
        if len(digits) != 3:
            return None
        floor, idx = int(digits[0]), int(digits[1:])
        if floor in FLATS_PER_FLOOR and 1 <= idx <= len(FLATS_PER_FLOOR[floor]):
            return f"L{floor}:{FLATS_PER_FLOOR[floor][idx - 1]}_flat"
        return None

    def register_sensor_map(self, mapping: Iterable[dict]) -> int:
        """Register exact panel-address -> room graph mappings supplied by the 3D floor model."""
        count = 0
        for item in mapping:
            if not isinstance(item, dict):
                continue
            addr, node = item.get("addr"), self.canonical_node(item.get("node"))
            if isinstance(addr, str) and isinstance(node, str) and node in self.nodes and len(addr) <= 20:
                self.sensor_nodes[addr] = node
                count += 1
        # Replay any alarms that arrived before the map was registered.
        for addr, event in self.alarm_sensors.items():
            if addr in self.sensor_nodes:
                self._apply_alarm(self.sensor_nodes[addr], event)
        return count

    @staticmethod
    def is_fire_detector(event: dict) -> bool:
        device = str(event.get("device") or "")
        if device:
            return device in FIRE_DETECTORS
        return "D" in str(event.get("addr", ""))[4:]     # no device given: detector addresses only

    def _apply_alarm(self, node: str, event: dict) -> None:
        if self.is_fire_detector(event):
            self.alarm_nodes.add(node)
            self._seed_fire(node, event.get("ts"))
        else:
            self.manual_calls.add(node)
            if self.incident_started is None:
                self.incident_started = float(event.get("ts") or time.time())

    def set_alarm(self, event: dict) -> Optional[str]:
        addr = event.get("addr")
        if not isinstance(addr, str):
            return None
        self.alarm_sensors[addr] = dict(event)
        node = self.sensor_nodes.get(addr)
        if node:
            self._apply_alarm(node, event)
        return node

    def add_reading(self, event: dict) -> Optional[str]:
        addr = event.get("addr")
        value = event.get("value")
        if not isinstance(addr, str) or not isinstance(value, (int, float)):
            return None
        node = self.sensor_nodes.get(addr)
        if not node:
            return None
        device = str(event.get("device", ""))
        if device != "HEAT":
            # Preserve the measured %/ft value for route-cost weighting.
            self.sensor_smoke[addr] = (node, max(0.0, min(float(value), 10.0)),
                                       float(event.get("ts") or time.time()))
        return node

    def _seed_fire(self, node: str, ignition: Optional[float] = None) -> None:
        if node not in self.nodes or node in self.ignitions:
            return
        now = float(ignition or time.time())
        self.ignitions[node] = now
        self.flames[node] = min(now, self.flames.get(node, now))
        self.incident_started = min(now, self.incident_started or now)
        self._project()

    def _edge_delay(self, source: str, edge: Edge) -> float:
        src, dst = self.nodes[source], self.nodes[edge.target]
        # Heat rises more readily; downward spread is slower. Heuristic, not CFD.
        vertical = 1.25 if edge.vertical and dst.floor > src.floor else (0.72 if edge.vertical else 1.0)
        base = (8.0 + 1.8 * edge.distance) / (max(0.2, dst.fuel) * vertical)
        # Repeatable per link, so the published timeline is exactly what the model will do.
        jitter = random.Random(f"{self.seed}:{source}:{edge.target}").uniform(0.72, 1.28)
        return max(8.0, base * jitter / self.spread_scale)

    def _project(self) -> None:
        """Earliest fire arrival at every reachable node, from all detector origins."""
        arrivals = {n: (t, None) for n, t in self.ignitions.items()}
        todo = [(t, n) for n, t in self.ignitions.items()]
        heapq.heapify(todo)
        while todo:
            t, node = heapq.heappop(todo)
            if t != arrivals[node][0]:
                continue
            for edge in self.edges.get(node, []):
                dst = self.nodes[edge.target]
                if dst.is_exit or dst.fuel <= 0.05:
                    continue
                due = t + self._edge_delay(node, edge)
                if edge.target not in arrivals or due < arrivals[edge.target][0]:
                    arrivals[edge.target] = (due, node)
                    heapq.heappush(todo, (due, edge.target))
        self.arrivals = arrivals

    def update(self, now: Optional[float] = None) -> None:
        now = float(now if now is not None else time.time())
        for node, (due, _via) in self.arrivals.items():
            if due <= now:
                self.flames.setdefault(node, due)
        self.last_update = now
        self._rebuild_smoke()

    def _rebuild_smoke(self) -> None:
        smoke: Dict[str, float] = {}
        # Sensor readings are converted to a normalized route penalty but retained separately.
        for node, value, ts in self.sensor_smoke.values():
            if self.last_update - ts > SENSOR_SMOKE_TTL:
                continue
            smoke[node] = max(smoke.get(node, 0.0), min(SMOKE_BLOCK - 0.01, value / 5.0))  # unconfirmed: warns, never blocks
        # Predicted smoke diffuses through the graph from each flame. Distance is approximate.
        for source, ignition in self.flames.items():
            age = max(0.0, self.last_update - ignition)
            strength = min(1.0, 0.72 + age / 240.0)
            distances = {source: 0.0}
            todo = [(0.0, source)]
            while todo:
                dist, node = heapq.heappop(todo)
                if dist != distances.get(node):
                    continue
                if dist > 28.0:
                    continue
                smoke[node] = max(smoke.get(node, 0.0), strength * math.exp(-dist / 17.0))
                for edge in self.edges.get(node, []):
                    nd = dist + edge.distance * (0.8 if edge.vertical else 1.0)
                    if nd < distances.get(edge.target, float("inf")):
                        distances[edge.target] = nd
                        heapq.heappush(todo, (nd, edge.target))
        self.smoke = smoke

    def hazard_nodes(self) -> set[str]:
        """Detector alarms, modelled flames and heavy smoke. No route starts or passes through these."""
        return (set(self.alarm_nodes) | set(self.flames)
                | {n for n, v in self.smoke.items() if v >= SMOKE_BLOCK})

    def blocked_nodes(self) -> set[str]:
        """Nodes automatic routing must not enter: fire, alarm, or closed by the rescue commander."""
        return self.hazard_nodes() | self.manual_blocked

    def _edge_cost(self, source: str, edge: Edge, blocked: set[str]) -> float:
        target = edge.target
        base = edge.distance
        # Measured or estimated smoke increases traversal cost before a zone alarms.
        smoke_penalty = self.smoke.get(source, 0.0) * 0.8 + self.smoke.get(target, 0.0) * 2.6
        near_fire = 0.0
        if any(n in self.flames for n in (source, target)):
            near_fire = 1.5
        else:
            if any(e.target in self.flames for e in self.edges.get(source, [])):
                near_fire = 1.2
            if any(e.target in self.flames for e in self.edges.get(target, [])):
                near_fire = max(near_fire, 1.2)
        return base * (1.0 + smoke_penalty + near_fire)

    def _dijkstra(self, origin: str, leaving: bool = False) -> Optional[dict]:
        if origin not in self.nodes:
            return None
        blocked = self.blocked_nodes()
        # A person already in an alarm/fire zone must never be routed through it.
        # (A corridor the commander merely closed can still be left.)
        if origin in self.hazard_nodes() and not leaving:
            return {"available": False, "status": "blocked", "reason": "origin_blocked", "path": [], "cost": None, "exit": None}
        exits = {n.id for n in self.nodes.values() if n.is_exit and n.id not in blocked}
        if not exits:
            return {"available": False, "status": "blocked", "reason": "no_safe_exit", "path": [], "cost": None, "exit": None}
        dist = {origin: 0.0}
        prev: Dict[str, str] = {}
        pq = [(0.0, origin)]
        target = None
        while pq:
            cost, node = heapq.heappop(pq)
            if cost != dist.get(node):
                continue
            if node in exits:
                target = node
                break
            for edge in self.edges.get(node, []):
                nxt = edge.target
                if nxt in blocked or self.nodes[nxt].kind == "lift":
                    continue
                nc = cost + self._edge_cost(node, edge, blocked)
                if nc < dist.get(nxt, float("inf")):
                    dist[nxt] = nc
                    prev[nxt] = node
                    heapq.heappush(pq, (nc, nxt))
        if target is None:
            return {"available": False, "status": "blocked", "reason": "no_safe_exit", "path": [], "cost": None, "exit": None}
        path = [target]
        while path[-1] != origin:
            path.append(prev[path[-1]])
        path.reverse()
        return {"available": True, "status": self._path_status(path), "reason": None, "path": path, "cost": round(dist[target], 2), "exit": target}

    def has_alarm(self) -> bool:
        return bool(self.alarm_sensors or self.alarm_nodes or self.flames or self.manual_calls)

    def location_unknown(self) -> bool:
        """An alarm is in, but no detector has established where the fire is (pull station, unmapped point)."""
        return not self.ignitions and bool(
            self.manual_calls or any(a not in self.sensor_nodes for a in self.alarm_sensors))

    def _path_status(self, path: List[str]) -> str:
        """warning: modelled or measured hazard. unknown: cannot be judged. clear: per the model only."""
        if any(self.smoke.get(n, 0.0) >= SMOKE_WARN for n in path):
            return "warning"
        return "unknown" if self.location_unknown() else "clear"

    def refuges(self, origin: str) -> Dict[str, List[str]]:
        """Flats reachable without crossing a blocked node, best first (little smoke, then nearest)."""
        blocked = self.blocked_nodes()
        dist, prev, pq = {origin: 0.0}, {}, [(0.0, origin)]
        found = []
        while pq:
            cost, node = heapq.heappop(pq)
            if cost != dist[node]:
                continue
            if node.endswith("_flat") and node not in blocked:
                found.append((self.smoke.get(node, 0.0) >= SMOKE_WARN, cost, node))
            kind = self.nodes[node].kind
            if node != origin and (kind in ("room", "lift") or self.nodes[node].is_exit):
                continue
            for edge in self.edges.get(node, []):
                if edge.target in blocked or self.nodes[edge.target].kind == "lift":
                    continue
                nc = cost + self._edge_cost(node, edge, blocked)
                if nc < dist.get(edge.target, float("inf")):
                    dist[edge.target], prev[edge.target] = nc, node
                    heapq.heappush(pq, (nc, edge.target))
        return {n: self._unwind(prev, origin, n) for _smoky, _cost, n in sorted(found)}

    def route(self, origin: str, hysteresis: bool = True) -> dict:
        """Exit route; when there is none, also the ways back to a refuge flat."""
        result = self._exit_route(origin, hysteresis)
        if result.get("available") or origin not in self.nodes:
            return result
        result = dict(result, refuges=self.refuges(origin))
        if origin in self.hazard_nodes():
            out = self._dijkstra(origin, leaving=True)
            result["leave"] = out["path"] if out.get("available") else None
        return result

    def _exit_route(self, origin: str, hysteresis: bool = True) -> dict:
        manual = self.manual_route_for(origin)
        if manual:
            return manual
        candidate = self._dijkstra(origin)
        if not candidate:
            return {"available": False, "status": "blocked", "reason": "unknown_location", "path": [], "cost": None, "exit": None}
        if not candidate.get("available"):
            self.route_cache.pop(origin, None)
            return candidate
        old = self.route_cache.get(origin) if hysteresis else None
        if old and self._path_is_safe(old.get("path", [])):
            old_cost = self._path_cost(old["path"])
            # Keep old arrow unless the new route is at least 18% better.
            if old_cost is not None and old_cost <= candidate["cost"] * 1.18:
                stable = dict(old)
                stable["cost"] = round(old_cost, 2)
                stable["status"] = self._path_status(stable["path"])
                stable["held_by_hysteresis"] = True
                self.route_cache[origin] = stable
                return stable
        candidate["held_by_hysteresis"] = False
        self.route_cache[origin] = candidate
        return candidate

    def _path_is_safe(self, path: List[str]) -> bool:
        if not path or any(n in self.blocked_nodes() for n in path):
            return False
        for a, b in zip(path, path[1:]):
            if not any(e.target == b for e in self.edges.get(a, [])):
                return False
        return True

    def _path_cost(self, path: List[str]) -> Optional[float]:
        if not self._path_is_safe(path):
            return None
        total = 0.0
        for a, b in zip(path, path[1:]):
            edge = next((e for e in self.edges[a] if e.target == b), None)
            if edge is None:
                return None
            total += self._edge_cost(a, edge, self.blocked_nodes())
        return total

    def all_routes(self) -> Dict[str, dict]:
        return {node_id: self.route(node_id) for node_id in self.nodes}

    def _shortest_target(self, origin: str, targets: set[str]) -> Optional[dict]:
        blocked = self.blocked_nodes()
        if origin in self.hazard_nodes():
            return None
        dist = {origin: 0.0}
        prev: Dict[str, str] = {}
        pq = [(0.0, origin)]
        target = None
        while pq:
            cost, node = heapq.heappop(pq)
            if cost != dist.get(node):
                continue
            if node in targets:
                target = node
                break
            for edge in self.edges.get(node, []):
                nxt = edge.target
                if nxt in blocked or self.nodes[nxt].kind == "lift":
                    continue
                nc = cost + self._edge_cost(node, edge, blocked)
                if nc < dist.get(nxt, float("inf")):
                    dist[nxt] = nc
                    prev[nxt] = node
                    heapq.heappush(pq, (nc, nxt))
        if target is None:
            return None
        path = [target]
        while path[-1] != origin:
            path.append(prev[path[-1]])
        path.reverse()
        return {"path": path, "cost": round(dist[target], 2), "staging": target}

    def crew_access(self) -> List[dict]:
        """Routes from ground exits to safe staging nodes beside, but not inside, fire zones."""
        hazard = self.hazard_nodes()
        if not hazard:
            return []
        blocked = self.blocked_nodes()
        frontier = {edge.target for source in hazard for edge in self.edges.get(source, [])
                    if edge.target not in blocked and not self.nodes[edge.target].is_exit}
        exits = [n.id for n in self.nodes.values() if n.is_exit]
        results = []
        for entry in exits:
            route = self._shortest_target(entry, frontier)
            if not route:
                continue
            results.append({"entry": entry, "entry_label": self.nodes[entry].label,
                            "staging": route["staging"],
                            "staging_label": self.nodes[route["staging"]].label,
                            "path": route["path"],
                            "path_labels": [self.nodes[n].label for n in route["path"]],
                            "cost": route["cost"]})
        return sorted(results, key=lambda x: x["cost"])[:5]

    def _fires_by_id(self) -> List[dict]:
        now = self.last_update
        out = []
        for node_id, ignition in self.flames.items():
            node = self.nodes[node_id]
            out.append({"id": node_id, "label": node.label, "floor": node.floor,
                        "age_s": round(max(0.0, now - ignition), 1), "state": "fire"})
        return sorted(out, key=lambda x: (x["age_s"], x["floor"]))

    def timeline(self) -> dict:
        """Projected fire and smoke arrival, in seconds after the first detector origin."""
        out = {"fire_origin": None, "fire_origin_label": None, "fire_started_at": None, "server_now": time.time(),
               "fire_timeline": [], "smoke_timeline": [], "fire_timeline_duration_s": 0}
        if not self.ignitions:
            return out
        origin, t0 = min(self.ignitions.items(), key=lambda kv: kv[1])
        fire = sorted(self.arrivals.items(), key=lambda kv: (kv[1][0], kv[0]))
        smoke: Dict[str, float] = {}
        for source, (ignition, _via) in fire:
            todo, seen = [(0.0, source)], set()
            while todo:
                dist, node = heapq.heappop(todo)
                if node in seen or dist > 28.0:
                    continue
                seen.add(node)
                # Invert the smoke formula in _rebuild_smoke for the SMOKE_WARN level.
                need = SMOKE_WARN * math.exp(dist / 17.0)
                if need <= 1.0:
                    due = ignition + max(0.0, need - 0.72) * 240.0
                    smoke[node] = min(smoke.get(node, due), due)
                for e in self.edges.get(node, []):
                    heapq.heappush(todo, (dist + e.distance * (0.8 if e.vertical else 1.0), e.target))
        out.update(
            fire_origin=origin, fire_origin_label=self.nodes[origin].label, fire_started_at=t0,
            fire_timeline=[{"node_id": n, "time_s": round(t - t0, 1),
                            "via": self.nodes[via].label if via else None} for n, (t, via) in fire],
            smoke_timeline=[{"node_id": n, "time_s": round(t - t0, 1)}
                            for n, t in sorted(smoke.items(), key=lambda kv: kv[1])],
            fire_timeline_duration_s=round(fire[-1][1][0] - t0, 1))
        return out

    def snapshot(self, residents: Optional[dict] = None, help_requests: Optional[list] = None) -> dict:
        self.update()
        blocked = self.blocked_nodes()
        routes = self.all_routes()
        nodes = []
        for n in self.nodes.values():
            nodes.append({"id": n.id, "label": n.label, "floor": n.floor, "kind": n.kind,
                          "x": n.x, "z": n.z, "is_exit": n.is_exit, "blocked": n.id in blocked, "manual_blocked": n.id in self.manual_blocked,
                          "trapped": n.kind in ("room", "zone") and not routes.get(n.id, {}).get("available", False),
                          "smoke": round(self.smoke.get(n.id, 0.0), 3),
                          "state": "fire" if n.id in self.flames else
                                   ("alarm" if n.id in self.alarm_nodes else
                                    ("call_point" if n.id in self.manual_calls else
                                    ("smoke" if self.smoke.get(n.id, 0.0) >= SMOKE_WARN else "safe")))})
        edges = [{"from": src, "to": e.target, "distance": e.distance, "vertical": e.vertical}
                 for src, items in self.edges.items() for e in items if src < e.target]
        return {
            "active": bool(self.has_alarm() or help_requests),
            "call_points": sorted(self.manual_calls),
            "location_unknown": self.location_unknown(),
            **self.timeline(),
            "started_at": self.incident_started,
            "last_update": self.last_update,
            "nodes": nodes,
            "edges": edges,
            "alarms": sorted(self.alarm_nodes),
            "fires": self._fires_by_id(),
            "smoke": {k: round(v, 3) for k, v in self.smoke.items()},
            "routes": routes,
            "crew_access": self.crew_access(),
            "manual_route": self.manual_view(),
            "manual_blocks": sorted(self.manual_blocked),
            "residents": list((residents or {}).values()),
            "help_requests": list(help_requests or []),
            "unmapped_alarms": [a for a in self.alarm_sensors if a not in self.sensor_nodes],
            "model_note": "Estimated spread and schematic routing; verify against the approved as-built fire plan.",
        }

    # ------------------------------------------------------------------------------
    # Rescue-team manual routing: tap waypoints, server stitches along the graph.
    # ------------------------------------------------------------------------------
    def _node_reason(self, nid: str) -> Optional[str]:
        if nid in self.manual_blocked:
            return "blocked"
        if nid in self.flames:
            return "fire"
        if nid in self.alarm_nodes:
            return "alarm"
        if self.smoke.get(nid, 0.0) >= SMOKE_BLOCK:
            return "heavy smoke"
        if self.smoke.get(nid, 0.0) >= SMOKE_WARN:
            return "smoke"
        return None

    def _node_level(self, nid: str) -> int:
        reason = self._node_reason(nid)
        return 0 if reason is None else (1 if reason == "smoke" else 2)

    def _hazard_report(self, path: List[str]) -> dict:
        warnings, level, seen = [], 0, set()
        for nid in path:
            if nid in seen:
                continue
            seen.add(nid)
            reason = self._node_reason(nid)
            if reason is None:
                continue
            lv = 1 if reason == "smoke" else 2
            level = max(level, lv)
            n = self.nodes[nid]
            warnings.append({"node": nid, "label": n.label, "floor": n.floor, "reason": reason,
                             "level": LEVEL_NAMES[lv], "smoke": round(self.smoke.get(nid, 0.0), 2)})
        warnings.sort(key=lambda w: (-LEVEL_NAMES.index(w["level"]), w["floor"]))
        if self.location_unknown():
            level = max(level, 1)                            # never grade a route green when the fire is unlocated
        return {"level": level, "warnings": warnings}

    def _segments(self, path: List[str]) -> List[dict]:
        return [{"a": a, "b": b, "level": max(self._node_level(a), self._node_level(b)),
                 "vertical": self.nodes[a].floor != self.nodes[b].floor}
                for a, b in zip(path, path[1:])]

    def _raw_cost(self, path: List[str]) -> float:
        total, blocked = 0.0, self.blocked_nodes()
        for a, b in zip(path, path[1:]):
            edge = next((e for e in self.edges.get(a, []) if e.target == b), None)
            if edge is not None:
                total += self._edge_cost(a, edge, blocked)
        return total

    def validate_waypoints(self, waypoints) -> Tuple[Optional[List[str]], Optional[str]]:
        if not isinstance(waypoints, list) or not waypoints:
            return None, "Tap at least one point"
        if len(waypoints) > MAX_WAYPOINTS:
            return None, "A route can have at most %d points" % MAX_WAYPOINTS
        clean: List[str] = []
        for w in waypoints:
            if not isinstance(w, str) or w not in self.nodes:
                return None, "Unknown map point"
            if clean and clean[-1] == w:
                continue
            # Only the start may be a room / zone: everything after must be a corridor, stair or exit.
            if clean and self.nodes[w].kind not in MANUAL_STOP_KINDS:
                return None, "Only the starting point can be a room: " + self.nodes[w].label
            clean.append(w)
        return clean, None

    def _soft_search(self, origin: str) -> Tuple[Dict[str, float], Dict[str, str]]:
        """Shortest paths that avoid fire / closed nodes when possible but never fail because of them,
        so the commander always gets a route plus an honest red / amber flag instead of an error."""
        bad = self.blocked_nodes()
        dist = {origin: 0.0}
        prev: Dict[str, str] = {}
        pq = [(0.0, origin)]
        while pq:
            cost, node = heapq.heappop(pq)
            if cost != dist.get(node):
                continue
            if node != origin and (self.nodes[node].kind in ("room", "lift") or self.nodes[node].is_exit):
                continue   # rooms and exits are endpoints, never a way through
            for edge in self.edges.get(node, []):
                nxt = edge.target
                nc = cost + self._edge_cost(node, edge, bad) + (HAZARD_PENALTY if nxt in bad else 0.0)
                if nc < dist.get(nxt, float("inf")):
                    dist[nxt] = nc
                    prev[nxt] = node
                    heapq.heappush(pq, (nc, nxt))
        return dist, prev

    @staticmethod
    def _unwind(prev: Dict[str, str], origin: str, target: str) -> List[str]:
        path = [target]
        while path[-1] != origin:
            path.append(prev[path[-1]])
        path.reverse()
        return path

    def complete_to_exit(self, waypoints: List[str]) -> List[str]:
        """Append the cheapest exit after the last tap ('Finish to exit' / presets)."""
        last = waypoints[-1]
        if self.nodes[last].is_exit or len(waypoints) >= MAX_WAYPOINTS:
            return waypoints
        dist, _ = self._soft_search(last)
        exits = [n.id for n in self.nodes.values() if n.is_exit and n.id in dist]
        return waypoints + [min(exits, key=lambda e: dist[e])] if exits else waypoints

    def stitch(self, waypoints) -> dict:
        wps, err = self.validate_waypoints(waypoints)
        if err:
            return {"ok": False, "error": err}
        path, legs = [wps[0]], []
        for i in range(len(wps) - 1):
            dist, prev = self._soft_search(wps[i])
            if wps[i + 1] not in dist:
                return {"ok": False, "error": "No connection from %s to %s"
                        % (self.nodes[wps[i]].label, self.nodes[wps[i + 1]].label)}
            leg = self._unwind(prev, wps[i], wps[i + 1])
            legs.append({"from": i, "to": i + 1, "path": leg})
            path.extend(leg[1:])
        hz = self._hazard_report(path)
        return {"ok": True, "waypoints": wps, "path": path, "legs": legs, "segments": self._segments(path),
                "level": hz["level"], "level_name": LEVEL_NAMES[hz["level"]], "warnings": hz["warnings"],
                "ends_at_exit": self.nodes[path[-1]].is_exit,
                "floors": sorted({self.nodes[n].floor for n in path}),
                "cost": round(self._raw_cost(path), 1)}

    def manual_route_for(self, origin: str, mr: Optional[dict] = None) -> Optional[dict]:
        """What a person at `origin` sees when a rescue route is live: walk to the nearest point on the
        commander's line (avoiding fire), then follow it to its end. None = use the automatic route."""
        mr = mr or self.manual_route
        node = self.nodes.get(origin)
        if not mr or not node or node.floor not in mr["scope_floors"]:
            return None
        path = mr["path"]
        if origin in path:
            tail = path[path.index(origin):]
        else:
            joined = self._shortest_target(origin, set(path))
            if not joined:
                return None
            hit = joined["path"][-1]
            tail = joined["path"][:-1] + path[path.index(hit):]
        # Residents are never sent through fire, heavy smoke or a closed point: use the automatic route.
        if any(n in self.blocked_nodes() for n in tail[1:]) or origin in self.hazard_nodes():
            return None
        hz = self._hazard_report(tail)
        end = tail[-1]
        return {"available": True, "status": self._path_status(tail), "reason": None, "path": tail, "cost": round(self._raw_cost(tail), 2),
                "exit": end if self.nodes[end].is_exit else None, "end": end, "manual": True,
                "version": mr.get("version"), "level": hz["level"], "level_name": LEVEL_NAMES[hz["level"]],
                "held_by_hysteresis": False}

    def preview_for(self, origin: str, stitched: dict, scope: List[int]) -> dict:
        """The resident's view of a DRAFT route (nothing is published or stored)."""
        node = self.nodes[origin]
        out = {"node": origin, "label": node.label, "floor": node.floor, "applies": False}
        mr = {"version": self.manual_version + 1, "path": stitched["path"], "scope_floors": scope}
        r = self.manual_route_for(origin, mr)
        if r:
            out.update(applies=True, path=r["path"], end=r["end"], level_name=r["level_name"],
                       segments=self._segments(r["path"]), warnings=self._hazard_report(r["path"])["warnings"])
        else:
            auto = self._dijkstra(origin) or {}
            out["auto"] = {"available": bool(auto.get("available")), "path": auto.get("path", []), "exit": auto.get("exit"),
                           "reason": auto.get("reason")}
        return out

    def publish_manual(self, waypoints, floors=None) -> dict:
        res = self.stitch(waypoints)
        if not res["ok"]:
            return res
        scope = sorted({int(f) for f in (floors or []) if isinstance(f, int) and 0 <= f <= 9}) or res["floors"]
        self.manual_version += 1
        self.manual_route = {"version": self.manual_version, "waypoints": res["waypoints"], "path": res["path"],
                             "scope_floors": scope, "published_at": time.time()}
        self.route_cache.clear()
        res.update(version=self.manual_version, scope_floors=scope)
        return res

    def revoke_manual(self) -> bool:
        had = self.manual_route is not None
        self.manual_route = None
        self.route_cache.clear()
        return had

    def set_manual_block(self, node_id: str, blocked: bool) -> Tuple[bool, str]:
        node = self.nodes.get(node_id) if isinstance(node_id, str) else None
        if node is None:
            return False, "Unknown map point"
        if blocked:
            if node.kind not in MANUAL_STOP_KINDS:
                return False, "Only corridors, stairs and exits can be closed"
            self.manual_blocked.add(node_id)
        else:
            self.manual_blocked.discard(node_id)
        self.route_cache.clear()
        return True, ""

    def manual_view(self) -> Optional[dict]:
        mr = self.manual_route
        if not mr:
            return None
        hz = self._hazard_report(mr["path"])
        return {"version": mr["version"], "waypoints": mr["waypoints"], "path": mr["path"],
                "scope_floors": mr["scope_floors"], "published_at": mr["published_at"],
                "level": hz["level"], "level_name": LEVEL_NAMES[hz["level"]], "warnings": hz["warnings"][:20],
                "ends_at_exit": self.nodes[mr["path"][-1]].is_exit}

    def export_manual(self) -> dict:
        return {"version": self.manual_version, "blocked": sorted(self.manual_blocked), "route": self.manual_route}

    def restore_manual(self, data: dict) -> None:
        """Reload rescue overrides after a server restart; anything referring to unknown nodes is dropped."""
        if not isinstance(data, dict):
            return
        self.manual_version = max(self.manual_version, int(data.get("version") or 0))
        self.manual_blocked = {n for n in data.get("blocked", []) if n in self.nodes}
        r = data.get("route")
        if isinstance(r, dict) and r.get("path") and all(n in self.nodes for n in r["path"]):
            self.manual_route = {k: r[k] for k in ("version", "waypoints", "path", "scope_floors", "published_at") if k in r}

    def test_random_scenarios(self, scenarios: int = 1000, seed: int = 2026) -> dict:
        """Exercise the no-alarm-zone routing invariant over repeatable random scenarios.

        Each scenario creates one or more randomly blocked alarm zones and one random
        occupied origin. Production snapshots run Dijkstra for every graph node.
        """
        rng = random.Random(seed)
        node_ids = list(self.nodes)
        checks = 0
        failures = []
        for scenario in range(scenarios):
            self.alarm_nodes = set(rng.sample(node_ids, rng.randint(1, min(8, len(node_ids)))))
            self.flames, self.ignitions, self.arrivals = {}, {}, {}
            self.smoke = {n: rng.random() for n in node_ids if rng.random() < 0.14}
            self.route_cache.clear()
            blocked = self.blocked_nodes()
            origin = rng.choice(node_ids)
            result = self._dijkstra(origin)
            checks += 1
            if result and result.get("available"):
                path = result["path"]
                if any(n in blocked for n in path):
                    failures.append({"scenario": scenario, "origin": origin, "path": path})
                elif any(not any(e.target == b for e in self.edges[a]) for a, b in zip(path, path[1:])):
                    failures.append({"scenario": scenario, "origin": origin, "path": path, "error": "non-edge"})
            if failures:
                break
        self.alarm_nodes.clear()
        self.flames.clear()
        self.sensor_smoke.clear()
        self.smoke.clear()
        self.route_cache.clear()
        return {"scenarios": scenarios, "route_checks": checks,
                "failures": len(failures), "passed": not failures, "failure_examples": failures[:3],
                "meaning": "routing invariant only; not real-world evacuation accuracy"}

    def clear_incident(self) -> None:
        self.alarm_sensors.clear()
        self.alarm_nodes.clear()
        self.flames.clear()
        self.ignitions.clear()
        self.arrivals = {}
        self.manual_calls.clear()
        self.sensor_smoke.clear()
        self.smoke.clear()
        self.route_cache.clear()
        self.incident_started = None
        self.manual_blocked.clear()
        self.manual_route = None