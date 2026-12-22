import json, socket, sys, threading, time
from pathlib import Path
BASE = Path(__file__).resolve().parent
sys.path.insert(0, str(BASE))
from fire_safety import FireSafetyModel, SMOKE_BLOCK
from panel_sim import PanelSim
import server

rows = json.loads((BASE / "aurelia_points.json").read_text(encoding="utf-8"))
T0 = time.time()

def mapped():
    m = FireSafetyModel()
    assert m.register_sensor_map([{"addr": r["addr"], "node": r["graph_node"]} for r in rows]) == 516
    return m

def point(node, dev):
    return next(r for r in rows if FireSafetyModel().canonical_node(r["graph_node"]) == node and r["dev"] == dev)

def alarm(m, r, ts=T0):
    m.set_alarm({"addr": r["addr"], "device": r["dev"], "ts": ts})

def test_inventory():
    assert len({r["addr"] for r in rows}) == 516
    PanelSim(nodes=3, inventory=str(BASE / "aurelia_points.json"))
    assert sum(n.id.endswith("_flat") for n in mapped().nodes.values()) == 25

def test_every_pull_station_is_not_a_fire():
    pulls = [r for r in rows if r["dev"] == "PULL-STATION"]
    assert pulls
    for r in pulls:
        m = mapped(); alarm(m, r); m.update(T0 + 3600)
        s = m.timeline()
        assert m.manual_calls and not m.flames and not m.alarm_nodes and s["fire_origin"] is None

def test_timeline_matches_engine():
    m = mapped(); alarm(m, point("L3:A_flat", "SMOKE-PHOTO"))
    s = m.snapshot()
    assert s["fire_origin"] == "L3:A_flat" and s["fire_timeline"][0]["time_s"] == 0
    assert s["fire_timeline_duration_s"] > 0 and s["smoke_timeline"]
    for step in s["fire_timeline"][:10]:
        x = mapped(); alarm(x, point("L3:A_flat", "SMOKE-PHOTO")); x.update(T0 + step["time_s"] + 0.1)
        assert step["node_id"] in x.flames, step

def test_lift_and_electrical_detectors_create_hazards():
    for node, dev in (("L4:liftA", "SMOKE-PHOTO"), ("L0:elec", "HEAT")):
        m = mapped(); alarm(m, point(node, dev))
        assert node in m.flames

def test_heavy_smoke_blocks_route():
    m = mapped()
    path = m.route("L3:A_flat")["path"]
    m.smoke = {path[1]: 1.0}
    r = m._dijkstra("L3:A_flat")
    assert not r["available"] or path[1] not in r["path"]
    m.smoke = {path[1]: SMOKE_BLOCK - 0.1}
    assert m._dijkstra("L3:A_flat")["status"] == "warning"

def test_spike_reading_expires():
    m = mapped(); r = point("L3:lobby1", "SMOKE-PHOTO")
    m.add_reading({"addr": r["addr"], "device": r["dev"], "value": 4.0, "ts": T0})
    m.update(T0 + 1); assert m._path_status(["L3:lobby1"]) == "warning" and "L3:lobby1" not in m.blocked_nodes()
    m.update(T0 + 120); assert m._path_status(["L3:lobby1"]) == "clear"

def test_routes_never_use_lifts_or_hazards():
    m = mapped(); alarm(m, point("L2:B_flat", "SMOKE-PHOTO")); m.update(T0 + 90)
    bad = m.blocked_nodes()
    for r in m.all_routes().values():
        if r["available"]:
            assert not any(n in bad or m.nodes[n].kind == "lift" for n in r["path"][1:])
    assert m.test_random_scenarios(1000)["passed"]

def test_refuge_guidance_when_exit_is_blocked():
    m = mapped(); alarm(m, point("L3:lobby1", "SMOKE-PHOTO")); m.update(T0 + 90)
    bad = m.blocked_nodes()
    stuck = [r for r in m.all_routes().values() if not r["available"]]
    assert any(len(p) > 1 for r in stuck for p in r["refuges"].values())
    for r in stuck:
        for flat, path in r["refuges"].items():
            assert flat.endswith("_flat") and not any(n in bad for n in path[1:])

def test_pull_station_only_is_unknown_never_clear():
    m = mapped(); alarm(m, next(r for r in rows if r["dev"] == "PULL-STATION")); m.update(T0 + 1)
    routes = [r for r in m.all_routes().values() if r["available"]]
    assert routes and all(r["status"] == "unknown" for r in routes)
    assert m.snapshot()["location_unknown"] and m._hazard_report(["L3:stair"])["level"] >= 1
    alarm(m, point("L3:A_flat", "SMOKE-PHOTO")); m.update(T0 + 2)
    assert not m.location_unknown()

def test_server_preload_privacy_and_gateway_auth():
    b = server.Bridge(":memory:", "w", "p", 3, "live gateway", gateway_token="x" * 20)
    b.sms_number = "+10000000000"
    assert b.mapped_points == 516
    assert b.public_emergency_snapshot()["sms_fallback"] == {"configured": True}
    for token, ok in (("wrong", False), ("x" * 20, True)):
        ours, theirs = socket.socketpair()
        t = threading.Thread(target=server.gw_conn, args=(b, theirs, "test"), daemon=True); t.start()
        ours.sendall(('@ {"type":"hello","token":"%s"}\n' % token).encode())
        time.sleep(0.3)
        assert bool(b.conns) == ok
        ours.close(); t.join(3)
    assert "token" not in json.dumps(list(b.recent))
    b.db.close()

if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("PASS", name)
    print("All checks passed. These are software checks, not life-safety validation.")
