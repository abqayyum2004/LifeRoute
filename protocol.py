"""Line format for the SIMULATED fire panel (representative, not a vendor format).

States are only: ALARM, TROUBLE, SUPERVISORY (and NORMAL after RESTORE).
Operator events: ACK, SILENCE, RESET.   Panel keep-alive: POLL (one per panel every ~2 s).
Sensor value line: READING (point address, carries OBSC / TEMP value; not a state change).

Line:  HH:MM:SS DD/MM/YY EVENT ADDR ZONE DEVICE TEXT   (CR LF terminated)
  14:32:19 18/10/26 ALARM       N01L02D045 Z003 SMOKE-PHOTO  OBSC 2.9%/ft
  14:32:31 18/10/26 ACK         N01        ---  PANEL        OPERATOR ACKNOWLEDGE
  14:32:33 18/10/26 POLL        N01        ---  PANEL        ALL POINTS OK

Layout: ONE panel = 9 loops (loop N = floor N) x 25 detectors + 25 modules = 450 points, 45 zones.
A zone holds 5 detectors (D) + 5 modules (M) of one loop.
Location is NOT stored: it is derived from each device's loop response latency (see latency_us).
"""
import re

LOOPS, DETECTORS_PER_LOOP, MODULES_PER_LOOP = 9, 25, 25
ZONES_PER_LOOP, ZONE_SIZE = 5, 5                    # a zone = 5 detectors + 5 modules of one loop
ZONES_PER_NODE = LOOPS * ZONES_PER_LOOP             # 45
POINTS_PER_NODE = LOOPS * (DETECTORS_PER_LOOP + MODULES_PER_LOOP)   # 450

POINT_EVENTS = {"ALARM": "ALARM", "TROUBLE": "TROUBLE", "SUPERVISORY": "SUPERVISORY",
                "RESTORE": "NORMAL"}
OPERATOR_EVENTS = {"ACK", "SILENCE", "RESET"}
ALL_EVENTS = set(POINT_EVENTS) | OPERATOR_EVENTS | {"TIMESYNC", "POLL", "READING"}
ACTIVE_STATES = ("ALARM", "TROUBLE", "SUPERVISORY")
MAX_LINE = 200

DETECTOR_TYPES = ["SMOKE-PHOTO", "SMOKE-PHOTO", "SMOKE-PHOTO", "MULTI-CO", "HEAT"]
MODULE_TYPES = ["PULL-STATION", "PULL-STATION", "MONITOR", "VALVE-TAMPER", "RELAY"]

LINE_RE = re.compile(
    r"^(?P<hh>\d\d):(?P<mm>\d\d):(?P<ss>\d\d) (?P<dd>\d\d)/(?P<mo>\d\d)/(?P<yy>\d\d) +"
    r"(?P<event>[A-Z]+) +"
    r"(?P<addr>N\d\d(?:L\d\d[DM]\d{3})?) +"
    r"(?P<zone>Z\d{3}|---) +"
    r"(?P<dev>[A-Z0-9-]+)(?: +(?P<text>.*))?$")
ADDR_RE = re.compile(r"^N(\d\d)(?:L(\d\d)([DM])(\d{3}))?$")
VALUE_RE = re.compile(r"(?:OBSC|TEMP) (\d+(?:\.\d+)?)")


def make_addr(node, loop, kind, num):
    return "N%02dL%02d%s%03d" % (node, loop, kind, num)


def dev_of(kind, loop, num):
    types = DETECTOR_TYPES if kind == "D" else MODULE_TYPES
    return types[(num + loop) % len(types)]


def zone_of(loop, num):
    return (loop - 1) * ZONES_PER_LOOP + (num - 1) // ZONE_SIZE + 1      # 1..45 per node


def zone_points(node, zone):
    """All sensors (D) and modules (M) that belong to one zone (1..45) of one node."""
    loop, blk = (zone - 1) // ZONES_PER_LOOP + 1, (zone - 1) % ZONES_PER_LOOP
    out = []
    for kind in "DM":
        for num in range(blk * ZONE_SIZE + 1, blk * ZONE_SIZE + ZONE_SIZE + 1):
            out.append({"addr": make_addr(node, loop, kind, num), "kind": kind,
                        "num": num, "dev": dev_of(kind, loop, num)})
    return out


def latency_us(node, loop, kind, num, rng):
    """SIMULATED loop response latency (microseconds) of one device, as the panel would measure it.
    Devices answer in the order they sit on the loop cable (detector n, module n, detector n+1 ...), so the
    latency grows with the cable distance from the panel. Replace this with the panel's real per-device
    response time on site. rng = random.Random; each call returns one noisy sample."""
    order = (num - 1) * 2 + (1 if kind == "M" else 0)          # 0..49 position along the loop
    return round(40.0 + order * 3.4 + (loop % 3) * 0.2 + rng.gauss(0, 0.9), 2)


def format_line(dt, event, addr, zone, dev, text=""):
    """Build one CR/LF-terminated panel line. `zone` is 'Z014' or '---'."""
    line = "%s %s %-11s %-10s %s %-12s %s" % (
        dt.strftime("%H:%M:%S"), dt.strftime("%d/%m/%y"), event, addr, zone, dev, text)
    return line.rstrip() + "\r\n"


def parse_line(line):
    """Return a dict for a valid line, or None if it does not look like a panel line."""
    m = LINE_RE.match(line)
    if not m:
        return None
    g = m.groupdict()
    hh, mi, ss = int(g["hh"]), int(g["mm"]), int(g["ss"])
    dd, mo, yy = int(g["dd"]), int(g["mo"]), int(g["yy"])
    if hh > 23 or mi > 59 or ss > 59 or not 1 <= mo <= 12 or not 1 <= dd <= 31:
        return None
    ev = g["event"]
    if ev not in ALL_EVENTS:
        return None
    a = ADDR_RE.match(g["addr"])
    node = int(a.group(1))
    if node < 1:
        return None
    loop = kind = num = None
    if a.group(2):                                   # point address
        loop, kind, num = int(a.group(2)), a.group(3), int(a.group(4))
        limit = DETECTORS_PER_LOOP if kind == "D" else MODULES_PER_LOOP
        if not 1 <= loop <= LOOPS or not 1 <= num <= limit:
            return None
        if (ev not in POINT_EVENTS and ev != "READING") or g["zone"] == "---":
            return None
    else:                                            # panel-level line
        if ev in POINT_EVENTS and g["dev"] != "PANEL":
            return None
    text = (g["text"] or "").strip()
    v = VALUE_RE.search(text)
    return {
        "event": ev,
        "panel_ts": "20%02d-%02d-%02dT%02d:%02d:%02d" % (yy, mo, dd, hh, mi, ss),
        "node": node, "loop": loop, "kind": kind, "num": num, "addr": g["addr"],
        "zone": int(g["zone"][1:]) if g["zone"] != "---" else None,
        "dev": g["dev"], "text": text, "value": float(v.group(1)) if v else None,
    }


def state_key(msg):
    """Key under which a point (or a panel-level trouble) is tracked."""
    return msg["addr"] if msg["loop"] else "%s|%s" % (msg["addr"], msg["text"])


class LineParser:
    """Byte-stream to parsed lines. Tolerates split chunks, CR/LF/CRLF, junk and bad lines."""

    def __init__(self):
        self.buf = b""
        self.lines_ok = 0
        self.bad_lines = 0
        self.oversize = 0

    def feed(self, data):
        self.buf += data
        parts = re.split(rb"[\r\n]+", self.buf)
        self.buf = parts.pop()                       # incomplete tail (or b"")
        out = []
        for raw in parts:
            if not raw:
                continue
            msg = parse_line(raw.decode("ascii", "replace"))
            if msg:
                self.lines_ok += 1
                out.append(msg)
            else:
                self.bad_lines += 1
        if len(self.buf) > MAX_LINE:                 # no terminator for far too long
            self.buf = b""
            self.oversize += 1
        return out