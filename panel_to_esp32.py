"""Run the simulated fire panel and stream its ASCII lines to the ESP32 over USB serial.
The same USB cable also carries the ESP32's TEMPORARY SERIAL path to the website server:
when the ESP32 loses Wi-Fi / the server it prints its "@ {json}" lines on USB, this script forwards them to
server.py (TCP) and hands server commands ("!ACK 1") plus compact model telemetry
("!EMG ...") back to the ESP32 during the temporary serial path.

Put this next to panel_sim.py and protocol.py.   pip install pyserial
  python panel_to_esp32.py COM5
  python panel_to_esp32.py /dev/ttyACM0 --server 127.0.0.1:9000 --min-gap 5 --max-gap 10 --noise 0.05

Test without pulling cables (times are seconds after streaming starts):
  --fault wifi:60:40       ESP32 Wi-Fi/server forced off from t=60 s for 40 s -> it shifts to temporary serial
  --fault panel2:120:60    panel 2 stops printing its POLL from t=120 s for 60 s -> panel offline after 10 s

Panel input lines go ESP32-ward; POLL lines are consumed by the ESP32 (it reports status to the server every 30 s).
ACK/SILENCE/RESET come back from the ESP32 as "> ACK N01" (N00 = all). During temporary serial fallback,
server-to-gateway operator commands and validated !EMG model summaries are relayed back to the ESP32.
Lines the ESP32 prints starting with "# " are debug output.
"""
import argparse
import json
import os
import select
import socket
import time
from pathlib import Path
from collections import deque

try:
    import serial
except ImportError:  # allow --help without pyserial; actual USB run requires it
    serial = None

from panel_sim import PanelSim


MAX_SERVER_LINE = 191  # matches the ESP32's bounded command-line buffer


def is_server_command(text):
    """Validate downlink commands before relaying them to the ESP32.

    !EMG fields: seq active floor fire_count smoke_count blocked_count alarm_count max_smoke_pct source
    The message contains only model counts/zone token; no resident information is sent to the gateway.
    """
    parts = text.split()
    if len(parts) == 2 and parts[0] in ("!ACK", "!SILENCE", "!RESET"):
        try:
            node = int(parts[1])
        except ValueError:
            return False
        return 0 <= node <= 4

    if len(parts) != 10 or parts[0] != "!EMG":
        return False
    try:
        seq, active, floor, fire_count, smoke_count, blocked_count, alarm_count, max_smoke = map(int, parts[1:9])
    except ValueError:
        return False
    source = parts[9]
    return (
        1 <= seq <= 0xFFFFFFFF and active in (0, 1) and -1 <= floor <= 8
        and 0 <= fire_count <= 255 and 0 <= smoke_count <= 255
        and 0 <= blocked_count <= 255 and 0 <= alarm_count <= 255
        and 0 <= max_smoke <= 100 and len(source) <= 31
        and all(ch.isalnum() or ch in ":_-" for ch in source)
    )


def parse_fault(s):
    try:
        kind, start, dur = s.split(":")
        if kind != "wifi" and not (kind.startswith("panel") and kind[5:].isdigit()):
            raise ValueError
        return kind, float(start), float(dur)
    except ValueError:
        raise argparse.ArgumentTypeError("use KIND:START_S:DURATION_S, e.g. wifi:60:40 or panel2:120:60")


class Usb:
    """USB serial link to the ESP32 that survives the cable being pulled."""

    def __init__(self, port, baud, dtr):
        self.port, self.baud, self.dtr = port, baud, dtr
        self.ser = None
        self.reopen_at = 0.0

    def open(self):
        if serial is None:
            raise SystemExit("pyserial is required for the ESP32 USB bridge. Install it with: python -m pip install pyserial")
        try:
            ser = serial.Serial()
            ser.port, ser.baudrate, ser.timeout = self.port, self.baud, 0
            ser.dtr = self.dtr
            ser.rts = False              # avoid resetting the board when the port opens
            ser.open()
        except (serial.SerialException, OSError):
            self.ser = None
            return False
        self.ser = ser
        return True

    def drop(self):
        try:
            self.ser.close()
        except Exception:
            pass
        self.ser = None
        self.reopen_at = time.time() + 3

    def reopen(self, now):
        if self.ser is None and now >= self.reopen_at:
            if self.open():
                print("USB serial is back")
            else:
                self.reopen_at = now + 3

    def read(self):
        if self.ser is None:
            return b""
        try:
            return self.ser.read(4096)
        except (serial.SerialException, OSError):
            print("USB serial LOST")
            self.drop()
            return b""

    def write(self, data):
        if self.ser is None:
            return False
        try:
            for i in range(0, len(data), 64):
                self.ser.write(data[i:i + 64])
                time.sleep(0.01)
            return True
        except (serial.SerialException, OSError):
            print("USB serial LOST")
            self.drop()
            return False


class ServerLink:
    """TCP link PC -> server.py. Open while the ESP32 is on temporary serial (and a little after)."""

    def __init__(self, host, port, hold=15.0, token=""):
        self.token = token
        self.host, self.port, self.hold = host, port, hold
        self.sock, self.rx, self.retry_at, self.last_line = None, b"", 0.0, 0.0
        self.pending = deque(maxlen=200)     # "@ {json}" lines waiting for the connection

    def queue(self, text, now):
        self.pending.append((text + "\n").encode())
        self.last_line = now

    def close(self):
        if self.sock:
            try:
                self.sock.close()
            except OSError:
                pass
        self.sock, self.rx = None, b""

    def pump(self, now, want):
        """Connect when wanted, send queued lines, return the command lines the server sent back."""
        if (want or self.pending) and not self.sock and now >= self.retry_at:
            try:
                s = socket.create_connection((self.host, self.port), timeout=2)
                s.settimeout(2)
                hello = {"type": "hello", "id": "esp32-1", "path": "serial", "token": self.token}
                s.sendall(("@ " + json.dumps(hello) + "\n").encode())
                self.sock = s
                print("SERVER link open (ESP32 on temporary serial)")
            except OSError as ex:
                self.retry_at = now + 3
                print("SERVER connect failed:", ex)
        if self.sock and self.pending:
            try:
                self.sock.sendall(b"".join(self.pending))
                self.pending.clear()
            except OSError:
                print("SERVER link lost")
                self.close()
        cmds = []
        if self.sock:
            try:
                while select.select([self.sock], [], [], 0)[0]:
                    d = self.sock.recv(1024)
                    if not d:
                        print("SERVER closed the link")
                        self.close()
                        break
                    self.rx += d
                    if len(self.rx) > MAX_SERVER_LINE and b"\n" not in self.rx:
                        print("SERVER sent an overlong command line; discarded")
                        self.rx = b""
            except OSError:
                self.close()
            while b"\n" in self.rx:
                line, self.rx = self.rx.split(b"\n", 1)
                if len(line) > MAX_SERVER_LINE:
                    print("SERVER command exceeded ESP32 limit; discarded")
                    continue
                text = line.decode("ascii", "replace").strip()
                if text.startswith("!"):
                    if is_server_command(text):
                        cmds.append(text)
                    else:
                        print("SERVER sent an unsupported or malformed command; ignored")
            if self.sock and not want and not self.pending and now - self.last_line > self.hold:
                print("SERVER link closed (ESP32 is back on Wi-Fi)")
                self.close()
        return cmds


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("port", help="ESP32 USB serial port, e.g. COM5 or /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--min-gap", type=float, default=15.0, help="min seconds between new events")
    ap.add_argument("--max-gap", type=float, default=30.0, help="max seconds between new events")
    ap.add_argument("--speed", type=float, default=1.0, help="time compression")
    ap.add_argument("--noise", type=float, default=0.0, help="per-line corruption probability")
    ap.add_argument("--nodes", type=int, default=None,
                    help="virtual panel count (default: 3 with Aurelia inventory, otherwise 1)")
    ap.add_argument("--aurelia", action="store_true",
                    help="simulate the mapped Aurelia building inventory through the ESP32 bridge")
    ap.add_argument("--inventory", help="custom JSON point inventory; overrides --aurelia")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--glitch-weight", type=float, default=2.0, help="how often sensor spikes happen (0 = never)")
    ap.add_argument("--show-poll", action="store_true", help="also print the 2 s POLL lines")
    ap.add_argument("--wait", type=int, default=40, help="seconds to wait for the ESP32 to reach the server before streaming (0 = off)")
    ap.add_argument("--dtr", action="store_true", help="assert DTR (try this if the ESP32 prints nothing)")
    ap.add_argument("--server", default="127.0.0.1:9000", help="server.py gateway port, used for the temporary serial path")
    ap.add_argument("--fault", action="append", type=parse_fault, default=[],
                    metavar="KIND:START:DUR", help="wifi:60:40 or panel2:120:60 (repeatable)")
    ap.add_argument("--generic", action="store_true",
                    help="use 1 generic virtual panel instead of the default Aurelia 3-panel inventory")
    ap.add_argument("--token", default=os.environ.get("FIRE_GATEWAY_TOKEN", ""), help="server gateway token")
    a = ap.parse_args()
    if not a.generic and not a.inventory and a.nodes is None and Path(__file__).with_name("aurelia_points.json").is_file():
        a.aurelia = True                       # default: Aurelia building inventory, 3 panels
    a.nodes = a.nodes if a.nodes is not None else (3 if a.aurelia or a.inventory else 1)
    if (a.aurelia or a.inventory) and a.nodes != 3:
        ap.error("the Aurelia building inventory requires exactly 3 virtual panels; use --nodes 3")
    inventory = a.inventory or (str(Path(__file__).with_name("aurelia_points.json")) if a.aurelia else None)
    if inventory and not Path(inventory).is_file():
        ap.error("point inventory file not found: " + inventory)

    host, _, port = a.server.rpartition(":")
    link = ServerLink(host or "127.0.0.1", int(port), token=a.token)
    usb = Usb(a.port, a.baud, a.dtr)
    if not usb.open():
        raise SystemExit("cannot open " + a.port)
    sim = PanelSim(a.seed, a.noise, a.min_gap, a.max_gap, a.speed, a.nodes,
                   glitch_weight=a.glitch_weight, inventory=inventory)
    state = {"path": "wifi", "ready": False}

    def on_esp_line(text, now):
        if text.startswith("@ "):                          # ESP32 is on temporary serial: pass it to the server
            link.queue(text, now)
            print("SERIAL > server:", text[2:90])
            return
        if text.startswith("# hb "):                       # heartbeat: "# hb <ip> <wifi|serial>"
            w = text[5:].split()
            state["path"] = w[1] if len(w) > 1 else "wifi"
            return
        if "server connected" in text:
            state["ready"] = True
        if text.startswith("> EMG "):
            print("ESP32 acknowledged emergency telemetry:", text[6:90])
        elif text.startswith("> "):                        # operator command the ESP32 forwarded to the panel
            w = text[2:].split()
            if len(w) == 2 and w[1].startswith("N") and w[1][1:].isdigit():
                try:
                    sim.command(time.time(), w[0], int(w[1][1:]))
                except Exception as ex:
                    print("command failed:", ex)
        if text:
            print("ESP32 <", text)

    rx = b""

    def pump_usb():
        nonlocal rx
        rx += usb.read()
        while b"\n" in rx:
            line, rx = rx.split(b"\n", 1)
            on_esp_line(line.decode("utf-8", "replace").strip(), time.time())

    # Opening the port usually reboots the board. Wait for Wi-Fi + server so no events are lost.
    t_end = time.time() + a.wait
    while a.wait and time.time() < t_end and not state["ready"] and state["path"] != "serial":
        pump_usb()
        time.sleep(0.1)

    t0 = time.time()

    def fault_on(kind, now):
        return any(k == kind and t0 + s <= now < t0 + s + d for k, s, d in a.fault)

    profile = ("Aurelia: %d mapped points across N01/N02/N03" % len(sim.inventory)) if inventory else "%d generic virtual panel(s)" % a.nodes
    print("streaming %s through ESP32 USB serial %s (Ctrl+C to stop)" % (profile, a.port))
    net_cut, next_ping, shown = False, 0.0, "wifi"
    try:
        while True:
            now = time.time()
            usb.reopen(now)
            sim.dead_poll = {n for n in range(1, a.nodes + 1) if fault_on("panel%d" % n, now)}
            cut = fault_on("wifi", now)
            if cut != net_cut and usb.write(b"!NET 0\n" if cut else b"!NET 1\n"):
                net_cut = cut
                print("*** test: ESP32 Wi-Fi/server %s ***" % ("forced OFF" if cut else "back ON"))
            if now >= next_ping:                           # tells the ESP32 a PC is listening on this cable
                usb.write(b"!PC 0\n")
                next_ping = now + 3

            for raw in sim.tick(now).splitlines(keepends=True):
                ok = usb.write(raw)
                text = raw.decode("ascii", "replace").strip()
                if text and (a.show_poll or " POLL " not in text):
                    print("PANEL >", text + ("" if ok else "   [LOST: USB down]"))

            pump_usb()
            if state["path"] != shown:
                shown = state["path"]
                print("*** ESP32 server path: %s ***" % ("TEMPORARY SERIAL" if shown == "serial" else "Wi-Fi"))
            for c in link.pump(now, state["path"] == "serial"):
                if c.startswith("!EMG "):
                    fields = c.split()
                    print("SERVER > ESP32 model telemetry: seq=%s active=%s floor=%s fires=%s smoke=%s blocked=%s" %
                          (fields[1], fields[2], fields[3], fields[4], fields[5], fields[6]))
                else:
                    print("SERVER > ESP32:", c)
                usb.write((c + "\n").encode("ascii"))
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        if usb.ser:
            usb.ser.close()
        link.close()


if __name__ == "__main__":
    main()