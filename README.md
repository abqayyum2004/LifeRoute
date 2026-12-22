# LifeRoute

**When the alarm sounds, every resident should know which way to go.**

**[▶ Watch the demo video](https://drive.google.com/file/d/1Nj3ZFDs4wDouCSjStYWCotHraGnr6Bfu/view?usp=sharing)**

<img src="docs/resident-route.png" alt="LifeRoute resident screen showing the way out during a simulated fire" width="320">

LifeRoute turns fire-panel alarms into live directions for the people inside a building. A resident enters a flat number and sees a step-by-step way out, or the way back to a refuge flat when the exit is blocked. The rescue team sees who needs help and can send its own route to residents' screens.

It is a prototype for a modelled apartment building (Aurelia Residency, 25 flats), running on a simulated panel protocol. **It is not a certified life-safety system.**

## Hardware

<img src="docs/OLED%20screen.jpeg" alt="ESP32 gateway OLED showing alarm counts and a detector being watched" width="360">

The gateway's OLED during a test with simulated panel data. It shows the alarm count, the panel poll status and a detector reading being checked. Here the server link is running over USB serial.

## For residents

- **Access in an emergency:** while a fire alarm is active, a flat number is enough and no password is asked. At other times a registered flat and password are required.
- **Step-by-step exit route:** stairs only, never lifts, with warnings where the model expects smoke.
- **Turn-back and refuge directions:** if the way out is blocked, directions lead to a reachable flat (your own first), with what to do once inside.
- **Check in or ask for help:** mark yourself safe or out, or tap "Need help". An SMS fallback link appears if a number is configured.

## Rescue routes

The rescue team signs in, picks waypoints, previews the route (graded green, amber or red) and publishes it to chosen floors. Residents on those floors receive it as their directions. If it would take a resident through fire, heavy smoke or a closed point, they get the automatic route instead.

The team's dashboard also has Fire, Floors, People and Crew views, and a 3D fire-development replay.

## How it works

![LifeRoute architecture block diagram](docs/architecture.png)

```
Fire panel (simulated) -> ESP32 gateway -> Python server -> resident and rescue screens
                          Wi-Fi or USB      fire model and routing
```

The server makes all routing decisions. The browser turns its paths into directions.

## Quick start (no hardware)

```bash
python server.py --direct --user worker --password "CHANGE_THIS_PASSWORD" --fresh
```

Open `http://localhost:8080`. Choose the resident view and enter a flat (101-104, or 201-203 up to 801-803) once an alarm is active, or choose Worker / Firefighter and sign in.

## Register residents

Needed only for sign-in when no alarm is active. This adds flat 301 to `resident_rooms.json` (git-ignored). Restart the server afterwards.

```bash
python -c "import json,os,hashlib,getpass,pathlib;from fire_safety import FireSafetyModel as M;r='301';p=pathlib.Path('resident_rooms.json');d=json.loads(p.read_text()) if p.exists() else {};s=os.urandom(16);d[r]={'node':M().flat_node(r),'password_salt':s.hex(),'password_pbkdf2':hashlib.pbkdf2_hmac('sha256',getpass.getpass().encode(),s,260000).hex()};p.write_text(json.dumps(d,indent=2))"
```

## Run with the ESP32 gateway

1. In the Arduino IDE, add the ESP32 boards package by Espressif (Boards Manager). Set Board to **XIAO_ESP32S3** and **USB CDC On Boot** to **Enabled**.
2. In Library Manager, install **Adafruit SSD1306** and **Adafruit GFX Library**.
3. Fill in Wi-Fi, server address and a token of at least 16 characters in `firmware/fire_gateway/secrets.h` (if it is missing, copy `secrets.example.h`).
4. Open `firmware/fire_gateway/fire_gateway.ino`, check the pin settings against your wiring, and upload.

Then set the same token on the server and start it:

```bash
export FIRE_GATEWAY_TOKEN="at-least-16-random-characters"   # PowerShell: $env:FIRE_GATEWAY_TOKEN="..."
python server.py --user worker --password "CHANGE_THIS_PASSWORD"
```

The gateway connects on TCP port 9000; the dashboard is on port 8080. For the optional USB relay:

```bash
python -m pip install -r requirements.txt
python panel_to_esp32.py COM5 --server 127.0.0.1:9000
```

## Project layout

```
firmware/fire_gateway/   ESP32 sketch, panel parser, secrets
server.py                web server
fire_safety.py           fire model and routing
index.html               resident and rescue screens
panel_sim.py, protocol.py, panel_to_esp32.py   simulator and USB relay
aurelia_points.json      sensor inventory
vendor/                  bundled three.js
```

## Tests

```bash
python validate_liferoute.py
```

Covers the 516-point inventory, pull stations, the fire timeline, smoke blocking, refuge paths, 1,000 blocked-route scenarios and gateway authentication.

## Safety and limitations

- Routes avoid fire, detector alarms, closed points and modelled smoke of 0.70 or more; 0.35 or more is a warning. These thresholds and the spread timings are illustrative, not CFD or evacuation-time calculations.
- Pull stations raise an alarm but never start the fire model. Until a detector establishes a location, routes are marked unknown, never clear.
- The gateway forwards live smoke readings. An unconfirmed reading can warn and add route cost, but cannot block a route.
- The building layout is a schematic reading of drawings, not a survey. Lift and electrical-room connections are assumptions.
- No real manufacturer's panel has been integrated or tested.
- Gateway and web traffic are unencrypted: use a trusted network. Offline install needs HTTPS or localhost.
- Follow approved signage and emergency services over this software.

## License

MIT. See [LICENSE](LICENSE). Bundled three.js keeps its own license in `vendor/LICENSE`.
