# Ground Control Station — CanSat / Rocketry Telemetry

A multi-threaded PyQt5 dashboard for receiving, displaying and logging avionics
telemetry from an XBee 3 PRO link.

## Quick start

```powershell
# 1. Create a virtual environment (PyQt5 needs Python 3.10-3.12; 3.13+ has no wheels)
py -3.11 -m venv .venv

# 2. Install dependencies
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r requirements.txt

# 3. Run
.\.venv\Scripts\python.exe main.py
```

On Linux/macOS: `python3.11 -m venv .venv && source .venv/bin/activate &&
pip install -r requirements.txt && python main.py`.

Optional flags:

```
python main.py --port COM7 --baud 9600 --autoconnect
python main.py --log-dir D:\flight_logs
```

## Testing without a radio

`packet_sim.py` flies a scripted mission and emits real checksum-correct frames.
It defaults to a **TCP server**, and the GCS reaches it through pyserial's
`socket://` URL handler — no virtual COM port driver required (see the module
docstring for why this beats com0com on Windows).

```powershell
# terminal 1
.\.venv\Scripts\python.exe packet_sim.py --rate 20

# terminal 2
.\.venv\Scripts\python.exe main.py
#   → pick "socket://127.0.0.1:5555  (packet_sim.py)" in the Port dropdown
#   → CONNECT, then START LOGGING
```

Fault injection (for the robustness test requirement):

```powershell
.\.venv\Scripts\python.exe packet_sim.py --rate 20 --chaos
```

`--chaos` = 6 % bad checksums, 3 % junk bytes, 3 % truncated frames, 5 % dropped
frames, and a 40-packet burst after 3 s of silence every 10 s. Individual rates
are also settable: `--corrupt-rate`, `--garbage-rate`, `--truncate-rate`,
`--drop-rate`, `--burst`. Run `packet_sim.py --help` for everything.

If you do have com0com installed (or socat on Linux), use a real port pair
instead: `packet_sim.py --serial COM11` and connect the GCS to `COM12`.

## Packet format

```
$TEAM_ID,TIMESTAMP,PACKET_COUNT,ALTITUDE,PRESSURE,TEMP,VOLTAGE,NAV_TIME,
 LAT,LON,NAV_ALT,SATS,ACC_X,ACC_Y,ACC_Z,GYRO_X,GYRO_Y,GYRO_Z,FSM_STATE*CS
```

That is the older 19-field v1 frame, still accepted. The current (v2) frames put
`CANSAT` or `ROCKET` straight after `TEAM_ID` and add fields after `FSM_STATE`:

| Frame | Fields | Added after `FSM_STATE` |
|---|---|---|
| CanSat | 26 | `PM1_0,PM2_5,PM4_0,PM10,REACTION_WHEEL_RPM,RECOVERY_STAGE` |
| Rocket | 22 | `SOLENOID_FIRED,<reserved>` |

`CS` is the 2-hex-digit XOR of every byte between
`$` and `*`. FSM states: 0 BOOT, 1 TEST_MODE, 2 LAUNCH_PAD, 3 ASCENT,
4 DEPLOY, 5 DESCENT, 6 AEROBRAKE_RELEASE, 7 IMPACT.

## Output files

| File | Contents |
|------|----------|
| `logs/Flight_<TEAM_ID>_<YYYY-MM-DD_HHMMSS>.csv` | Every valid packet of one logging session, newest first. START LOGGING always begins a new file. |
| `logs/Flight_..._.csv.journal` | The same rows, oldest first, appended as they arrive. Removed on a clean exit; if it is still there, the program was killed. |
| `logs/errors.log` | Every rejected frame (raw bytes + reason) plus session notes. Always written, even with CSV logging off. |

## Live map

**MAP** (next to CSV TABLE) opens a separate window showing every GNSS fix of
the session, per vehicle. Fixes are recorded whether or not the window is
open, so opening it mid-flight shows the whole track.

* CanSat is a cyan circle, rocket a red triangle - different shape as well as
  colour, so they stay distinguishable in a screenshot or to a colour-blind
  operator. Each label carries altitude and the age of its last fix, turning
  red after 5 s.
* Wheel zooms around the cursor, drag pans, double-click centres. **FOLLOW**
  keeps a vehicle centred (dragging cancels it); **FIT ALL** frames
  everything; **CLEAR TRACKS** clears only the drawing - the CSV and the KML
  export are untouched.
* Tracks reset when START LOGGING begins a new session file, and on
  RESET SENSOR DATA.

**The map works with no network and no files at all.** Nothing is downloaded
at startup, and the pack selected on open is always an offline one.

### Map packs

The **Map pack** dropdown lists everything found in `assets/maps/`, plus the
grid. A pack you pick from the list is remembered in `map_settings.json`;
until you pick one, the map opens on the best offline map it has - a tile
pack covering the launch pad, then any tile pack, then a vector or image
pack, and only then the grid. A pack that will not load falls back to the
grid with a line in the event log - never an error dialog, never an
exception.

**Launch pad.** `map_settings.json` holds
`"launch_pad": {"name": "Launch pad", "lat": 26.720028, "lon": 84.304583}`
(26° 43' 12.1" N, 84° 18' 16.5" E), written on first run; edit it there. The
pad is drawn as a labelled orange diamond, the map opens over it, and while
no ground station position is set (GS **show** unticked) the range rings and
each vehicle's distance and bearing are measured from the pad.

**Overzoom.** Zooming past the deepest level a pack or source has draws the
parent tile scaled up - up to 3 levels beyond it - instead of grey squares,
and the status bar says `overzoomed x2 from z14` (x4, x8). Further than that
it shows grey and says so. Scaled tiles live in memory only.

| Pack kind | What it is | Needs |
|---|---|---|
| **Grid only** | Lat/lon graticule labelled in degrees and minutes, scale bar, north arrow, and range rings at 250 m / 500 m / 1 km / 2 km around the ground station (or the launch pad when none is set). Always available. | nothing |
| **Vector** (`*.osmpack.json`) | OpenStreetMap roads, buildings, water, rail, landuse and place names, rendered by this application. | `tools/fetch_osm_vectors.py`, once, at home |
| **Tiles** (`*.mbtiles`) | A raster tile pack. | `tools/fetch_tiles.py`, QGIS or MOBAC |
| **Image** (`NAME.png` + `NAME.json`) | Your own satellite or scanned-map image, georeferenced. | you supply it |
| *online sources* | Listed last and labelled `(online)`. The only entries that touch the network. | a connection |

A bundled **India overview** (Natural Earth, public domain, 196 KB) ships in
`assets/maps/`, so a fresh clone shows the country outline, state boundaries
and major cities when zoomed out.

### Online sources

Two are built in: **OpenStreetMap** and **ISRO Bhuvan (boundaries only)**.
The second is a WMS layer of administrative boundaries - over most of a
launch site it draws nothing but a faint "bhuvan" watermark, which is
correct, not a fault. It has no imagery or roads.

**Before using OpenStreetMap, put your contact in `map_settings.json`.**
OSM's tile usage policy asks every application to identify itself with a
way to reach whoever runs it. The field is written into the file the first
time the map opens, empty, with a help line beside it:

```json
"osm_contact": "you@example.org",
```

Use an email address or a web page that reaches you. Until it is filled in
the project page is sent instead, and the map's status line and the event
log both remind you.

Tiles are fetched by a small pool of background workers using Python's own
TLS and the Windows certificate store, so they do not depend on the OpenSSL
files bundled with Qt. Redirects are followed and the system proxy is used.
Connect timeout is 3 s; read timeout is 8 s by default and can be set per
source with `"read_timeout"` in `map_sources.json` (Bhuvan uses 12 s, since
it renders each tile on demand).

**Fetched tiles are kept on disk** under `logs/tile_cache/`, up to 500 MB,
oldest-used removed first. OpenStreetMap's policy permits this, and it means
a view you have already looked at at home keeps working with no network.
Delete the folder to clear it.

**When something fails, the status line says what.** Instead of a generic
"unreachable" you get the source and the actual reason, for example:

| You see | It means |
|---|---|
| `OpenStreetMap: HTTP 403 (blocked ...; check the User-Agent ...)` | the provider refused this client - fill in `osm_contact` |
| `HTTP 429 (rate limited ...)` | too many requests; wait, or use an offline pack |
| `ISRO Bhuvan (boundaries only): timed out after 12 s` | the server is slow or unreachable |
| `host not found (DNS)` | no network, or the name is wrong |
| `certificate not trusted (...)` | check the PC clock, or a proxy that intercepts HTTPS |
| `not an image (...)` | a captive portal or proxy answered instead of the tile server |

The first failure of each kind is also written once to the event log.

After twelve failures in a row the status says **OFFLINE** with the reason.
That is not permanent: one probe tile is tried every 30 s, and the first
success switches back to online by itself. **RETRY NOW** tries immediately.

**TEST SOURCE** fetches one tile for the centre of the view from the
selected online source, bypassing every cache, and shows the URL, HTTP
status, size, time in milliseconds, the User-Agent sent and the exact error
if any. Use it on the field laptop to tell "no network" from "blocked" from
"slow server" in one click.

### Vector pack for your launch site (recommended)

One Overpass query, no tiles, a few hundred kilobytes:

```bash
python tools/fetch_osm_vectors.py \
    --bbox 74.8305 32.7041 74.8835 32.7491 \
    --out assets/maps/jammu.osmpack.json
```

`--dry-run` prints the query and the area without sending anything. Areas
over 10 km a side are refused: Overpass is donated infrastructure for small
extracts, not regional downloads - for something larger, take a Geofabrik
extract and convert it to the same JSON format, which the map also accepts.
The tool makes exactly **one** request per run and identifies itself; if the
server rate-limits you, wait rather than retrying in a loop.

Data is © OpenStreetMap contributors, ODbL. The map shows that attribution
whenever such a pack is drawn; keep it if you redistribute a pack.

### Raster tile pack

```bash
# 5 x 5 km around the launch site, zoom 12-18 -> 2,218 tiles
python tools/fetch_tiles.py \
    --bbox 74.8305 32.7041 74.8835 32.7491 \
    --zoom 12 18 \
    --source "ISRO Bhuvan (boundaries only)" \
    --out assets/maps/jammu.mbtiles
```

Rate limited (2 req/s, or a source's own `rate_limit` if lower), one request
at a time, resumable, backs off on HTTP 429/503, refuses jobs over 20,000
tiles without `--force` (and over a source's own `max_tiles` even with it),
and **refuses any source not explicitly marked
`"bulk_download": true`** in `map_sources.json`, naming the reason. The OSMF
Tile Usage Policy forbids bulk downloading from `tile.openstreetmap.org`, so
that source is refused by default. Read a provider's terms yourself before
setting that flag. The User-Agent carries `tile_contact` from
`map_settings.json` - **fill it in** with an email or URL where a provider
can reach you.

### Satellite pack for the launch pad (Sentinel-2 cloudless)

10 km x 10 km around the launch pad (5 km each way), zoom 8-14, from EOX's
*Sentinel-2 cloudless 2023* (about 10 m per pixel; the map overzooms past
z14):

```bash
python tools/fetch_tiles.py \
    --bbox 84.2542 26.6751 84.3549 26.7650 \
    --zoom 8 14 \
    --source "Sentinel-2 cloudless 2023 (EOX)" \
    --name "Launch pad 10 km - Sentinel-2 cloudless 2023" \
    --out assets/maps/launchpad_s2.mbtiles
```

49 tiles (z8 1, z9 1, z10 2, z11 2, z12 4, z13 9, z14 30) at 1 request per
second: **under a minute**, giving a file of about 0.85 MB. Interrupt it
whenever you like; the same command resumes. The map picks the pack
automatically when it is present. Outside the 10 km box the map shows the
grid (grey squares), and zoomed out the pack covers only the centre of the
view.

For more context around the pad, widen the box; the tool prints the tile
count and time before downloading anything (`--dry-run` to only look). A
100 km box at zoom 8-14 is 3,016 tiles, about 50 minutes and roughly 57 MB (measured
18.8 KB per tile on the first 1,450);
the source's 4,000-tile cap per job applies.

**Licence: CC BY-NC-SA 4.0 - non-commercial use only, share alike, and the
attribution shown whenever the imagery is.** The map shows
"Sentinel-2 cloudless - https://s2maps.eu by EOX IT Services GmbH (Contains
modified Copernicus Sentinel data 2023)". The 10 km pack is committed in
`assets/maps/` (see `assets/maps/README.md` for its credit, licence, bounds
and zoom), so the map works straight after a clone; the command above
rebuilds it. Any other `.mbtiles` you build stays gitignored.

**Or build the pack in a GUI**, which is often easier and is the only route
for providers this tool refuses:

* **QGIS** - add the layer (Browser -> XYZ Tiles / WMS), zoom to the site,
  then *Processing -> Toolbox -> Raster tools -> Generate XYZ tiles
  (MBTiles)*. Set the extent, zoom 12-18, PNG, output into `assets/maps/`.
* **Mobile Atlas Creator (MOBAC)** - pick the source, select the area, choose
  **MBTiles SQLite** as the atlas format, add zoom 12-18, create into
  `assets/maps/`.

Zoom 12 gives a few kilometres of context; 18 is roughly 0.6 m per pixel,
enough to pick out tracks and buildings for recovery.

### Your own image overlay

Put an image in `assets/maps/` with a sidecar of the same name:

```
assets/maps/launchsite.png
assets/maps/launchsite.json
```
```json
{
  "name": "Launch site, 2026 survey",
  "west": 74.8305, "south": 32.7041,
  "east": 74.8835, "north": 32.7491,
  "attribution": "My own survey photo"
}
```

Produce the image by exporting a view from an imagery source **you are
allowed to use**, or from QGIS (*Project -> Import/Export -> Export Map to
Image*, with "Draw annotations" off; QGIS reports the extent you then copy
into the sidecar). **The image's licence is your responsibility** - the map
says so on screen, and nothing is downloaded on your behalf.

The image is treated as Web Mercator aligned and stretched to those bounds.
Over an area under 10 km that is a good approximation: the Mercator y-scale
changes by about 0.08% over 10 km of latitude at 33°N, under 8 m across the
whole image. Use the opacity slider to fade it so the tracks stay readable.
Very large images are downsampled on a worker thread, so the GUI never
stalls while one loads.

### Offline checklist - do this at home, before you travel

1. **Vector pack for the site, with a 2 km margin.** If the pad is at
   32.7266 N, 74.8570 E, a 2 km margin is about ±0.022° of latitude and
   ±0.027° of longitude:
   ```bash
   python tools/fetch_osm_vectors.py \
       --bbox 74.8300 32.7046 74.8840 32.7486 \
       --out assets/maps/launchsite.osmpack.json
   ```
2. **A tile pack**, if you have a source whose terms allow it (see above).
3. **Your image overlay**, if you have one, plus its sidecar.
4. **Verify the packs load**, without starting the whole application:
   ```bash
   python -c "import map_basemap, os; \
   [print(f, '->', (lambda p: p.name + ', %d features' % p.feature_count if p else 'FAILED TO LOAD')(map_basemap.load_vector_pack(os.path.join('assets/maps', f)))) \
    for f in os.listdir('assets/maps') if f.endswith('.osmpack.json')]"
   ```
   Every pack must print a feature count. `FAILED TO LOAD` means a corrupt
   or truncated download - fetch it again while you still have a network.
5. **The night before: disconnect the network and start the application.**
   Turn off Wi-Fi and unplug the cable, then:
   ```bash
   python main.py
   ```
   Open **MAP**. You should see your pack drawn, the scale bar, the north
   arrow and - once you enter the ground station position - the range rings.
   The status line must *not* say `OFFLINE`, because nothing should be
   trying to reach a server. If it does, you have an online source selected:
   pick an offline pack from the dropdown, and it will be remembered.
6. **Set the ground station position** in the map window (GS lat / lon,
   then tick *show*) so range and bearing to each vehicle are live. It is
   saved to `map_settings.json`, so do it once.

**Privacy note.** Any online source receives the tile coordinates you are
looking at - the approximate location and zoom of your launch site - along
with your IP address and the application's User-Agent. The offline packs
above send nothing at all, which is the other reason to prepare them.

## KML export for Google Earth

**EXPORT KML** (next to START LOGGING) writes the session's full tracks -
not the thinned drawing data - through a save dialog, defaulting to the same
`logs/` folder and the same `Flight_<team>_<YYYY-MM-DD_HHMMSS>` naming as the
CSV. It works while logging is running. With no fixes recorded it says so and
writes nothing, rather than leaving an empty file that looks like a failed
flight.

Each vehicle gets a Folder containing a `gx:Track` (so Google Earth's time
slider replays the flight, with fsm_state, sats and packet_count available at
the cursor's moment), an extruded `LineString` of the same path, and
Launch / Apogee / Last-known placemarks with a telemetry table each.

Altitude is `nav_alt_m` - GNSS height above mean sea level - with
`altitudeMode absolute`. The barometric altitude is deliberately *not* used:
it is referenced to a fixed 1013.25 hPa sea level with no ground zero-set, so
it carries a constant offset that would put the whole track at the wrong
height. A link that transmits no GNSS altitude produces a `clampToGround`
path, and the document description says so.

Before writing, fixes with no lock and exact 0,0 are dropped, duplicate packet
counts are dropped, and single-sample GPS jumps (default: more than 500 m in
under 1 s, which is 1800 km/h) are dropped. All three counts go into the
document description, so a shortened path is never silent.

### After the flight

```bash
python tools/csv_to_kml.py logs/Flight_2025ASI001_*.csv
```

Converts a CSV the ground station already wrote, offline, through the same
builder and the same filters as the live export - so a post-flight KML is
identical to one made live. `--jump-m` and `--jump-window-s` tune the glitch
filter; `--out-dir` chooses where to write.

## Threading model

| Thread | Owns | Talks to others via |
|--------|------|---------------------|
| `SerialWorker` (QThread) | pyserial handle, RX ring buffer, frame sync, XOR check, auto-reconnect | Qt signals (auto-queued) |
| GUI (main) | all widgets, pyqtgraph plots, QTimer repaint | — |
| `CsvLoggerThread` (QThread) | CSV + errors file handles, periodic flush | `queue.Queue` (non-blocking put) |
| `VoiceCallout` (QThread) | the OS speech engine | one altitude slot + a short state queue, never blocking |
| Map tile workers (`QThreadPool`) | one sqlite connection per MBTiles read | Qt signals; network tiles are asynchronous on the GUI thread via `QNetworkAccessManager` |

Key invariant: **packet arrival rate and repaint rate are decoupled.** The
`packet_received` slot only appends numbers to lists; a 15 Hz `QTimer` does all
the drawing. A burst of 500 packets therefore costs the same number of repaints
as a single packet, which is why the UI never freezes.

The map obeys the same invariant: packet intake is one append, and the canvas
repaints on its own timer at 5 Hz regardless of the packet rate.

Files: `main.py` (entry point), `serial_worker.py` (ingestion thread),
`telemetry_packet.py` (dataclass + parser + checksum), `csv_logger.py` (logging
thread), `dashboard_ui.py` (window and widgets), `packet_sim.py` (test source),
`track_store.py` (the session's fixes, shared by the map and the KML),
`map_window.py` (slippy map), `kml_export.py` (KML builder),
`tools/fetch_tiles.py` and `tools/csv_to_kml.py`.

## Flight firmware (Teensy 4.1)

| Sketch | What it is |
|---|---|
| `V1Rocket/V1Rocket.ino` | The current rocket firmware: drogue solenoid only. |
| `FC/FC.ino` | The earlier version, with drogue and main solenoids. |
| `FC/FC_basic.ino` | A cut-down version without LoRa or resume after a reset. |
| `FC/solenoid_test/` | Bench test for the solenoid wiring only. |

The XBee addresses are at the top of each sketch. **Check them against the
radios (`SH` and `SL` in XCTU) before flying: the sketches do not agree.**
Wiring and power notes are in `docs/Rocket_Wiring_and_Radio_Notes.md`.

## Tests

```bash
pip install pytest
python -m pytest tools/ -v
```
