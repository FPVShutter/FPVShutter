# FPVShutter - Camera Record Control and OSD Telemetry through Betaflight.

<div style="text-align: center;">
  [![Latest Pre-Release](https://github.com/FPVShutter/FPVShutter/actions/workflows/pre-release.yml/badge.svg?branch=V2.5)](https://github.com/FPVShutter/FPVShutter/actions/workflows/pre-release.yml) [![Latest Release](https://github.com/FPVShutter/FPVShutter/actions/workflows/release.yml/badge.svg)](https://github.com/FPVShutter/FPVShutter/actions/workflows/release.yml) [![Website Build](https://github.com/FPVShutter/FPVShutter/actions/workflows/pages/pages-build-deployment/badge.svg)](https://github.com/FPVShutter/FPVShutter/actions/workflows/pages/pages-build-deployment)
</div>

---

Open-source CamLink alternative based on [shutterlink](https://github.com/rover1312/shutterlink): an ESP32-C3 BLE bridge that turns a radio
switch (or your arming switch!) into record control for **DJI Osmo Nano**,
**DJI Osmo Action 2**, **DJI Osmo Action 4 / 5 Pro / 6** and **GoPro HERO8+** cameras, and pushes live camera telemetry into the
Betaflight OSD - with a built-in **Web UI**.

> **Requires a Betaflight build with Custom Message OSD elements**
> (`MSP2_SET_TEXT` 0x3007, custom message types 7-10). Betaflight 4.x and
> 4.5 are **not** supported.
>
> **Not affiliated with or endorsed by DJI, GoPro or itsFPV.**
> All protocols based on public documentation / community reverse-engineering.

--- 

# CAMERA SUPPORT
Upstream Shutterlink supports DJI and GoPro, so does my fork. The DJI side has three
backends on one shared BLE transport. The Osmo Nano and Action 2 speak DUML but report
their telemetry differently. The Action 4 and newer speak DJI's official remote
protocol (the "DJI R SDK" protocol from DJI's Osmo GPS Controller demo) instead:

| Camera | Backend | Record control | Telemetry | Status |
|---|---|---|---|---|
| DJI Osmo Nano | `dji_nano_camera` | yes | battery %, rec state, elapsed / remaining time (camera pushes it), mode / resolution / fps (queried) | **Tested on hardware** |
| DJI Osmo Action 2 | `dji_action_camera` | yes | battery %, rec state, elapsed / remaining time (polled from the camera) | **Tested on hardware** |
| DJI Osmo Action 4 | `dji_rsdk_camera` | yes | battery %, rec state, elapsed / remaining time, SD free space, mode / resolution / fps (camera pushes it) | **Tested on hardware** |
| DJI Osmo 360 | `dji_rsdk_camera` | yes | battery %, rec state, elapsed / remaining time, SD free space, mode / resolution / fps (camera pushes it) | **Tested on hardware** |
| DJI Osmo Action 5 Pro / 6 | `dji_rsdk_camera` | expected (same protocol as the Action 4) | expected | Not tested |
| DJI Osmo Action 3 | `dji_action_camera` | possibly | unknown | Not tested |
| GoPro HERO8-13 | `gopro_camera` | yes | battery %, encoding state | Upstream |

Pairing and the record command are the same on the Nano and the Action 2. The
difference is telemetry: the Action 2 only answers *queries* (status, battery,
remaining time) and needs a once-a-second heartbeat, where the Nano pushes everything
by itself. The Action 2 backend was built from what two other open-source Action 2
projects found (see Credits), then checked on a borrowed Action 2: pairing, start/stop,
record state, battery, remaining time, and reconnecting after the camera is power
cycled all work.

The Action 4 backend follows DJI's published protocol docs and was checked on a real
Action 4 (firmware 03.04.80.15): pairing with on-screen approval, model detection,
start/stop, the 2 Hz status push (recording state, the camera's own record time,
remaining time, battery) and reconnecting after a power cycle all work. DJI documents
the same protocol for the Action 5 Pro, Action 6, so they should work
too, but nobody has tried them yet. Pick **Osmo Action 4/5/6** in the camera picker for
these; the Action 2 picker won't work with them.

Bringing up another Action model? Set `DJI_ACTION_FRAME_DISCOVERY` (Action 2 / DUML) or
`DJI_RSDK_FRAME_DISCOVERY` (Action 4+) to 1 in `config.h` and the firmware logs every new
kind of camera message once to the USB serial monitor.
One test session's log is usually enough to see what that camera sends.

## Features

- **RC-switch record control** - start/stop recording from *any* AUX channel,
  read straight from Betaflight via MSP. Channel, threshold and debounce are
  configurable from the Web UI - no recompiling.

- **Record-on-arm** - optional auto-start when the FC arms, with optional
  stop-on-disarm. Replaces the record switch while on (the two never both apply). Toggle it in the Web UI.

- **Modular OSD telemetry on all 4 Custom Messages** - build each slot from
  an optional label plus up to four elements (camera state, record time,
  battery, link, FC voltage, arm state, and on cameras that report them
  mode / resolution / fps / stabilisation / card space / overheat), with a
  preview that updates as you edit. Pushed with `MSP2_SET_TEXT` (MSP v2,
  `0x3007`). See [OSD elements](#osd-elements).

- **Four camera backends** - DJI Osmo Nano and DJI Osmo Action 2 (DUML over
  BLE), DJI Osmo Action 4 / 5 Pro / 6 (DJI's official R SDK protocol over BLE)
  and GoPro HERO8 through HERO13 (official Open GoPro BLE API), switchable at
  runtime.

- **RF-friendly radio options** - a master switch that keeps the Wi-Fi AP off
  entirely, and a Low / Medium / High Bluetooth power setting, for builds where
  the board sits right next to an ELRS receiver.

- **Saved-camera registry + discovery scanning** - scan for nearby cameras
  from the Web UI, **Pair & Save** the one that's yours (up to 4 saved), and
  the ESP32 auto-reconnects to it forever after - no ghost devices, nothing
  is written to flash without your explicit consent.

- **Wi-Fi power switch** - assign a spare AUX channel to toggle the Web-UI
  hotspot on/off in flight (saves ~60-100 mA; the BLE camera link keeps
  running).

- **Robust BLE link** - auto-reconnect, keep-alive, non-blocking state
  machine. Camera commands are absolute start/stop (never toggles), so
  retries after reconnects are always safe.
  
- **Built-in Web UI** - connect to the ESP32's Wi-Fi network and 
  browse to `http://192.168.4.1` for the dashboard: live status, manual
  REC/STOP buttons, all configuration, OTA firmware updates, dark & light
  mode. Built with Tailwind CSS and served gzipped (~22 KB of flash).

- **Web Serial Configurator** - a GitHub Pages-hosted page (`docs/`) that
  talks straight to the board over USB (no Wi-Fi needed) for bench setup and
  debugging: live status, all the same configuration forms as the Web UI, 
  unrestricted MSP passthrough, OSD live preview, OTA firmware flashing
  (works through Betaflight passthrough too — no unplugging required), 
  and a raw serial log panel.

- **Persistent settings** - everything you configure lives in NVS flash.

- **Status LED patterns** - know your link state at a glance on the bench.

- **Modular firmware** - `msp_protocol` (FC side), `fc_status` (arming),
  `dji_nano_camera` / `dji_action_camera` / `dji_rsdk_camera` on a shared
  `dji_duml_transport`,
  `gopro_camera` (camera side), `camera_manager` (dispatch),
  `cam_registry` + `scan_results` (pairing), `recorder` (decision engine),
  `osd_slots` (OSD), `wifiswitch` (AP power), `api_core` + `json_scan`
  (shared config-surface logic), `web_server` + `web_assets` (Wi-Fi
  transport + UI), `serial_config` (USB Web Serial transport).

---

## How It Works

```
 +-----------+  RC frames   +------------------+ MSP (UART) +---------------+
 | Radio TX  | -----------> | Flight Controller| <--------> |   ESP32-C3    |
 +-----------+              |   (Betaflight)   |  Serial1   | (FPVShutter)  |
                            +------------------+            +-------+-------+
                                     ^                              | BLE
                                     |                              +-> DJI DUML
                          HD OSD custom                             +-> GoPro Open
                          messages 1-4 <-- telemetry --+                BLE API
                                                                       |
                 phone/PC  <-- Wi-Fi AP + captive portal --------------+
                                  (Web UI)
                 bench PC  <-- USB Web Serial (docs/ configurator) ---+
```

1. **Switch / arm to ESP32:** polls `MSP_RC` every 200 ms; watches your
   configured AUX channel (debounced, configurable threshold). Polls
   `MSP_STATUS` + `MSP_BOXIDS` for arming state.

2. **ESP32 to Camera:** desired-recording = record-on-arm ? armed : switch
   ON. The two triggers are exclusive: with record-on-arm on, the switch
   channel is ignored. On transitions it sends the camera's absolute start/stop command
   over BLE. Manual buttons in the Web UI (or configurator) do the same.

3. **Camera to OSD:** up to four independent strings pushed on change (checked
   every 500 ms) into Betaflight Custom Messages 1-4 via `MSP2_SET_TEXT`. Each
   string is a label plus up to four [OSD elements](#osd-elements).

4. **Web UI:** the ESP32 runs a SoftAP (default SSID `FPVShutter`, password
   `fpvshutter`). Browse to `http://192.168.4.1`.

5. **configurator:** the same configuration surface is also reachable over
   USB from `docs/index.html` (see "Web Serial configurator" below) — useful
   on the bench without joining the ESP32's Wi-Fi network, and for reading
   MSP without the Wi-Fi API's read-only restriction.
---

## Hardware Requirements

| Item | Notes |
|---|---|
| **ESP32-C3** board | DevKitM-1 / "Super Mini" class. BLE 5.0, NimBLE stack. |
| **Flight controller** | Betaflight with Custom Message OSD elements + one free UART. |
| **Camera** | DJI Osmo Nano, DJI Osmo Action 2, DJI Osmo Action 4 (5 Pro / 6 untested) **or** GoPro HERO8/9/10/11/12/13. |
| Wiring | 4 wires: 5 V, GND, FC TX, FC RX. |

> **ESP32-C3 "Super Mini" / native-USB boards:** these have no separate
> USB-UART bridge chip — the chip's native USB peripheral is used directly.
> `platformio.ini` must set `-D ARDUINO_USB_MODE=1` and
> `-D ARDUINO_USB_CDC_ON_BOOT=1` in `build_flags` (already set in this
> repo's `platformio.ini`), or Arduino's `Serial` object binds to the
> disconnected UART0 peripheral instead of the native USB-CDC your monitor
> is actually attached to. Symptom if this is ever missing: `DBG()` output
> still appears in the serial monitor fine (it's routed via the IDF console
> over USB-Serial-JTAG regardless), but anything you *type* into the
> monitor is silently lost — `Serial.read()` never sees it, even at the
> byte level. This affects both the plain debug console and Web Serial.

---

## Step-by-Step Setup Guide

### Step 1 - Wire the ESP32 to the flight controller

Four wires between the ESP32-C3 and a free UART on your FC:

| ESP32-C3 | Flight Controller | Notes |
|---|---|---|
| **GPIO5** (RX) | UART **TX** | FC transmits → ESP32 receives |
| **GPIO4** (TX) | UART **RX** | ESP32 transmits → FC receives |
| **5 V** | 5 V | Or power the ESP32 from its own USB while bench-testing |
| **GND** | GND | Common ground is mandatory |

> TX goes to RX on both ends - it's a crossover, not pin-to-pin. Double-check
> 5 V tolerance: most ESP32-C3 dev boards accept 5 V on the VIN/5V pin only.

The on-board status LED (GPIO8 on most C3 boards) blinks the link state:

| Pattern | Meaning |
|---|---|
| Slow blink (1 s) | Disconnected / scanning |
| Fast blink (200 ms) | Connecting / authenticating |
| Solid | Connected, camera standby |
| Medium blink (500 ms) | Recording desired |

### Step 2 - Configure Betaflight

1. **Give the ESP32's UART an MSP port (115200 baud).** How depends on your
   Betaflight version:
   - **2025.12 / 2026.6:** Ports tab → enable **MSP** on the UART wired to
     the ESP32, leave everything else off for that port.
   - **2026.12+ (MSP API 1.49):** ⚠️ **extra step.** The Ports tab is now an
     overview only and generic MSP ports can only be set in the **CLI**:

     ```
     set msp_2_uart = UART3
     set msp_2_baud = 115200
     save
     ```

     Use the UART you wired, not necessarily UART3. Use `msp_2` (or `msp_3`)
     because `msp_1` is normally the USB port. Check the result with
     `peripherals`. The Configurator's Ports tab won't show it as MSP, and
     that's expected.

     **Upgrading to 2026.12 resets all serial port assignments**, so existing
     FPVShutter installs stop talking to the FC until you redo this. The
     device's web UI (FC tab) shows these steps when it gets no MSP replies.

2. **OSD tab:** place **Custom Message 1-4** elements wherever you want them
   on your screen - position comes from Betaflight, *content* is pushed live
   by FPVShutter.

3. Assign an AUX channel (on your radio's mixes tab) as your record switch if
   you want switch control. You don't need to create a Betaflight *mode* for
   it - FPVShutter reads the raw RC channels.

> Remember: your Betaflight build must support **Custom Message OSD
> elements** (`MSP2_SET_TEXT`). Stock 4.x / 4.5 does not.

### Step 3 - Build & flash the firmware

```bash
# 1. Clone
git clone https://github.com/FPVShutter/FPVShutter.git
cd FPVShutter

# 2. Build
pio run

# 3. Flash (hold BOOT on some C3 boards if upload doesn't start)
pio run -t upload

# 4. Watch it work
pio device monitor -b 115200
```

Dependencies (handled by PlatformIO): `h2zero/NimBLE-Arduino @ 2.4.0` (pinned; 2.5.0 changed how early disconnects are reported).
Partition table switched to `min_spiffs.csv` (BLE + Wi-Fi + web UI need the
bigger app slot). `ARDUINO_USB_MODE` / `ARDUINO_USB_CDC_ON_BOOT` build flags
are required for native-USB C3 boards — see the Hardware Requirements note
above.

#### Editing the Web UI or the docs styling

The Web UI and the docs site are styled with [Tailwind CSS](https://tailwindcss.com)
v4, which compiles only the utilities the pages actually use. Sources live in
`web/`; `src/web_assets.h` and `docs/assets/site.css` are **generated** and
committed, so a plain `pio run` never needs Node.

```bash
npm install          # once: Tailwind CLI
npm run build:web    # rebuild src/web_assets.h + docs/assets/site.css
npm run watch:docs   # optional: live-rebuild docs CSS while editing docs/*.html
```

Edit `web/webui.html` / `web/webui.css` for the device UI, `docs/*.html` /
`web/docs.css` for the site, then run `npm run build:web` and commit the
generated files alongside your change. The build inlines `docs/osd-format.js`
into the Web UI, so the OSD formatter has a single JavaScript source.

### Step 4 - Connect to the Web UI

1. Power the ESP32 (FC 5 V or USB).

2. On your phone or PC, join the Wi-Fi network **`FPVShutter`**
   (password: **`fpvshutter`**).

3. Open a browser and go to **`http://192.168.4.1`** (type the `http://`).

   > **Android 17: `ERR_LOCAL_NETWORK_PERMISSION_MISSING`?** Android is
   > blocking your browser from local devices. Go to **Settings > Apps >
   > Chrome > Permissions > Nearby devices > Allow**, then force stop and
   > reopen Chrome. Other browsers may need the same permission.

4. You land on the **Dashboard** with live status cards.

### Step 5 - Pair your camera

1. Power the camera on and put it within a few metres of the ESP32.

2. In the Web UI open the **Camera** tab.

3. Pick your camera model (**Osmo Nano**, **Osmo Action 2**, **Osmo Action
   4/5/6** or **GoPro HERO8+**), then tap **Scan for Cameras**. A one-shot
   5-second BLE scan lists nearby cameras, strongest signal first. The model you
   pick decides which backend drives the camera, so choose the right one. DJI
   cameras look alike over Bluetooth, so the scan can't tell them apart.
   - Camera not in the list? Tap **"Camera not listed? Show all nearby
     devices"** and pick yours by signal strength (hold it within 1 m -
     the strongest RSSI is usually yours).

4. Tap **Pair & Save** on your camera. This is the only moment anything is
   written to flash - devices the radio merely *sees* are never persisted.

5. Watch the camera screen:
   - **GoPro:** the first ever connection asks for a **one-time approval
     tap** on the camera's own screen. After that, reconnection is silent.
   - **DJI:** an approve prompt may appear once - tap approve.

6. The LED goes solid and the Dashboard shows the camera model + battery.
   From now on the ESP32 reconnects to this camera automatically, no scan
   needed.

Up to **4 cameras** can be saved; switch the active one (or remove entries)
from the **Saved cameras** card in the same tab.

### Step 6 - Configure the record switch

1. Open the **Controls** tab.

2. Pick your **switch channel** (CH5-16 / AUX1-12), the **ON threshold**
   (default 1500 us) and **debounce** (default 300 ms) - hit **Save switch
   settings**.

3. Optional: enable **Record on arm** (+ **Stop on disarm**) so recording
   follows the arming state instead of a switch. The switch channel is
   ignored while this is on.

4. Flip the switch and watch the Dashboard: the record-switch card should
   flip from IDLE to ON, and the camera starts/stops recording.

### Step 7 - (Optional) Fine-tune OSD & Wi-Fi

- **OSD tab:** build Custom Messages 1-4 from a label plus up to four
  [OSD elements](#osd-elements) each. The preview updates as you edit, and can
  use sample states (recording, standby, overheating, camera off) instead of
  live data.

- **Controls tab:** change the Wi-Fi SSID/password, or assign a spare AUX
  channel as a **Wi-Fi radio switch** - flip it low in flight and the hotspot
  powers down to save ~60-100 mA (BLE camera control keeps running; while the
  AP is enabled it always boots ON so you can't lock yourself out).

- **Wi-Fi access point enabled** (Controls tab): the master switch. Turn it off
  and the Wi-Fi radio never starts, not even at boot, and the AUX switch can't
  bring it back. The Web UI disconnects straight away. To turn Wi-Fi back on,
  use the [Web Serial Configurator](#web-serial-configurator) over USB or
  Betaflight passthrough.

- **Bluetooth power** (Controls tab): Low (~-9 dBm) / Medium (\~0 dBm) / High
  (\~+9 dBm, default). Lower it if your ELRS receiver loses range with this
  board mounted close to it. It applies immediately, with no reconnect.

- **Wireless Configurator** (Controls tab, **prototype**, off by default):
  connects the Betaflight app to your FC over Bluetooth through this board,
  for FCs with no Bluetooth or where you had to turn it off.
  1. Turn it on and tap **Restart to turn it on**.
  2. In the Betaflight app, pick Bluetooth and choose **`FPVShutter XXXX`**.

  While the app is connected, the record switch, record-on-arm and OSD text are
  paused. It only appears once the FC reports it is disarmed, and arming
  disconnects the app. **There is no password**, so anyone nearby can connect
  while it's on: turn it off when you're done. It uses the MSP UART rather than
  USB, so it can't flash Betaflight and blackbox downloads are slow. If the app
  drops out while in the CLI, power cycle the quad to leave the CLI.

Done - go fly.

---

## Web UI Guide

Connect a phone/PC to the FPVShutter Wi-Fi network, then browse to
`http://192.168.4.1`. Five tabs along the top:

| Tab | What you can do |
|---|---|
| **Dashboard** | Live link/camera/FC status, big START / STOP buttons, live preview of the four OSD strings, camera battery, record-switch value, FC battery & arm state, heap/uptime. |
| **Controls** | Record switch channel (CH5-16/AUX), ON threshold, debounce, **record-on-arm + stop-on-disarm toggles**, **Wi-Fi AP master switch**, Wi-Fi AP credentials, Wi-Fi radio switch channel, **Bluetooth power**. |
| **Camera** | Active connection status, saved-camera registry (select/remove, up to 4), camera model picker (Nano / Action 2 / Action 4/5/6 / GoPro), discovery scan with **Pair & Save**, "show all nearby devices" fallback. |
| **OSD** | Build Custom Messages 1-4 from a label + up to four elements, with a client-side preview (live data or sample states) that updates before you save. |
| **FC / System** | Betaflight identity (API/firmware/board), battery, arm state, read-only **MSP console** (passthrough to your FC), free heap/uptime/firmware version, reboot, **OTA firmware update** (.bin upload). |

### Navigating the Camera tab (pairing in detail)

The Camera tab has three cards:

1. **Active connection** - which camera is connected right now, its model,
   battery and link state.

2. **Saved cameras** - your NVS registry (max 4). Tap an entry to make it
   active and connect immediately; remove entries you no longer use.

3. **Discover new camera** - the pairing workflow:
   - Pick the camera model, then press **Scan for Cameras** (5-second one-shot
     window, results sorted by signal strength). Results are tagged with the
     model you scanned for, and that's the backend they'll be saved with.
   - Tap **Pair & Save** on your device. The ESP32 saves it to flash,
     selects it and connects immediately.
   - Nothing ever auto-connects except the *saved, active* camera - a
     camera that merely appears in a scan is never persisted.
   - If your camera doesn't match the auto-detection filters, use the
     **Show all nearby devices** link and identify it by RSSI.

First-connection approvals happen on the **camera's own screen** (one tap
for GoPro, sometimes one for DJI) - after that, reconnection is silent.

The UI is a single-page app embedded in the firmware, stored gzipped in
PROGMEM (~22 KB). Flat, solid surfaces keep it smooth on low-end phones; it
follows your phone's light/dark setting and remembers the theme toggle.

### Can it configure Betaflight from the Web UI?

A full Configurator port is not realistic on an ESP32-C3 (the real
Configurator is a multi-megabyte desktop-class app and needs a serial/WebSocket
bridge). But the firmware already speaks MSP in both directions over the FC
UART, so a lightweight config panel - reading/writing selected settings via
MSP passthrough (think "Betaflight Lua scripts in a browser") - is absolutely
feasible as a future subtab. The FC/System tab's MSP console already
demonstrates live MSP data flowing from your FC (read-only allowlist today).

### Updating firmware over Wi-Fi (OTA)

FC / System tab → **Firmware Update (OTA)**: upload a `.bin` from a GitHub
Release and the ESP32 flashes it and reboots automatically. Don't close the
page or power off mid-upload; if it fails, re-flash over USB.

---

## Web Serial Configurator

`docs/` (served as GitHub Pages, e.g. `https://fpvshutter.github.io/FPVShutter/`)
is a standalone page that talks to the ESP32 directly over USB using the
browser's [Web Serial API](https://developer.mozilla.org/en-US/docs/Web/API/Web_Serial_API) —
no Wi-Fi network required. Useful for bench setup, and it shares a raw
`DBG()` log panel you don't get from the SoftAP Web UI.

**Requirements:** a desktop browser that supports the Web Serial API (Chrome/Edge v89+, Opera v75+, Firefox v151+) and
a secure context — `https://` (GitHub Pages is fine) or `http://localhost`.
Web Serial does **not** work opened as a `file://` URL. For local testing,
serve the folder (`python3 -m http.server` from `docs/`, then visit
`http://localhost:8000`).

**Protocol:** `serial_config.cpp` implements a line-delimited JSON protocol
over the same USB port used for flashing and `DBG()` output (`Serial`,
115200 baud). `DBG()` lines never start with `{`, so the console filters on
that to tell protocol replies from debug noise — both share the port with
no conflict.

| Host → device | Purpose |
|---|---|
| `{"path":"ping"}` | Liveness check — replies with device name + firmware version + which port answered (`"via":"usb"` or `"fc-uart"`) |
| `{"path":"status"}` | Same status payload as `GET /api/status` |
| `{"path":"settings", ...}` | Same fields as `POST /api/settings` |
| `{"path":"camera", ...}` | Same fields as `POST /api/camera` |
| `{"path":"command","cmd":"start"\|"stop"\|"reboot"}` | Same as `POST /api/command` |
| `{"path":"msp","cmd":<u8>}` | MSP passthrough — **unrestricted** here (unlike `/api/msp`'s read-only allowlist), since this channel requires a physical USB cable, a much higher trust bar than the Wi-Fi AP. Only works over the direct USB port — see below |
| `{"path":"ota","action":"begin","size":<u32, optional>}` | Start a firmware update — see "Flashing firmware over Web Serial" below |
| `{"path":"ota","action":"chunk","data":"<base64>"}` | Write one chunk (≤ `OTA_CHUNK_MAX_BYTES` raw bytes, base64-encoded) |
| `{"path":"ota","action":"end"}` | Finalize and reboot into the new firmware |
| `{"path":"ota","action":"abort"}` | Cancel an in-progress update, leaving the currently-running firmware untouched |

Only one request is in flight at a time — send a command and wait for the
next `{`-prefixed reply line before sending another. `/api/scan` is
intentionally out of scope for this transport (scan results are already
embedded in the status response).

### Betaflight passthrough

Once the ESP32-C3 is installed in the quad, its own USB-C port is often
buried or hard to reach. Since the C3 is already wired to a free FC UART for
MSP (see Step 1), the same web-serial protocol also listens on that UART
(`Serial1`), reachable through **Betaflight's serial passthrough** feature
via the FC's own, more accessible USB port.

**One click, no Betaflight Configurator needed:** the configurator
(`docs/`) handles this. Expand **"C3 not reachable over USB? Connect
via Betaflight passthrough instead"**, enter the **FC UART number** wired to
the C3 (as printed on the Ports tab, e.g. `3` for UART3 — not a zero-based
index, the page converts that for you) and the baud rate (matches
`FC_UART_BAUD` in `config.h`, 115200 by default), then hit **Connect via FC
passthrough**. Behind the scenes the page:

1. Opens the FC's own USB serial port directly via Web Serial.
2. Sends `#` to force a live MSP connection into CLI mode (harmless if it's
   already there — Betaflight just reprints the prompt), the same nudge
   Betaflight Configurator's own CLI tab uses.
3. Sends `serial` and reads the reply to work out which argument style
   `serialpassthrough` wants on *this* firmware — see the version note
   below, this changed recently and the console no longer guesses.
4. Sends `serialpassthrough <target> <baud>` with whatever it just
   determined `<target>` to be, and watches for the FC's own
   `Forwarding, power cycle to exit.` confirmation (or an `Invalid port`
   error, which it surfaces instead of pressing on blind). Betaflight
   bridges its USB connection straight through to that UART and **stops
   flying** — this is bench-only, disarmed, never in the air.
5. Keeps using that *same* already-open connection as the FPVShutter JSON
   channel from that point on — no second app, no picking a different COM
   port, no reconnecting.

This is the same trick [ExpressLRS's own flashing tool](https://github.com/ExpressLRS/ExpressLRS)
uses to reach a receiver wired to an FC UART (`BFinitPassthrough.py`): plain
CLI automation, not a special binary MSP command. A `{"path":"ping"}` reply
with `"via":"fc-uart"` (shown in the console log right after connecting)
confirms you're actually talking to the C3 through the bridge and not, say,
a stale MSP session that never switched over.

> **`serialpassthrough` argument syntax varies by Betaflight version** —
> confirmed against real hardware, not just docs:
> - **2025.12 and below:** a zero-based numeric port id, e.g. `serialpassthrough 2
>   115200` for UART3. The `serial` command's own listing was numeric-only
>   too.
> - **2026.06:** `serial` now names each port (`serial UART4 1 115200 …`)
>   and `serialpassthrough` takes that same name directly —
>   `serialpassthrough UART4 115200`. A bare numeric id now fails with
>   `Invalid port1`.
> - **2026.12+:** `serial` with no arguments prints each port claim as a
>   `set` command (`set msp_2_uart = UART3`). `serialpassthrough UART3
>   115200` works the same as before.
>
> The configurator runs `serial` itself first and reads which style this
> firmware actually prints, rather than assuming one — see
> `resolvePassthroughTarget()` in `docs/app.js` if you're debugging this by
> hand.

Caveats while passthrough is open: the FC isn't running its own
firmware, so the ESP32 loses live FC telemetry (arm state, RC-switch
polling, OSD pushes) until you **power-cycle the FC** — passthrough doesn't
end on its own, and a normal reboot/reconnect isn't enough — and
`{"path":"msp",...}` on this channel always replies with an error, since
there's no independent live FC left on the wire to bounce the MSP request
off. Use the direct USB cable for MSP passthrough; use the
FC-UART/passthrough route for everything else, including firmware updates
(`ping`/`status`/`settings`/`camera`/`command`/`ota`).

The logic behind both transports lives once, in `api_core.cpp` — `web_server.cpp`'s
HTTP handlers and `serial_config.cpp`'s dispatcher are both thin wrappers
around the same `apiBuildStatusJson()` / `apiApplySettings()` /
`apiApplyCamera()` / `apiApplyCommand()` functions, so the two can't drift
out of sync with each other.

### **Why do we need to specify a UART?**
We can't guess which UART to use for the MSP Passthrough like ELRS Can for Receiver
flashing, as depending on your quad setup and features the Flight Controller has you
can have more than one MSP connection enabled on more than one UART. 

You'll usually only ever have one ELRS Receiver connected to a UART, which is then set to SerialRx 
in the ports tab, so ELRS Configurator can look at `serial` and go "That one has SerialRx enabled, 
we'll use passthrough for that UART".

*But we can't,* as your VTX may communicate over MSP (HDZero Freestyle V2, for example), 
if your FC has bluetooth on board, that uses MSP to connect to the Betaflight App/Speedybee App, 
and of course, the C3 is using MSP as well. 

### Flashing firmware over Web Serial (no unplugging required)

The configurator's **Firmware update** card flashes a new `firmware.bin`
straight over whichever serial connection is already open — the direct USB
cable, *or* a live Betaflight passthrough session. That second option is
the interesting one: once the C3 is installed in the quad, you can update
its firmware through the FC's own USB port, without ever unplugging the C3
or pulling it off the frame — the same idea
[ExpressLRS's own configurator](https://github.com/ExpressLRS/ExpressLRS)
uses to reflash a receiver wired to an FC UART.

This is  an application-level update using the same [`Update.h`](https://docs.espressif.com/projects/arduino-esp32/en/latest/api/update.html)
mechanism the Wi-Fi Web UI's OTA upload already uses, writing into the
board's spare OTA partition (`min_spiffs.csv` gives it two). Pick a `.bin`
built with `pio run`, hit **Flash firmware**, and the console drives
`{"path":"ota",...}` begin/chunk/end over the line protocol above — one
`OTA_CHUNK_MAX_BYTES`-sized, base64-encoded chunk per request/reply round
trip, same serialized command queue as every other bench command. The
device only switches over to the new image once the write verifies clean
(`Update.end(true)`), so a failed transfer or a cancel just leaves the
currently-running firmware in place.

What happens after a successful flash differs by connection: over the
direct USB cable, the reboot is a USB re-enumeration, so reconnect once 
the board reappears on your PC. 

Over an FC passthrough session, only the C3 reboots — the FC's USB connection
to your PC stays active — so the configurator starts getting replies again on its
own once the new firmware's `setup()` runs.

Since this is the C3's *own* update mechanism, it has to already be running
FPVShutter firmware that includes the `ota` serial command before you can
use it this way — flash the first build via the normal USB/PlatformIO
workflow (Step 1), and every build after that can go over the air, on the
bench or through the FC.

---

## Camera Support Notes

### DJI Osmo Nano / Osmo Action 2 (DUML over BLE)

Service `0xFFF0`; DUML frames written without response to `0xFFF5`,
notifications on `0xFFF4`. App-level pairing (`0x07/0x45`), not OS bonding -
approve prompts on the camera screen when they appear. Shared by both DJI
backends (`dji_duml_transport.cpp`).

```
[0x55][len_lo][(ver<<2|len_hi)][crc8][sender][receiver]
[msg_id BE][flags][cmdSet][cmdId][payload...][crc16 LE]
```

Record = cmdSet `0x02`, cmdId `0x02`, app `0x02` -> camera `0x01`, payload
`0x01` start / `0x00` stop (same on both models).

Telemetry differs per model:

| | Osmo Nano (pushed) | Osmo Action 2 (polled) |
|---|---|---|
| Recording state | `02/80` push, `pData[11]` bit `0x80` | `02/70` query every 500 ms, reply `pData[12]`: `01` idle, `41` starting, `81` recording, `C1` saving |
| Battery % | `0D/02` push, `pData[31]` | `0D/02` query to `0x05` every 5 s, reply `pData[32]` |
| Remaining time (standby) | `02/80` push, `pData[28:29]` | `02/71` SD-card-info query every 3 s, reply `pData[25:28]` (seconds; `02/80` is neither pushed nor answered) |
| Elapsed time (recording) | counted locally | counted locally |
| Resolution / fps | `02/19` query every 3 s in standby (see below) | not yet (the same query may work) |
| Camera mode | `02/80` + `02/19` + `02/6D` (see below) | - |

Camera mode on the Nano comes from three sources, because no single message tells all the modes apart:

| OSD shows | How it's recognised |
|---|---|
| `VIDEO` | `02/19` last byte `00` |
| `SLOMO` | `02/19` last byte `04` and fps above 60 (1080p 120/240, 2.7K 120, 4K 120) |
| `TLAPSE` | `02/19` last byte `04`, and `02/6D` answers with data, mode `04` (the `02/80` push calls timelapse "photo", so this is checked first) |
| `HLAPSE` | `02/19` last byte `04`, and `02/6D` answers with data, mode `0B` (the speed Auto / ×5 / ×10 / ×15 / ×30 follows it) |
| `NIGHT` | `02/19` last byte `04`, and `02/6D` only sends its short ack (SuperNight is capped at 30 fps) |
| `PHOTO` | `02/80` push, `pData[15]` = `00` |

`02/19` (Video Format Get) and `02/6D` (Video Record Mode Get) are sent from app `0x02`
to camera `0x01` with flags `0x20` and an empty payload. The camera answers with a
short ack (payload `01`) and then the data. `02/19`'s data is
`00 | resolution | fps index | 00 00 | 00 or 04`, using the same resolution / fps
numbers as DJI's R SDK status push (e.g. `10 06` = 4K 16:9 60 fps, `5F 05` = 2.7K 4:3
50 fps). It's polled every `DJI_NANO_FORMAT_POLL_MS` (3 s) in standby, and `02/6D` is
only added while a 30 fps special mode is active. Neither is polled while recording,
since the format can't change mid-clip.

Keeping the link alive also differs. The Nano's constant pushes are enough to
prove it's connected. The Action 2 only speaks when spoken to, so its backend sends
DJI's remote heartbeat (`00/2B` `{01 01}` to `0xF0`, plus an empty `00/00` to `0x28`)
every second. If the camera still goes quiet for 15 s while Bluetooth is up, it first
re-sends the pairing request in place, which the camera answers with "already
paired". Only if that gets no reply within 5 s does it fall back to a full reconnect.

`DJI_ACTION_FRAME_DISCOVERY` and `DJI_NANO_FRAME_DISCOVERY` in `config.h` (both off by
default) log inbound camera messages as hex dumps on the USB serial monitor. Level 1
logs the first frame of every new message type, which is enough for checking or correcting
these offsets on a new model. Level 2 also re-logs a type whenever its bytes change: change
a setting on the camera and the frame that carries it shows up. That's how the Nano's
`02/19` and `02/6D` fields were found. Full captures are in the project notes.

### DJI Osmo Action 4 / 5 Pro / 6 (DJI R SDK over BLE)

Same GATT service as the DUML cameras (`0xFFF0`: write `0xFFF5`, notify `0xFFF4`),
different protocol on top: DJI's official remote protocol, documented in
[dji-sdk/Osmo-GPS-Controller-Demo](https://github.com/dji-sdk/Osmo-GPS-Controller-Demo).
Backend: `dji_rsdk_camera.cpp`, frame layer `dji_rsdk_protocol.cpp`.

```
[0xAA][u16 ver/len][cmdType][enc][res x3][u16 seq][u16 crc16]
[cmdSet][cmdId][payload...][u32 crc32]      (little-endian; both CRCs seeded 0x3AA3)
```

| | Command | Notes |
|---|---|---|
| Connect | `00/19` both ways | We send a request, the camera shows an approve prompt if it doesn't know this ESP32 (`DJI_RSDK_VERIFY_MODE` 1 = always prompt), then sends its own `00/19` with the verdict and its model ID (`FF33` = Action 4) |
| Status | `1D/05` subscribe, then `1D/02` pushed at 2 Hz and on every change | recording state, the camera's own record time, remaining time, SD free MB, battery %, mode / resolution / fps, overheat state |
| Record | `1D/03` | payload `0` = **start**, `1` = stop (the opposite of DUML's `02/02`) |
| Keep-alive | `00/00` version query every 15 s | the 2 Hz pushes keep the link busy anyway |

The Action 4 only answers a full GATT service discovery, not NimBLE's by-UUID lookup,
so this backend lists all services on connect. A camera that rejects pairing isn't
asked again for 60 s. Host tests for the frame layer and a simulated camera run with
`sh tools/rsdk_host_test/run.sh` (needs only `g++`).

### GoPro HERO8+ (Open GoPro BLE)

Official public API: service `0xFEA6`, command characteristic
`b5f90072-aa8d-11e3-9046-0002a5d5c51b`.

- Start:  `03 1A {%230%22shutter%22%3Atrue}`
- Stop:   `03 1B {%230%22shutter%22%3Afalse}`
- Keep-alive every ~3 s: `02 01 42`
- Status registration for battery % + encoding state.

First connection: put the camera into pairing mode and approve the prompt on
its screen once; the ESP32 bonds and reconnects silently afterwards.
HERO5-7 use a different legacy protocol and are not supported.

---

## Configuration

Runtime settings live in NVS and are edited from the Web UI (or bench
console). Compile-time defaults are in `src/config.h`:

| Define | Default | Purpose |
|---|---|---|
| `FC_UART_RX_PIN` / `FC_UART_TX_PIN` | 5 / 4 | UART pins to the FC |
| `DEFAULT_CAMERA_TYPE` | DJI Osmo Nano | Initial camera backend (0 Nano, 1 GoPro, 2 Action 2, 3 Action 4+) |
| `DEFAULT_AUX_CHANNEL_INDEX` | 4 | RC channel used as record switch |
| `DEFAULT_RC_THRESHOLD_US` | 1800 | us above = ON |
| `DEFAULT_RC_DEBOUNCE_MS` | 300 | Switch debounce |
| `DEFAULT_RECORD_ON_ARM` | true | Auto-record on arming |
| `DEFAULT_STOP_ON_DISARM` | true | Stop when FC disarms |
|`DEFAULT_STOP_ON_DISARM_DELAY_MS`| 0 | Configurable Delay (in ms) when disarmed, allowing for a grace period when turtling out of a crash |
| `DEFAULT_SCAN_ALL` | false | Show all BLE advertisers during discovery |
| `DEFAULT_WIFI_SWITCH_CH` | 255 (off) | AUX channel toggling the Wi-Fi AP |
| `DEFAULT_WIFI_AP_ENABLED` | true | Master Wi-Fi AP switch (false = AP never starts) |
| `DEFAULT_BLE_POWER` | High | Bluetooth TX power (Low / Medium / High) |
| `DJI_ACTION_STATUS_POLL_MS` / `DJI_ACTION_BATTERY_POLL_MS` / `DJI_ACTION_REMAIN_POLL_MS` | 500 / 5000 / 3000 | Action 2 telemetry query intervals |
| `DJI_ACTION_FRAME_DISCOVERY` | 0 | Action bench aid: 1 = log each new DUML message type once, 2 = also re-log a type when its bytes change |
| `DJI_NANO_FRAME_DISCOVERY` | 0 | Same for the Osmo Nano |
| `DJI_NANO_FORMAT_POLL_MS` | 3000 | How often the Nano is asked for resolution / fps (`02/19`) in standby |
| `DJI_RSDK_VERIFY_MODE` | 0 | Action 4+ pairing: 0 = camera prompts only if it doesn't know this ESP32, 1 = prompt every connect |
| `DJI_RSDK_FRAME_DISCOVERY` | 0 | Log each new R SDK message type from an Action 4+ once (bench aid) |
| `WIFI_AP_DEFAULT_SSID` / `_PASS` | FPVShutter / fpvshutter | Web UI hotspot |
| `DEFAULT_OSD_SLOT_1..4` | status/time/batt/link | Default Custom Message layouts (classic presets, expanded into elements) |
| `STATUS_LED_PIN` | 8 | Onboard LED |

## Repository Structure

```
FPVShutter/
+-- platformio.ini          # ESP32-C3 build config + NimBLE dependency +
|                            #   native-USB CDC flags
+-- README.md
+-- docs/                   # GitHub Pages Web Serial configurator
|   +-- index.html
|   +-- style.css
|   +-- app.js
+-- .vscode/                # IntelliSense / debug configs (PlatformIO)
+-- src/
    +-- config.h            # Pins, defaults, timings, debug switch
    +-- settings.h/.cpp     # NVS-backed runtime configuration + saved-camera
    |                       #   registry types (ShutterSettings)
    +-- main.cpp            # Non-blocking loop orchestration
    +-- msp_protocol.h/.cpp # MSP v1 parser + MSP v2 SET_TEXT (CRC-DVB-S2)
    +-- fc_status.h/.cpp    # Arm detection, FC battery/identity polling
    +-- camera_common.h     # Shared camera types (backend interface)
    +-- dji_duml_transport.h/.cpp # Shared DJI DUML-over-BLE framing, GATT
    |                       #   connect, pairing, keep-alive, reconnect
    +-- dji_nano_camera.h/.cpp   # Osmo Nano backend (pushed telemetry)
    +-- dji_action_camera.h/.cpp # Osmo Action 2 backend (polled telemetry)
    +-- dji_rsdk_camera.h/.cpp   # Osmo Action 4 / 5 Pro / 6 backend (DJI R SDK)
    +-- dji_rsdk_protocol.h/.cpp # R SDK framing, CRCs, payload helpers
    +-- gopro_camera.h/.cpp # GoPro Open BLE backend
    +-- camera_manager.h/.cpp  # Backend dispatcher (runtime switching,
    |                          # user-initiated scans, reconnect kicks)
    +-- scan_results.h/.cpp    # In-RAM BLE scan results collector (Web UI
    |                          #   "Discovered cameras" card, RSSI-sorted,
    |                          #   TTL eviction, max 10)
    +-- cam_registry.h/.cpp   # Two-tier camera registry: in-RAM discovered
    |                          #   list + NVS "saved" list (Pair & Save only;
    |                          #   kills the ghost-device bug; max 4 saved)
    +-- recorder.h/.cpp     # Switch/arm/manual -> record decision engine
    +-- osd_slots.h/.cpp    # Custom Message 1-4 push loop (MSP2_SET_TEXT)
    +-- osd_format.h/.cpp   # OSD element text formatter (mirrored in docs/osd-format.js)
    +-- configurator_link.h/.cpp # Betaflight app over Bluetooth (prototype)
    +-- wifiswitch.h/.cpp   # AUX-switch power control for the Wi-Fi AP
    +-- json_scan.h/.cpp    # Tiny flat-JSON reader shared by both transports
    +-- api_core.h/.cpp     # Transport-agnostic status/settings/camera/
    |                       #   command logic shared by web_server + serial_config
    +-- web_server.h/.cpp   # SoftAP, captive DNS, REST API, OTA endpoint
    +-- serial_config.h/.cpp # Web Serial bench-config protocol (USB)
    +-- web_assets.h        # GENERATED gzipped Web UI (PROGMEM), from web/
web/
    +-- webui.html          # Web UI source (markup + JS)
    +-- webui.css           # Tailwind entry for the Web UI
    +-- docs.css            # Tailwind entry for the docs site
    +-- theme.css           # Shared colour tokens (dark / light)
tools/
    +-- build_web.mjs       # npm run build:web -> src/web_assets.h + docs/assets/site.css
```

### OSD elements

Each Custom Message is an optional label (up to 6 characters, uppercase) followed
by up to four elements, joined with single spaces. Betaflight allows 16 characters
per message; an element that doesn't fit whole is dropped along with the ones after
it (the editors flag this). All text is uppercase because Betaflight OSD fonts have
icons, not letters, in the lowercase range.

| Id | Element | Example | Nano | Action 2 | Action 4+ | GoPro |
|---|---|---|:-:|:-:|:-:|:-:|
| 1 | Camera state | `REC` / `STBY` / `CAM OFF` | ✓ | ✓ | ✓ | ✓ |
| 2 | Record time | `12:34` (elapsed) / `2H33M` (remaining) | ✓ | ✓ | ✓ | ✓ |
| 3 | Camera battery | `85%` | ✓ | ✓ | ✓ | ✓ |
| 4 | Link state | `READY` / `SCAN` / `OFF` | ✓ | ✓ | ✓ | ✓ |
| 5 | FC voltage | `15.8V` | ✓ | ✓ | ✓ | ✓ |
| 6 | Arm state | `ARMED` / `DISARMED` | ✓ | ✓ | ✓ | ✓ |
| 7 | Camera mode | `VIDEO` / `SLOMO` / `NIGHT` / `TLAPSE` / `HLAPSE` / `PHOTO` | ✓ | | ✓ | |
| 8 | Resolution | `4K` / `2.7K` / `1080P` | ✓ | | ✓ | |
| 9 | Aspect ratio | `16:9` / `4:3` | ✓ | | ✓ | |
| 10 | Frame rate | `60FPS` | ✓ | | ✓ | |
| 11 | Res + fps | `4K60` | ✓ | | ✓ | |
| 12 | Stabilisation | `RS+` / `HS` / `EIS OFF` | | | ✓ | |
| 13 | Card free | `112G` / `850M` | ✓ | ✓ | ✓ | |
| 14 | Overheat alert | `HOT` (blank when normal) | | | ✓ | |

Elements a camera doesn't report show `--` (the editors mark them **n/a**). When a
slot contains Camera state or Link state, the camera-data elements hide while the
camera is disconnected, so a slot reads `CAM OFF` rather than `CAM OFF --% --:--`.
Settings from firmware v2.3 and earlier (one fixed content per slot) are migrated
to the equivalent layout on first boot.

The formatter lives in `src/osd_format.cpp` and is mirrored in JavaScript for the
previews (`docs/osd-format.js`, which `npm run build:web` also inlines into `src/web_assets.h`).
`sh tools/osd_host_test/run.sh` (needs `g++` and `node`) checks all three render
identical text.

### REST API (used by the Web UI)

| Endpoint | Purpose |
|---|---|
| `GET /api/status` | Live telemetry snapshot (JSON) |
| `POST /api/settings` | Update + persist settings. Keys: `camera` (0 Nano, 1 GoPro, 2 Action 2, 3 Action 4+), `auxChannel`, `threshold`, `debounce`, `recordOnArm`, `stopOnDisarm`, `stopOnDisarmDelay`, `scanAll`, `wifiSwitch`, `wifiApEnabled`, `blePower` (0-2), `configuratorLink` (on needs a reboot), `osd0`-`osd3` (comma-separated element ids, e.g. `"1,3,2"`), `lbl0`-`lbl3` (label, max 6 chars), `slot0`-`slot3` (legacy presets 0-6), `ssid`, `pass` |
| `POST /api/camera` | `{"scan":true}` \| `{"pair":{"mac":"MAC","type":0\|1\|2\|3}}` \| `{"select":i}` \| `{"remove":i}` |
| `POST /api/command` | `{"cmd":"start"\|"stop"\|"reboot"}` |
| `POST /api/msp` | Read-only allowlisted MSP passthrough |
| `GET /api/scan` | Current scan results (`ty` = numeric camera type to pair with) |
| `POST /api/ota` / `GET /api/ota/status` | OTA firmware update |

See "Web Serial configurator" above for the USB equivalent of this surface.

## Known Limitations (ESP32-C3)

- Wi-Fi and BLE share one radio; heavy Wi-Fi traffic can slightly delay BLE.
  Normal dashboard usage is no problem.
- GoPro telemetry depth depends on model firmware (battery %, encoding state;
  record timer is counted locally while encoding).
- DJI telemetry is tested on the Osmo Nano, Osmo Action 2 and Osmo Action 4.
  The Action 3, Action 5 Pro, Action 6 and Osmo 360 are untested.
- Native-USB C3 boards ("Super Mini" and similar) require the
  `ARDUINO_USB_MODE` / `ARDUINO_USB_CDC_ON_BOOT` build flags (already set in
  this repo) — see the Hardware Requirements note above.

## Roadmap

- [x] GoPro profile (Open GoPro BLE)
- [x] Parallel info on all four custom messages
- [x] Tailwind Web UI with dark/light mode
- [x] Record-on-arm (+ stop-on-disarm)
- [x] Camera registry with discovery scan + Pair & Save
- [x] OTA firmware update from the Web UI
- [x] Wi-Fi power switch on a spare AUX channel
- [x] Web Serial configurator (GitHub Pages, USB transport)
- [x] OSD live preview in the configurator (renders Custom Messages through the real Betaflight OSD font)
- [x] Modular OSD: label + up to 4 elements per Custom Message, client-side preview in both UIs
- [x] Resolution / fps and camera mode (video, slo-mo, SuperNight, timelapse, hyperlapse, photo) for the Osmo Nano, queried with DUML `02/19` + `02/6D` - tested on hardware
- [ ] Resolution / fps for the Action 2 (try the same `02/19` query)
- [x] Full DJI telemetry parse (battery %, rec time from DUML notifications, Tested with Osmo Nano)
- [x] Separate Osmo Nano / Osmo Action backends on a shared DUML transport
- [x] Osmo Action 2 support (polled status, battery and remaining time, heartbeat, in-place session recovery) - tested on a borrowed Action 2
- [x] Osmo Action 4 support via DJI's official R SDK protocol (pushed status, record time, battery, remaining time, model detection) - tested on an Action 4
- [ ] Osmo Action 4+ Bluetooth wake-from-sleep (DJI's `WKP` advert) for arm-to-record
- [x] Non-blocking BLE connect (NimBLE-Arduino 2.x async connect - no loop stall while a saved camera is off)
- [x] Wi-Fi AP master switch + Bluetooth TX power setting (Web UI + Configurator)
- [x] OTA firmware flashing over Web Serial, including through Betaflight passthrough (app-level chunked upload into the spare OTA partition)
- [ ] Wireless Configurator: Betaflight app over Bluetooth (prototype, needs hardware testing)
- [ ] Lightweight MSP config panel ("configurator-lite" subtab)
- [ ] Profiles , Camera configuration.

## Credits & References

- [yigitkonur/lib-osmo-ble](https://github.com/yigitkonur/lib-osmo-ble) - DUML-over-BLE wire format & pairing flow
- [KonradIT/osmosis](https://github.com/KonradIT/osmosis) - hardware-verified Osmo protocol map
- [o-gs/dji-firmware-tools](https://github.com/o-gs/dji-firmware-tools) - DUML Wireshark dissectors; `02/80` Camera State Info field layout, which `02/71` mirrors on the Action 2
- [flosean/RotorREC](https://github.com/flosean/RotorREC) - Action 2 hardware results (polled `02/70` record state, `0D/02` battery); protocol facts only, no code used
- [FLORIANSV35/controle-dji-action2](https://github.com/FLORIANSV35/controle-dji-action2) - independent ESP32-C3 Action 2 controller confirming the `02/70` status poll and `02/02` record command
- [dji-sdk/Osmo-GPS-Controller-Demo](https://github.com/dji-sdk/Osmo-GPS-Controller-Demo) - DJI's official R SDK remote protocol for the Osmo Action 4 / 5 Pro / 6 and Osmo 360 (protocol docs under DJI's EULA; demo code MIT). The Action 4 backend is written from those docs; the host tests use DJI's example frames as test vectors
- [gopro/OpenGoPro](https://github.com/gopro/OpenGoPro) - official Open GoPro BLE specification
- [rhoenschrat/DJI-Remote](https://github.com/rhoenschrat/DJI-Remote) - multicam BLE remote reference
- [Easy4Racing/bf_custom_osd_msg_example](https://github.com/Easy4Racing/bf_custom_osd_msg_example) - BF custom message reference
- [betaflight/betaflight](https://github.com/betaflight/betaflight) - MSP protocol source of truth
- [itsfpv CamLink](https://itsfpv.de/en-int/products/camlink) - the commercial product this project replicates
- [betaflight/betaflight-configurator](https://github.com/betaflight/betaflight-configurator) - the stock OSD font (`resources/osd/2/betaflight.mcm`, **GPL-3.0**) decoded into `docs/assets/osd-font.png` for the configurator's OSD live preview. That one asset is GPL-3.0, distinct from the rest of this MIT-licensed repo -- see the License section.

## License

MIT - do what you want, fly safe, and land your protocols responsibly.

**Exception:** `docs/assets/osd-font.png` is decoded from betaflight-configurator's
stock OSD font (`resources/osd/2/betaflight.mcm`) and remains **GPL-3.0**,
per the upstream project's license -- see Credits & References above. It's
a static image asset used only to render the configurator's OSD live
preview; it isn't linked into the firmware or required to build/run
anything else in this repo.
