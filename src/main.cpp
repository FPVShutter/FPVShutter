// ============================================================================
// main.cpp — FPVShutter: Main Entry Point & State Machine
// ============================================================================
// Open-source camera control bridge.
//
// This firmware bridges a Betaflight Flight Controller (MSP / UART) with a
// BLE action camera (DJI Osmo Action or GoPro HERO8+).  It reads RC switch
// and arming state from the FC, triggers Start/Stop recording on the camera
// (manually from the Web UI too), and injects live telemetry into the FC's
// four Custom Message OSD slots.
//
// ─── Main Loop Architecture (non-blocking) ──────────────────────────────────
//
//   ┌────────────────────────────────────────────────────────────┐
//   │                        loop()                              │
//   │                                                            │
//   │  1. camUpdate()          — BLE scan/connect/keep-alive     │
//   │  2. mspPollRC()          — MSP_RC request on timer         │
//   │  3. mspReadIncoming()    — Parse UART bytes (+ bench cfg)  │
//   │  4. fcStatusUpdate()     — Arm/battery/identity polling    │
//   │  5. recorderUpdate()     — Switch + arm → record commands  │
//   │  6. osdSlotsUpdate()     — Push 4 custom messages          │
//   │  7. webUpdate()          — Captive portal + REST API       │
//   │  8. updateStatusLED()    — Blink pattern for feedback      │
//   │                                                            │
//   └────────────────────────────────────────────────────────────┘
//
// ============================================================================

#include <Arduino.h>
#include "config.h"
#include "settings.h"
#include "msp_protocol.h"
#include "fc_status.h"
#include "camera_manager.h"
#include "recorder.h"
#include "osd_slots.h"
#include "web_server.h"
#include "wifiswitch.h"
#include "cam_registry.h"
#include "serial_config.h"
#include "configurator_link.h"

// ──────────────────────────────────────────────────────────────────────────────
// Internal State
// ──────────────────────────────────────────────────────────────────────────────

static uint32_t _lastMspPoll = 0;        // Last MSP_RC request time

// LED blink state
static uint32_t _lastLedToggle = 0;
static bool     _ledState      = false;

// ──────────────────────────────────────────────────────────────────────────────
// LED Helpers
// ──────────────────────────────────────────────────────────────────────────────

#if STATUS_LED_RGB
// Arduino core 3.x (the C6 build) renamed neopixelWrite().
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#define LED_RGB_WRITE rgbLedWrite
#else
#define LED_RGB_WRITE neopixelWrite
#endif
static uint8_t _ledRgb[3] = {LED_RGB_SEARCHING};   // Colour used while lit
#endif

static void ledWrite(bool on) {
#if STATUS_LED_RGB
    // updateStatusLED() calls this on every loop() while the LED is solid, and
    // each WS2812 write blocks briefly, so only send changes. The 1 s refresh
    // corrects the colour if a write was ever garbled.
    static uint32_t last   = UINT32_MAX;
    static uint32_t lastMs = 0;
    uint8_t  r   = on ? _ledRgb[0] : 0;
    uint8_t  g   = on ? _ledRgb[1] : 0;
    uint8_t  b   = on ? _ledRgb[2] : 0;
    uint32_t rgb = ((uint32_t)r << 16) | ((uint32_t)g << 8) | b;
    uint32_t now = millis();
    if (rgb == last && now - lastMs < 1000) return;
    last   = rgb;
    lastMs = now;
#if STATUS_LED_SWAP_RG
    LED_RGB_WRITE(STATUS_LED_PIN, g, r, b);
#else
    LED_RGB_WRITE(STATUS_LED_PIN, r, g, b);
#endif
#else
    digitalWrite(STATUS_LED_PIN, on != LED_ACTIVE_LOW ? HIGH : LOW);
#endif
}

/// Pick the colour for the current state. No effect on single-colour LEDs.
static void ledColor(uint8_t r, uint8_t g, uint8_t b) {
#if STATUS_LED_RGB
    _ledRgb[0] = r;
    _ledRgb[1] = g;
    _ledRgb[2] = b;
    ledWrite(_ledState);   // Recolour now if lit; does nothing if unchanged
#else
    (void)r; (void)g; (void)b;
#endif
}

/// Like ledColor(), but purple while the Betaflight app is connected.
static void ledColorOrApp(uint8_t r, uint8_t g, uint8_t b) {
    if (configuratorLinkActive()) ledColor(LED_RGB_CONFIGURATOR);
    else                          ledColor(r, g, b);
}

static void ledOn() {
    ledWrite(true);
    _ledState = true;
}

static void ledOff() {
    ledWrite(false);
    _ledState = false;
}

/// Blink the LED at a given interval (non-blocking).
static void ledBlink(uint32_t intervalMs) {
    uint32_t now = millis();
    if (now - _lastLedToggle >= intervalMs) {
        _lastLedToggle = now;
        if (_ledState) ledOff(); else ledOn();
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Status LED Patterns
// ──────────────────────────────────────────────────────────────────────────────
//   • BLE disconnected / scanning : slow blink (1000 ms)
//   • BLE connecting / pairing    : fast blink (200 ms)
//   • BLE connected, standby      : solid ON
//   • Recording desired           : medium blink (500 ms)
// RGB boards also show a colour per state (LED_RGB_* in config.h). While the
// Betaflight app is connected the colour is purple instead, with the same blink
// patterns. Recording stays red so it is never hidden.

static void updateStatusLED() {
    BleConnectionState bleState = camGetState();

    switch (bleState) {
        case BLE_DISCONNECTED:
        case BLE_SCANNING:
            ledColorOrApp(LED_RGB_SEARCHING);
            ledBlink(1000);
            break;

        case BLE_CONNECTING:
        case BLE_AUTHENTICATING:
            ledColorOrApp(LED_RGB_CONNECTING);
            ledBlink(200);
            break;

        case BLE_CONNECTED:
            if (recorderDesiredRecording()) {
                ledColor(LED_RGB_RECORDING);
                ledBlink(500);  // Recording: medium blink
            } else {
                ledColorOrApp(LED_RGB_STANDBY);
                ledOn();        // Standby: solid
            }
            break;
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// MSP — Periodic RC channel polling + incoming byte pump
// ──────────────────────────────────────────────────────────────────────────────

static void mspPollRC() {
    uint32_t now = millis();
    if (now - _lastMspPoll >= MSP_RC_POLL_INTERVAL_MS) {
        _lastMspPoll = now;
        mspSendRequest(MSP_RC);
    }
}

static void mspReadIncoming() {
    MspMessage msg;

    // Drain the UART buffer byte-by-byte, feeding every byte to both the
    // MSP parser AND the Web Serial bench-config JSON line assembler for
    // this port (serialConfigFeedFcUartByte). Serial1 can only be consumed
    // once, so this is the single owner of Serial1.read() — both consumers
    // just ignore whatever isn't theirs (MSP frames always start with '$',
    // JSON commands always start with '{'), the same trick already used to
    // separate DBG() lines from JSON replies sharing the USB port.
    //
    // In normal flight this only ever sees MSP frames from a live FC, and
    // the JSON assembler harmlessly discards every line (none start with
    // '{'). During a Betaflight serial passthrough session targeting this
    // UART, the FC stops running its own firmware and just bridges the
    // wire to a browser instead — so JSON bench-config commands appear
    // here, and the MSP parser's state machine harmlessly ignores them.
    while (Serial1.available()) {
        uint8_t byte = Serial1.read();

        serialConfigFeedFcUartByte(byte);

        if (mspParseByte(byte, msg)) {
            // ── Complete MSP message received ───────────────────────────
            DBG("MSP: received CMD=%u size=%u valid=%d error=%d",
                msg.cmd, msg.payloadSize, msg.valid ? 1 : 0, msg.isError ? 1 : 0);

            fcStatusFeed(msg);   // Arm state / voltage / identity

            if (msg.cmd == MSP_RC && msg.valid && !msg.isError) {
                uint16_t value = mspGetRcChannel(msg, settingsGet().auxChannelIndex);
                DBG("MSP: RC ch[%d] = %d µs", settingsGet().auxChannelIndex, value);
                recorderFeedRcValue(value);

                // Separate channel toggles the Wi-Fi AP (255 = disabled).
                if (settingsGet().wifiSwitchCh <= 15) {
                    wifiSwitchFeedRc(
                        mspGetRcChannel(msg, settingsGet().wifiSwitchCh));
                }
            }
        }
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Arduino setup()
// ──────────────────────────────────────────────────────────────────────────────

void setup() {
    // ── USB Serial for debug output ─────────────────────────────────────
    Serial.begin(115200);
    delay(1000);  // Allow USB CDC to enumerate

    DBG("============================================");
    DBG("  FPVShutter " FIRMWARE_VERSION " (" BOARD_NAME ")");
    DBG("  Betaflight <-> DJI Osmo / GoPro bridge");
    DBG("============================================");

    // ── Persistent settings ─────────────────────────────────────────────
    settingsLoad();
    DBG("CONFIG: cam=%s auxCh=%d thr=%dµs deb=%dms roa=%d sod=%d",
        cameraTypeName(settingsGet().camera),
        settingsGet().auxChannelIndex, settingsGet().rcThresholdUs,
        settingsGet().debounceMs,
        settingsGet().recordOnArm, settingsGet().stopOnDisarm);

    // ── Status LED ──────────────────────────────────────────────────────
#if !STATUS_LED_RGB
    pinMode(STATUS_LED_PIN, OUTPUT);
#endif
    ledOff();

    // ── MSP / UART ──────────────────────────────────────────────────────
    // The Betaflight app reads far more than our own polling does, so give
    // the FC UART more room when the Wireless Configurator is on.
    if (settingsGet().configuratorLink) Serial1.setRxBufferSize(CFGLINK_UART_RX_BUF);
    mspInit(Serial1);
    fcStatusInit();
    DBG("MSP: Initialised");

    // ── Recorder decision engine ────────────────────────────────────────
    recorderInit();

    // ── Camera BLE backend (DJI or GoPro per settings) ──────────────────
    camInit();

    // ── Web UI (SoftAP + captive portal + REST API) ─────────────────────
    // PROTOTYPE: the AP now only comes up at boot if the master
    // wifiApEnabled switch is on — the old lock-out protection (AP always
    // starts) still applies whenever that master switch is left at its
    // default (true). When it's off, the radio simply never comes up;
    // toggling it back on from the Web UI isn't possible over Wi-Fi in
    // that case, but the bench console (USB serial or FC-UART passthrough)
    // always works regardless of AP state.
    wifiSwitchInit();
    if (settingsGet().wifiApEnabled) {
        webInit();
    } else {
        DBG("WEB: AP disabled at boot (wifiApEnabled=false)");
    }

    // ── Web Serial bench config protocol (USB port used for DBG output,   ─
    // ── plus the FC UART when reached via Betaflight serial passthrough) ─
    serialConfigInit();

    DBG("SETUP: Complete — entering main loop");
}

// ──────────────────────────────────────────────────────────────────────────────
// Arduino loop() — Non-blocking state machine
// ──────────────────────────────────────────────────────────────────────────────

void loop() {
    // 1. Camera management: scan, connect, keep-alive, auto-reconnect.
    camUpdate();

    // While a Web Serial bench session is actively using Serial1 (i.e. a
    // Betaflight serial passthrough session bridges that UART to a
    // browser instead of a live FC), skip everything that would otherwise
    // write our own bytes out over Serial1 — MSP polling requests AND the
    // OSD custom-message pushes below. Every one of those would go out
    // over Serial1 exactly as always, get faithfully relayed by the
    // passthrough bridge straight back to the browser, and corrupt its
    // JSON line framing (raw MSP frames carry no '\n', so they glue onto
    // the front of the next real JSON reply). There's no live FC to poll
    // or send OSD text to during passthrough anyway, so skipping costs
    // nothing beyond the bench status view's "FC" field freezing at
    // whatever it last read, and OSD slot content not advancing (e.g. a
    // live recording timer) until the bench session ends — cosmetic, and
    // expected during a bench-only session. Without gating the OSD push
    // too, starting a recording during a bench session reintroduces the
    // exact same corruption: REC_TIME's text changes on almost every tick
    // while recording, so osdSlotsUpdate() would otherwise write to
    // Serial1 continuously the moment a recording starts.
    bool fcUartBenchActive = serialConfigFcUartActive();

    // Same rule while the Betaflight app is connected over Bluetooth: it owns
    // Serial1, and may be in the CLI where our MSP bytes would be typed text.
    configuratorLinkUpdate();
    bool appOwnsUart = configuratorLinkActive();
    bool fcUartBusy  = fcUartBenchActive || appOwnsUart;

    // 2. Send periodic MSP_RC requests to the Flight Controller.
    if (!fcUartBusy) mspPollRC();

    // 3. Parse any incoming UART bytes from the FC (RC + status/analog).
    if (appOwnsUart) configuratorLinkPumpFc();
    else             mspReadIncoming();

    // 4. FC polling state machine (arm detection, battery, identity).
    if (!fcUartBusy) fcStatusUpdate();

    // 5. Recording decision engine: switch + record-on-arm + manual.
    recorderUpdate();

    // 6. Push the four Custom Message OSD slots to the FC.
    if (!fcUartBusy) osdSlotsUpdate();

    // 7. Serve the captive portal + REST API.
    camRegistryProcess();   // Flush cameras discovered by BLE scan callbacks
    wifiSwitchUpdate();
    scanResultsEvictStale();   // Evict stale scan entries (TTL 15s)
    webUpdate();
    serialConfigUpdate();

    // 8. Update status LED blink pattern.
    updateStatusLED();

    // 9. Debug heartbeat — if these timestamps stop advancing, loop() is
    //    wedged somewhere (BLE call, driver, etc.).
    static uint32_t lastHeartbeat = 0;
    if (millis() - lastHeartbeat >= 10000) {
        lastHeartbeat = millis();
        DBG("STATE: BLE=%d rc=%u switch=%s desired=%d armed=%d heap=%u",
            camGetState(), recorderLastRcValue(),
            recorderSwitchOn() ? "ON" : "OFF",
            recorderDesiredRecording() ? 1 : 0,
            fcGetTelemetry().armed ? 1 : 0,
            ESP.getFreeHeap());
    }

    yield();
}