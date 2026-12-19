// ============================================================================
// dji_duml_transport.cpp — Shared DUML-over-BLE transport for the DJI Osmo family
// ============================================================================
// PROTOTYPE. See dji_duml_transport.h for what's shared vs. per-model and
// why, and PROTOTYPE_NOTES.md for the split rationale.
// ============================================================================

#include "dji_duml_transport.h"
#include "cam_registry.h"
#include "camera_manager.h"         // camBleClient()
#include "scan_results.h"
#include "dji_rsdk_protocol.h"   // shared resolution / fps enums (see 02/19)

// ──────────────────────────────────────────────────────────────────────────────
// GATT layout + company IDs (brand-wide constants)
// ──────────────────────────────────────────────────────────────────────────────
const NimBLEUUID DJI_DUML_SERVICE_UUID("0000fff0-0000-1000-8000-00805f9b34fb");
const NimBLEUUID DJI_DUML_CHAR_FFF3("0000fff3-0000-1000-8000-00805f9b34fb");
const NimBLEUUID DJI_DUML_CHAR_FFF4("0000fff4-0000-1000-8000-00805f9b34fb");
const NimBLEUUID DJI_DUML_CHAR_FFF5("0000fff5-0000-1000-8000-00805f9b34fb");
const NimBLEUUID DJI_DUML_ADV_SERVICE_UUID("0000fff0-0000-1000-8000-00805f9b34fb");

const uint8_t DJI_DUML_COMPANY_ID[2]   = { 0xAA, 0x08 };
const uint8_t DJI_DUML_XTRA_COMPANY[2] = { 0xAA, 0xF7 };

bool dumlBytesContain(const std::string &haystack, const uint8_t *needle) {
    if (haystack.size() < 2) return false;
    for (size_t i = 0; i + 1 < haystack.size(); i++) {
        if ((uint8_t)haystack[i]     == needle[0] &&
            (uint8_t)haystack[i + 1] == needle[1]) return true;
    }
    return false;
}

// ──────────────────────────────────────────────────────────────────────────────
// Packet framing
// ──────────────────────────────────────────────────────────────────────────────
uint8_t dumlCrc8(const uint8_t *data, size_t len) {
    uint8_t crc = 0x77;  // reflected init
    uint8_t poly = 0x8C; // reflected poly
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x01) crc = (crc >> 1) ^ poly;
            else crc >>= 1;
        }
    }
    return crc;
}

uint16_t dumlCrc16(const uint8_t *data, size_t len) {
    uint16_t crc = 0x3692;  // reflected init
    uint16_t poly = 0x8408; // reflected poly
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x0001) crc = (crc >> 1) ^ poly;
            else crc >>= 1;
        }
    }
    return crc;
}

size_t dumlBuildPacket(uint8_t *buffer, uint8_t sender, uint8_t receiver,
                        uint16_t msgId, uint8_t flags, uint8_t cmdSet, uint8_t cmdId,
                        const uint8_t *payload, size_t payloadLen) {
    size_t idx = 0;
    uint16_t totalLen = 13 + payloadLen;

    buffer[idx++] = 0x55;
    buffer[idx++] = totalLen & 0xFF;
    buffer[idx++] = 0x04 | ((totalLen >> 8) & 0x03); // ver=1
    buffer[idx++] = dumlCrc8(buffer, 3);

    buffer[idx++] = sender;
    buffer[idx++] = receiver;

    buffer[idx++] = (msgId >> 8) & 0xFF;
    buffer[idx++] = msgId & 0xFF;

    buffer[idx++] = flags;
    buffer[idx++] = cmdSet;
    buffer[idx++] = cmdId;

    for (size_t i = 0; i < payloadLen; i++) {
        buffer[idx++] = payload[i];
    }

    uint16_t crc = dumlCrc16(buffer, idx);
    buffer[idx++] = crc & 0xFF;
    buffer[idx++] = (crc >> 8) & 0xFF;

    return idx;
}

bool dumlParseHeader(const uint8_t *pData, size_t length, DumlFrameHeader &out) {
    if (length < 13 || pData[0] != 0x55) return false;
    out.flags  = pData[8];
    out.cmdSet = pData[9];
    out.cmdId  = pData[10];
    return true;
}

void dumlLogNonDuml(const char *charName, const uint8_t *pData, size_t length) {
    char hexBuf[128] = "";
    size_t hexLen = 0;
    for (size_t i = 0; i < length && i < 32; i++) {
        hexLen += snprintf(hexBuf + hexLen, sizeof(hexBuf) - hexLen, "%02X ", pData[i]);
    }
    DBG("DUML: <<< NON-DUML [%s] (%d bytes): %s", charName, length, hexBuf);
}

size_t dumlBuildVideoFormatQuery(uint8_t *packet, uint16_t seq) {
    return dumlBuildPacket(packet, 0x02, 0x01, seq, 0x20, 0x02, 0x19, nullptr, 0);
}

bool dumlApplyVideoFormatReply(const DumlFrameHeader &hdr, const uint8_t *pData,
                               size_t length, CameraTelemetry &tel) {
    // 11-byte header + result + res + fps + 3 unknown + CRC16 = 19 bytes.
    if (!(hdr.flags & 0x80) || hdr.cmdSet != 0x02 || hdr.cmdId != 0x19) return false;
    if (length < 16 || pData[11] != 0x00) return false;   // short ack is just "01"
    const uint8_t res = pData[12], fpsIdx = pData[13];
    strlcpy(tel.resLabel,    rsdkResolutionLabel(res), sizeof(tel.resLabel));
    strlcpy(tel.aspectLabel, rsdkAspectLabel(res),     sizeof(tel.aspectLabel));
    tel.fps = rsdkFpsFromIdx(fpsIdx);
    if (!tel.resLabel[0] || !tel.fps) {
        DBG("DUML: 02/19 video format res=%u fps idx=%u not in DJI's table", res, fpsIdx);
    }
    return true;
}

void dumlFrameLogReset(DumlFrameLog &log) {
    log.count = 0;
}

void dumlFrameLog(DumlFrameLog &log, uint8_t level, const char *tag, const char *charName,
                  const uint8_t *pData, size_t length, const DumlFrameHeader &hdr) {
    if (level == 0 || length < 13) return;
    const uint32_t key = ((uint32_t)hdr.flags << 24) | ((uint32_t)hdr.cmdSet << 16) |
                         ((uint32_t)hdr.cmdId << 8) | pData[4];
    // FNV-1a over everything except the sequence number (bytes 6-7) and the
    // trailing CRC16, which change on every frame and would defeat level 2.
    uint32_t h = 2166136261u;
    for (size_t i = 0; i + 2 < length; i++) {
        if (i == 6 || i == 7) continue;
        h = (h ^ pData[i]) * 16777619u;
    }

    const char *what = "new";
    uint8_t i = 0;
    for (; i < log.count; i++) {
        if (log.keys[i] == key) break;
    }
    if (i < log.count) {
        if (level < 2 || log.hashes[i] == h) return;
        what = "changed";
        log.hashes[i] = h;
    } else {
        if (log.count >= DUML_FRAME_LOG_MAX) return;
        log.keys[log.count]   = key;
        log.hashes[log.count] = h;
        log.count++;
    }

    // Whole frame up to 128 bytes (the Nano's 02/80 push is 73) so nothing
    // hides behind a "..." while hunting for a field. Static: this runs on
    // the NimBLE host task, whose stack is small; calls never overlap.
    static char hexBuf[3 * 128 + 1];
    hexBuf[0] = '\0';
    size_t hexLen = 0;
    for (size_t b = 0; b < length && b < 128; b++) {
        hexLen += snprintf(hexBuf + hexLen, sizeof(hexBuf) - hexLen, "%02X ", pData[b]);
    }
    DBG("%s: %s frame [%s] %02X->%02X flags=%02X set=%02X id=%02X len=%u: %s%s",
        tag, what, charName, pData[4], pData[5], hdr.flags, hdr.cmdSet, hdr.cmdId,
        (unsigned)length, hexBuf, length > 128 ? "..." : "");
}

// ──────────────────────────────────────────────────────────────────────────────
// Pairing handshake + keep-alive
// ──────────────────────────────────────────────────────────────────────────────
void dumlSendPairingArm(DjiDumlSession &s) {
    // Step 1: Write [0x01, 0x00] to fff4 to arm pairing mode.
    uint8_t armPairing[] = {0x01, 0x00};
    if (s.pAuthChar && s.pAuthChar->canWrite()) {
        s.pAuthChar->writeValue(armPairing, 2, true); // Write with response
        DBG("DUML: Wrote [0x01, 0x00] to FFF4 to arm pairing");
        s.pairingArmedTime = millis();
    }
}

void dumlSendPairingPin(DjiDumlSession &s) {
    // Semantics (hardware-verified by the osmosis project, Action 5 Pro /
    // Osmo Nano — do NOT "fix" these into dynamic values):
    //
    //  • identifier ("001749319286102") — the camera stores its approval
    //    UNDER this string. A fixed constant is what makes the "already
    //    paired" fast path (PairingStatus payload[1]==0x01) work, so the
    //    ESP32 reconnects silently instead of re-approval every boot.
    //    Retries must always carry the SAME identifier.
    //  • token ("osmo") — purely cosmetic on cameras: displayed verbatim on
    //    screen (as "OSMO"); the on-screen approve tap is the real gate.
    //    No numeric PIN needs to be read from the camera.
    uint8_t packet[64];
    uint8_t payload[32];
    size_t pIdx = 0;

    const char* id = "001749319286102";
    payload[pIdx++] = strlen(id);
    memcpy(&payload[pIdx], id, strlen(id));
    pIdx += strlen(id);

    const char* pin = "osmo";
    payload[pIdx++] = strlen(pin);
    memcpy(&payload[pIdx], pin, strlen(pin));
    pIdx += strlen(pin);

    // Target: App (0x02) -> WiFi (0x07). Type: flags=0x40, set=0x07, id=0x45
    size_t len = dumlBuildPacket(packet, 0x02, 0x07, s.sequenceCounter++,
                                  0x40, 0x07, 0x45, payload, pIdx);

    // MUST use Write-Without-Response (false) on FFF5.
    if (s.pControlChar && s.pControlChar->canWriteNoResponse()) {
        s.pControlChar->writeValue(packet, len, false);
        DBG("DUML: Sent SetPairingPIN DUML packet to FFF5 (%d bytes)", len);
    }
}

void dumlSendKeepAlive(DjiDumlSession &s) {
    uint8_t packet[32];
    uint8_t payload[] = {0x00};
    size_t len = dumlBuildPacket(packet, 0x02, 0x01, s.sequenceCounter++,
                                  0x40, 0x00, 0xF1, payload, 1);
    if (s.pControlChar && s.pControlChar->canWriteNoResponse()) {
        s.pControlChar->writeValue(packet, len, false);
    }
}

bool dumlHandlePairingFrame(DjiDumlSession &s, const DumlFrameHeader &hdr,
                             const uint8_t *pData, size_t length) {
    // PairingStatus response (flags=0xC0, set=0x07, id=0x45).
    // Payload: [00][status] — status 0x01 = already paired, 0x02 = approval
    // required. Status lives at pData[12] (payload[1]); guard needs >= 13.
    if (hdr.flags == 0xC0 && hdr.cmdSet == 0x07 && hdr.cmdId == 0x45) {
        if (length >= 13) {
            DBG("DUML: Pairing Status Payload: %02X %02X", pData[11], pData[12]);
            if (pData[12] == 0x01) {
                s.sessionEstablished = true;
                s.bleState = BLE_CONNECTED;
                DBG("DUML: *** ALREADY PAIRED - SESSION ESTABLISHED ***");
            } else if (pData[12] == 0x02) {
                DBG("DUML: Approval required - TAP APPROVE ON CAMERA SCREEN!");
            }
        }
        return true;
    }

    // PairingApproved (flags=0x40, set=0x07, id=0x46).
    if (hdr.flags == 0x40 && hdr.cmdSet == 0x07 && hdr.cmdId == 0x46) {
        s.sessionEstablished = true;
        s.bleState = BLE_CONNECTED;
        DBG("DUML: *** PAIRING APPROVED - SESSION ESTABLISHED ***");

        // ACK back: flags=0xC0, set=0x07, id=0x46, payload=0x00.
        uint8_t packet[16];
        uint8_t payload[] = {0x00};
        size_t len = dumlBuildPacket(packet, 0x02, 0x07, s.sequenceCounter++,
                                      0xC0, 0x07, 0x46, payload, 1);
        if (s.pControlChar && s.pControlChar->canWriteNoResponse()) {
            s.pControlChar->writeValue(packet, len, false);
        }
        return true;
    }

    return false;
}

// ──────────────────────────────────────────────────────────────────────────────
// Scan
// ──────────────────────────────────────────────────────────────────────────────
// NimBLE 2.x: the scan-complete function pointer passed to start() is gone;
// onScanEnd on the callbacks object replaces it. It only fires when the
// window runs out (or the stack ends the scan), NOT when we call stop()
// ourselves — dumlStopScan() covers that case.
void DumlScanCallbacks::onScanEnd(const NimBLEScanResults &results, int reason) {
    DBG("DUML: Scan window complete (reason %d)", reason);
    scanResultsMarkComplete();
    scanResultsUpdateSavedStatus();
}

void dumlStopScan() {
    NimBLEScan *pScan = NimBLEDevice::getScan();
    if (pScan && pScan->isScanning()) {
        pScan->stop();
        scanResultsMarkComplete();
        scanResultsUpdateSavedStatus();
    }
}

void dumlStartScan(DjiDumlSession &s, NimBLEScanCallbacks *scanCallbacks) {
    if (s.bleState == BLE_SCANNING) return;

    // Open the collection gate so scanResultsAdd() accepts entries from the
    // NimBLE callback. Without this the gate stays closed and the
    // callback's results are dropped. (Opened straight away even when the
    // scan itself is deferred below, so the UI shows a scan in progress.)
    scanResultsStart();
    camRegistryClearDiscovered();  // New scan: wipe in-RAM discovered list

    if (s.bleState == BLE_CONNECTING) {
        // ble_gap_disc() refuses to start (BLE_HS_EBUSY) while a connection
        // is being initiated, e.g. a background reconnect to a camera that's
        // switched off. Cancel that attempt; dumlUpdate() starts this scan as
        // soon as it has resolved to BLE_DISCONNECTED.
        DBG("DUML: Scan requested during a connect attempt - cancelling it first");
        if (s.pClient) {
            if (s.pClient->isConnected()) s.pClient->disconnect();
            else                          s.pClient->cancelConnect();
        }
        s.scanPending          = true;
        s.pendingScanCallbacks = scanCallbacks;
        return;
    }

    DBG("DUML: Starting 5s scan (40%% duty cycle)...");
    s.bleState  = BLE_SCANNING;
    s.doConnect = false;

    NimBLEScan *pScan = NimBLEDevice::getScan();
    pScan->setScanCallbacks(scanCallbacks, false);
    pScan->setActiveScan(true);
    // 40ms window in 100ms interval = 40% radio duty cycle, leaving 60%
    // airtime for the Wi-Fi SoftAP to keep beaconing.
    pScan->setInterval(100);
    pScan->setWindow(40);
    pScan->setMaxResults(0);
    // ONE-SHOT 5s window (milliseconds in NimBLE 2.x). start() is always
    // non-blocking in 2.x — the old blocking overload became getResults().
    // Completion is reported through DumlScanCallbacks::onScanEnd.
    if (!pScan->start(5000, false)) {
        // Close the window ourselves (onScanEnd won't fire for a scan that
        // never started) so later Scan requests aren't refused as "already
        // scanning".
        DBG("DUML: Scan could not start - try again");
        scanResultsMarkComplete();
        s.bleState = BLE_DISCONNECTED;
        s.lastReconnectAttempt = millis();
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Connection lifecycle
// ──────────────────────────────────────────────────────────────────────────────
// Connects are asynchronous (NimBLE 2.x asyncConnect): dumlStartConnect()
// only asks the stack to start connecting and returns straight away, so an
// unreachable camera no longer freezes loop() for BLE_CONNECT_TIMEOUT_MS.
// The client callbacks report the outcome through the flags below, and
// dumlUpdate()'s BLE_CONNECTING case finishes the job (dumlFinishConnect).
bool dumlStartConnect(DjiDumlSession &s, NimBLEClientCallbacks *clientCallbacks) {
    if (!s.hasTargetAddress) return false;
    DBG("DUML: Connecting to target %s (async)...", s.targetAddress.toString().c_str());
    s.resetError();

    // One shared client for every backend (see camBleClient()), re-bound to
    // this backend's callbacks for this attempt.
    s.pClient = camBleClient(clientCallbacks);
    if (!s.pClient) {
        s.bleState = BLE_DISCONNECTED;
        s.setError("BLE client unavailable");
        return false;
    }

    // Set state BEFORE connect(): the callbacks can fire on the host task
    // before connect() even returns.
    s.mtuDone           = false;
    s.linkUpMs          = 0;
    s.connectFailReason = 0;
    s.connectEvent      = DUML_CONN_PENDING;
    s.connectStartMs    = millis();
    s.bleState          = BLE_CONNECTING;

    if (!s.pClient->connect(s.targetAddress, true /*deleteAttributes*/,
                            true /*asyncConnect*/, true /*exchangeMTU*/)) {
        DBG("DUML: Could not start connection (rc=%d)", s.pClient->getLastError());
        s.connectEvent = DUML_CONN_NONE;
        s.bleState     = BLE_DISCONNECTED;
        s.setError("connect failed");
        return false;
    }
    return true;
}

void dumlOnConnect(DjiDumlSession &s) {
    s.linkUpMs     = millis();
    s.connectEvent = DUML_CONN_UP;
}

void dumlOnMtuChange(DjiDumlSession &s) {
    s.mtuDone = true;
}

bool dumlOnConnectFail(DjiDumlSession &s, int reason) {
    if (s.bleState != BLE_CONNECTING) return false;  // link was already handed over
    s.connectFailReason = reason;
    s.connectEvent      = DUML_CONN_FAILED;
    return true;
}

static void dumlConnectFailed(DjiDumlSession &s, const char *why, int reason) {
    DBG("DUML: Connection failed (%s, reason %d)", why, reason);
    s.connectEvent = DUML_CONN_NONE;
    s.bleState     = BLE_DISCONNECTED;
    s.setError("connect failed");
}

// Runs from loop() once the link is up: GATT discovery + subscriptions +
// first handshake step. Discovery still waits on the camera, but only for a
// few hundred ms on a live link (and it fails fast if the link drops), not
// the full connect timeout of an unreachable camera.
static bool dumlFinishConnect(DjiDumlSession &s, CameraTelemetry &telemetry,
                              const char *modelName,
                              DumlNotifyCallback notifyCallback) {
    DBG("DUML: Connected! Discovering GATT services%s...",
        s.fullServiceDiscovery ? " (full discovery)" : "");
    if (s.fullServiceDiscovery) {
        // Fills the client's service cache, so getService() below is a
        // lookup in that cache with no further request to the camera.
        const std::vector<NimBLERemoteService *> &svcs = s.pClient->getServices(true);
        DBG("DUML: %u services found", (unsigned)svcs.size());
        for (NimBLERemoteService *sv : svcs) {
            DBG("DUML:   service %s", sv->getUUID().toString().c_str());
        }
    }
    NimBLERemoteService *pService = s.pClient->getService(DJI_DUML_SERVICE_UUID);
    if (!pService) {
        // Tell "camera hung up mid-discovery" apart from "connected fine but
        // it really has no 0xFFF0" — the first is not a wrong-camera case.
        const bool dropped = !s.pClient->isConnected();
        DBG("DUML: Service 0xFFF0 not found%s. Disconnecting.",
            dropped ? " (camera dropped the link during discovery)" : "");
        if (!dropped) s.pClient->disconnect();
        s.bleState = BLE_DISCONNECTED;
        s.setError(dropped ? "camera dropped the connection" : "not a DJI Osmo camera");
        return false;
    }

    s.pTelemetryChar = pService->getCharacteristic(DJI_DUML_CHAR_FFF3);
    s.pAuthChar      = pService->getCharacteristic(DJI_DUML_CHAR_FFF4);
    s.pControlChar   = pService->getCharacteristic(DJI_DUML_CHAR_FFF5);

    if (!s.pControlChar || !s.pAuthChar) {
        DBG("DUML: Missing FFF4 or FFF5 characteristics!");
        s.pClient->disconnect();
        s.bleState = BLE_DISCONNECTED;
        s.setError("DJI service missing chars");
        return false;
    }

    if (s.pAuthChar && s.pAuthChar->canNotify()) {
        s.pAuthChar->subscribe(true, notifyCallback);
        DBG("DUML: Subscribed to FFF4 notifications");
    }
    if (s.pControlChar && s.pControlChar->canNotify()) {
        s.pControlChar->subscribe(true, notifyCallback);
        DBG("DUML: Subscribed to FFF5 notifications");
    }

    strlcpy(telemetry.model, modelName, sizeof(telemetry.model));
    s.lastRxMs = millis();  // Don't trip the staleness watchdog right after connect
    s.softRecoverAtMs  = 0;
    s.softRecoverCount = 0;

    s.bleState = BLE_AUTHENTICATING;
    s.sessionEstablished = false;
    s.authStartMs = millis();  // Fresh timeout — lastReconnectAttempt is stale
                                // when we got here via direct connect (switching)
    if (s.hooks && s.hooks->onLinkUp) s.hooks->onLinkUp(s);
    else                              dumlSendPairingArm(s);
    return true;
}

void dumlUpdate(DjiDumlSession &s, CameraTelemetry &telemetry, CameraType camType,
                 const char *modelName, bool skipAutoReconnect,
                 NimBLEClientCallbacks *clientCallbacks,
                 DumlNotifyCallback notifyCallback) {
    uint32_t now = millis();

    switch (s.bleState) {
        case BLE_DISCONNECTED:
            // A Scan that was waiting for a connect attempt to be cancelled.
            if (s.scanPending) {
                s.scanPending = false;
                dumlStartScan(s, s.pendingScanCallbacks);
                break;
            }
            // A pending direct-connect (Web UI "Use" / camKick) must be
            // honoured immediately — don't wait out the reconnect interval,
            // and never let this be skipped by the bench-session guard.
            if (s.doConnect) {
                dumlStartConnect(s, clientCallbacks);
                s.doConnect = false;
                break;
            }
            // NO discovery scanning here. If we have a saved+active camera
            // of this type, target-connect to it directly every
            // BLE_RECONNECT_INTERVAL_MS — saves the single 2.4GHz radio
            // from time-sharing BLE scanning with the SoftAP's beaconing.
            //
            // The attempt is asynchronous, so an unreachable camera no
            // longer stalls loop() (that used to need a guard here for
            // Web-Serial bench sessions over the FC-UART passthrough).
            if (!skipAutoReconnect) {
                char mac[18];
                if (camRegistryActiveMac(camType, mac, sizeof(mac)) &&
                    (now - s.lastReconnectAttempt) >= BLE_RECONNECT_INTERVAL_MS) {
                    s.lastReconnectAttempt = now;
                    s.targetAddress = NimBLEAddress(std::string(mac), BLE_ADDR_PUBLIC);
                    s.hasTargetAddress = true;
                    DBG("DUML: direct reconnect to %s (no scan)", mac);
                    dumlStartConnect(s, clientCallbacks);
                }
            }
            break;

        case BLE_CONNECTING: {
            const uint8_t ev = s.connectEvent;
            if (ev == DUML_CONN_FAILED) {
                dumlConnectFailed(s, "camera unreachable or refused", s.connectFailReason);
                break;
            }
            if (ev == DUML_CONN_UP) {
                if (!s.pClient || !s.pClient->isConnected()) {
                    dumlConnectFailed(s, "link dropped before discovery", 0);
                    break;
                }
                // Let the MTU exchange finish first (the old blocking
                // connect() waited for it too), but don't wait forever if the
                // camera never answers it.
                const uint32_t upMs = s.linkUpMs;
                if (!s.mtuDone && (int32_t)(now - upMs) < (int32_t)BLE_MTU_WAIT_MS) break;
                s.connectEvent = DUML_CONN_NONE;
                dumlFinishConnect(s, telemetry, modelName, notifyCallback);
                break;
            }
            // Still pending. The controller normally reports a timeout by
            // itself after BLE_CONNECT_TIMEOUT_MS; this is a backstop in case
            // it never does (NimBLE's own blocking connect has the same one).
            if (now - s.connectStartMs >= BLE_CONNECT_TIMEOUT_MS + BLE_CONNECT_WATCHDOG_MS) {
                if (s.pClient) s.pClient->cancelConnect();
                dumlConnectFailed(s, "no result from BLE stack, cancelled", 0);
            }
            break;
        }

        case BLE_SCANNING:
            if (s.doConnect) {
                dumlStartConnect(s, clientCallbacks);
                s.doConnect = false;
                break;
            }
            // ONE-SHOT scan window. When NimBLE finishes, isScanning() flips
            // false — transition back to DISCONNECTED so the next tick can
            // attempt a direct reconnect. NEVER restart the scan here;
            // discovery is strictly user-initiated.
            if (!NimBLEDevice::getScan()->isScanning()) {
                s.bleState = BLE_DISCONNECTED;
                s.lastReconnectAttempt = now;
            }
            break;

        case BLE_AUTHENTICATING:
            if (s.hooks && s.hooks->onAuthTick) {
                // Non-DUML handshake (R SDK): the backend drives it.
                s.hooks->onAuthTick(s, now);
            } else if (now - s.pairingArmedTime >= 200 && s.pairingArmedTime > 0) {
                // DUML: wait 200ms after arming, then send the PIN packet.
                s.pairingArmedTime = 0;  // Only send once
                dumlSendPairingPin(s);
            }
            if (now - s.authStartMs >= 30000) {
                DBG("DUML: Auth timeout (30s) — resetting");
                if (s.pClient) s.pClient->disconnect();
                s.bleState = BLE_DISCONNECTED;
                s.lastReconnectAttempt = now;
            }
            break;

        case BLE_CONNECTED:
            if (!s.pClient || !s.pClient->isConnected()) {
                s.bleState = BLE_DISCONNECTED;
                break;
            }
            // Liveness watchdog: the camera pushes DUML notifications
            // constantly (~1Hz GeneralStatus and up). If nothing arrives for
            // a long while the link is wedged even if the BLE stack hasn't
            // noticed yet — force a reconnect.
            //
            // RACE (fixed 2026-09-24): lastRxMs is written by the NimBLE host
            // task from notify callbacks, while `now` was read at the top of
            // this tick. A notification landing in between makes lastRxMs a
            // few ms NEWER than `now`, and the plain unsigned `now - lastRxMs`
            // wrapped to ~4294967 s — i.e. "stale" on a link that had just
            // proved it was alive. Snapshot lastRxMs once and treat a
            // negative age as zero. (Latent on the Nano too; the Action 2's
            // 500 ms polling just hit it far more often.)
            const uint32_t lastRx = s.lastRxMs;
            const int32_t  ageSigned = (int32_t)(now - lastRx);
            const uint32_t rxAgeMs = ageSigned > 0 ? (uint32_t)ageSigned : 0;

            if (s.softRecoverAtMs != 0 && (int32_t)(lastRx - s.softRecoverAtMs) >= 0) {
                // Camera answered after the in-place re-auth: recovered.
                DBG("DUML: camera responding again after in-place recovery (%lu this session)",
                    (unsigned long)s.softRecoverCount);
                s.softRecoverAtMs = 0;
            }
            if (rxAgeMs >= DJI_LINK_STALE_MS) {
                if (s.softRecoverOnStale && s.softRecoverAtMs == 0) {
                    s.softRecoverCount++;
                    s.softRecoverAtMs = now;
                    DBG("DUML: No camera traffic for %lu s but BLE link up — "
                        "trying in-place recovery (attempt %lu)",
                        (unsigned long)(rxAgeMs / 1000),
                        (unsigned long)s.softRecoverCount);
                    if (s.hooks && s.hooks->onSoftRecover) s.hooks->onSoftRecover(s);
                    else                                   dumlSendPairingPin(s);
                    break;
                }
                if (s.softRecoverAtMs != 0 &&
                    now - s.softRecoverAtMs < DJI_SOFT_RECOVER_GRACE_MS) {
                    break;  // Still waiting on the in-place re-auth reply
                }
                DBG("DUML: No camera traffic for %lu s%s — forcing reconnect",
                    (unsigned long)(rxAgeMs / 1000),
                    s.softRecoverAtMs ? " (in-place recovery got no reply)" : "");
                s.softRecoverAtMs = 0;
                s.pClient->disconnect();
                s.bleState = BLE_DISCONNECTED;
                break;
            }
            if (now - s.lastKeepAlive >= BLE_KEEPALIVE_INTERVAL_MS) {
                s.lastKeepAlive = now;
                if (s.hooks && s.hooks->onKeepAlive) s.hooks->onKeepAlive(s);
                else                                 dumlSendKeepAlive(s);
            }
            break;
    }
}

void dumlTargetMac(DjiDumlSession &s, const char *mac, const char *logPrefix) {
    if (!mac || !*mac) return;
    dumlStopScan();
    if (s.pClient) {
        if (s.pClient->isConnected()) {
            s.pClient->disconnect();
        } else if (s.bleState == BLE_CONNECTING) {
            // An attempt to the previous target is still in flight: cancel it.
            // onConnectFail moves us to BLE_DISCONNECTED and the doConnect
            // below is picked up on the next tick.
            s.pClient->cancelConnect();
        }
    }
    s.targetAddress    = NimBLEAddress(std::string(mac), BLE_ADDR_PUBLIC);
    s.hasTargetAddress = true;
    s.doConnect        = true;
    DBG("%s: targeting %s (direct connect)", logPrefix, mac);
}