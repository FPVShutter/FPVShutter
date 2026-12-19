// ============================================================================
// dji_nano_camera.cpp — DUML-over-BLE backend for the DJI Osmo Nano
// ============================================================================
// PROTOTYPE. Hardware-verified: pairing, start/stop record, and telemetry
// (battery %, recording state, elapsed/remaining record time) all confirmed
// end-to-end against a real Osmo Nano and the Betaflight OSD. Built on the
// shared dji_duml_transport module. See PROTOTYPE_NOTES.md.
// ============================================================================

#include "dji_nano_camera.h"
#include "dji_duml_transport.h"
#include "cam_registry.h"
#include "scan_results.h"
#include "settings.h"
#include "serial_config.h"
#include "dji_rsdk_protocol.h"   // rsdkModeLabel() for 02/80 pData[68]
#include <NimBLEDevice.h>

// ──────────────────────────────────────────────────────────────────────────────
// Internal state
// ──────────────────────────────────────────────────────────────────────────────
static DjiDumlSession  _session;
static CameraTelemetry _telemetry;

static bool     _wasRecording  = false;
static uint32_t _recordStartMs = 0;

static const char *MODEL_NAME = "DJI Osmo Nano";

static DumlFrameLog _frameLog;   // DJI_NANO_FRAME_DISCOVERY bench log

// Video format (resolution / fps) isn't pushed by the Nano; ask for it with
// 02/19 in standby (see dumlApplyVideoFormatReply). It can't change while
// recording, so the last answer stays valid then.
static uint32_t _lastFormatQueryMs = 0;
static bool     _formatKnown       = false;
static bool     _specialMode       = false;   // 02/19 payload[4] == 0x04
static bool     _nextIs6d          = false;   // alternate 02/19 / 02/6D queries
// 02/6D Video Record Mode Get (bench 2026-09-27). The camera always sends a
// short ack (payload 01); only timelapse and hyperlapse follow it with data:
//   00 | mode | 00 | u16 param | ...
//   mode 04 = timelapse (param 20 seen, probably interval in 0.1 s)
//   mode 0B = hyperlapse (param = speed: 0 Auto, 5, 10, 15, 30)
// Normal video, slo-mo and SuperNight get the ack only. So "ack with no data
// within DJI_NANO_6D_SETTLE_MS" means none of the two.
static const uint32_t DJI_NANO_6D_SETTLE_MS = 700;
static uint8_t  _recMode           = 0;       // 0 none, 0x04 timelapse, 0x0B hyperlapse
static uint16_t _recModeParam      = 0;
static bool     _recModeAwaiting   = false;
static uint32_t _recModeAckMs      = 0;
// 02/80 pData[68]: camera mode, same enum as DJI's R SDK (rsdkModeLabel).
// Bench 2026-12-19: 00 slo-mo, 01 video, 02 timelapse, 0A hyperlapse,
// 28 SuperNight. 0xFF = not seen yet (older firmware?): fall back to the
// 02/19 flag + fps + 02/6D logic below.
static uint8_t  _statusMode        = 0xFF;

#if DJI_NANO_GET_PROBE
// Bench aid: cycle through the camera set's "Get" commands (dji-firmware-tools
// dji-dumlv1-camera.lua) and log each reply payload, then only changes.
// 02/19 and 02/6D are left out (already parsed), as are the push-style "Info"
// ids. All of these are gets with an empty payload: nothing gets changed.
static const uint8_t PROBE_IDS[] = {
    0x06, 0x11, 0x13, 0x15, 0x17, 0x1B, 0x1D, 0x1F, 0x21, 0x23, 0x25, 0x27,
    0x29, 0x2B, 0x2D, 0x2F, 0x31, 0x33, 0x35, 0x37, 0x39, 0x3B, 0x3D, 0x3F,
    0x41, 0x43, 0x45, 0x47, 0x49, 0x4B, 0x4D, 0x4F, 0x51, 0x53, 0x55, 0x57,
    0x59, 0x5B, 0x5D, 0x5F, 0x61, 0x63, 0x67, 0x69, 0x6B, 0x6F, 0x70, 0x71,
    0x73, 0x74, 0x75, 0x76, 0x8C, 0x92, 0x94, 0x96, 0x98, 0x99, 0x9C, 0x9E,
    0xA0, 0xA5, 0xA9, 0xAA, 0xAC, 0xAE, 0xB0, 0xB2, 0xB5, 0xB7, 0xBA, 0xBC,
    0xBE, 0xC3, 0xC5, 0xC9, 0xCE, 0xD0, 0xDF, 0xE2, 0xF2, 0xF9,
};
static const size_t PROBE_COUNT = sizeof(PROBE_IDS) / sizeof(PROBE_IDS[0]);
static uint32_t _probeHash[PROBE_COUNT];    // FNV-1a of the last data reply, 0 = none yet
static bool     _probeAcked[PROBE_COUNT];   // a 1-byte reply was logged once
static size_t   _probeNext   = 0;
static uint32_t _probeLastMs = 0;
static uint16_t _probeSweep  = 0;

static int probeIndex(uint8_t id) {
    for (size_t i = 0; i < PROBE_COUNT; i++) if (PROBE_IDS[i] == id) return (int)i;
    return -1;
}

/// Returns true if the frame was a reply to a probed get.
static bool probeHandleReply(const DumlFrameHeader &hdr, const uint8_t *pData, size_t length) {
    if (!(hdr.flags & 0x80) || hdr.cmdSet != 0x02 || length < 14) return false;
    int i = probeIndex(hdr.cmdId);
    if (i < 0) return false;
    const size_t plen = length - 13;              // payload: pData[11] .. CRC
    static char hex[3 * 96 + 1];
    size_t n = 0;
    for (size_t b = 0; b < plen && b < 96; b++)
        n += snprintf(hex + n, sizeof(hex) - n, "%02X ", pData[11 + b]);
    if (plen == 1) {                              // ack or error code only
        if (!_probeAcked[i]) DBG("NANO: probe 02/%02X code %s", hdr.cmdId, hex);
        _probeAcked[i] = true;
        return true;
    }
    uint32_t h = 2166136261u;
    for (size_t b = 0; b < plen; b++) h = (h ^ pData[11 + b]) * 16777619u;
    if (!h) h = 1;
    if (h != _probeHash[i])
        DBG("NANO: probe 02/%02X %s (%u bytes): %s", hdr.cmdId,
            _probeHash[i] ? "CHANGED" : "data", (unsigned)plen, hex);
    _probeHash[i] = h;
    return true;
}

static void probeTick() {
    if (!djiNanoIsReady() || _telemetry.state == CAM_STATE_RECORDING) return;
    if (serialConfigFcUartActive()) return;
    uint32_t now = millis();
    if (now - _probeLastMs < DJI_NANO_GET_PROBE_GAP_MS) return;
    if (!_session.pControlChar || !_session.pControlChar->canWriteNoResponse()) return;
    _probeLastMs = now;
    uint8_t packet[32];
    size_t len = dumlBuildPacket(packet, 0x02, 0x01, _session.sequenceCounter++,
                                 0x20, 0x02, PROBE_IDS[_probeNext], nullptr, 0);
    _session.pControlChar->writeValue(packet, len, false);
    if (++_probeNext >= PROBE_COUNT) {
        _probeNext = 0;
        DBG("NANO: probe sweep %u done", ++_probeSweep);
    }
}
#endif

#if DJI_NANO_STATUS_DIFF
// Bench aid: log which 02/80 payload bytes changed since the last push, as
// "[offset] old->new". Change one camera setting at a time and watch.
static uint8_t  _lastStatus[80];
static size_t   _lastStatusLen     = 0;

static void statusDiffLog(const uint8_t *pData, size_t length) {
    if (length > sizeof(_lastStatus)) length = sizeof(_lastStatus);
    const size_t end = length - 2;                    // skip the CRC16
    if (_lastStatusLen == length) {
        static char buf[256];
        size_t n = 0;
        for (size_t i = 11; i < end && n < sizeof(buf) - 16; i++) {
            if (pData[i] != _lastStatus[i])
                n += snprintf(buf + n, sizeof(buf) - n, " [%u] %02X->%02X",
                              (unsigned)i, _lastStatus[i], pData[i]);
        }
        if (n) DBG("NANO: 02/80 diff:%s", buf);
    } else {
        DBG("NANO: 02/80 baseline (%u bytes)", (unsigned)length);
    }
    memcpy(_lastStatus, pData, length);
    _lastStatusLen = length;
}
#endif

/// MODE element text. Current firmware (bench 2026-12-19): 02/80 pData[68]
/// is the camera mode in the R SDK enum, so rsdkModeLabel() gives the label
/// directly (00 SLOMO, 01 VIDEO, 02 TLAPSE, 0A HLAPSE, 28 NIGHT). Work mode
/// 00 (pData[15]) is PHOTO, except in timelapse, which also reports 00.
/// Fallback until the first 02/80 mode byte arrives: fps > 60 -> SLOMO,
/// 02/6D data 04 / 0B -> TLAPSE / HLAPSE, otherwise VIDEO (never NIGHT: the
/// 02/19 "special" flag is 04 for plain video on current firmware).
static void updateModeLabel() {
    const char *m = "";
    if (_statusMode != 0xFF) {
        // Timelapse also reports work mode 00 (photo), so let its mode win.
        if (_telemetry.captureMode == 0x00 && _statusMode != 0x02) m = "PHOTO";
        else                                                     m = rsdkModeLabel(_statusMode);
    }
    if (m[0]) {
        // 02/80 mode byte answered it.
    } else if (_specialMode && _recMode == 0x04) {
        m = "TLAPSE";
    } else if (_telemetry.captureMode == 0x00) {
        m = "PHOTO";
    } else if (_telemetry.captureMode == 0x01) {
        // No 02/80 mode byte yet (e.g. right after connecting). The 02/19
        // flag is 04 for every video mode on current firmware, so it can't
        // tell SuperNight from video: default to VIDEO rather than guess NIGHT.
        if (_telemetry.fps > 60)            m = "SLOMO";
        else if (_recMode == 0x04)          m = "TLAPSE";
        else if (_recMode == 0x0B)          m = "HLAPSE";
        else                                m = "VIDEO";
    }
    strlcpy(_telemetry.modeLabel, m, sizeof(_telemetry.modeLabel));
}

/// Handles both 02/6D replies. Returns true if the frame was one.
static bool applyRecordModeReply(const DumlFrameHeader &hdr, const uint8_t *pData, size_t length) {
    if (!(hdr.flags & 0x80) || hdr.cmdSet != 0x02 || hdr.cmdId != 0x6D || length < 14) return false;
    if (pData[11] == 0x01 && length < 16) {          // short ack: data may follow
        _recModeAwaiting = true;
        _recModeAckMs    = millis();
        return true;
    }
    if (pData[11] == 0x00 && length >= 17) {
        uint8_t mode = pData[12];
        uint16_t param = pData[14] | (pData[15] << 8);
        if (mode != _recMode || param != _recModeParam)
            DBG("NANO: record mode 0x%02X param %u", mode, param);
        _recMode         = mode;
        _recModeParam    = param;
        _recModeAwaiting = false;
        updateModeLabel();
    }
    return true;
}

static void formatQueryTick() {
    uint32_t now = millis();
    // An ack with no data after it: not timelapse / hyperlapse.
    if (_recModeAwaiting && now - _recModeAckMs > DJI_NANO_6D_SETTLE_MS) {
        _recModeAwaiting = false;
        if (_recMode) { _recMode = 0; updateModeLabel(); }
    }

    if (!djiNanoIsReady() || _telemetry.state == CAM_STATE_RECORDING) return;
    if (serialConfigFcUartActive()) return;          // keep the bench link quiet
    // 02/6D is only needed to tell SuperNight / timelapse / hyperlapse apart;
    // when it is, alternate it with 02/19 so each still runs every poll period.
    const bool want6d = _statusMode == 0xFF && _specialMode && _telemetry.fps <= 60;
    uint32_t every = !_formatKnown ? 1000
                   : want6d ? DJI_NANO_FORMAT_POLL_MS / 2 : DJI_NANO_FORMAT_POLL_MS;
    if (_lastFormatQueryMs && now - _lastFormatQueryMs < every) return;
    _lastFormatQueryMs = now ? now : 1;
    if (!_session.pControlChar || !_session.pControlChar->canWriteNoResponse()) return;
    uint8_t packet[32];
    size_t len;
    if (want6d && _nextIs6d) {
        len = dumlBuildPacket(packet, 0x02, 0x01, _session.sequenceCounter++, 0x20, 0x02, 0x6D, nullptr, 0);
    } else {
        len = dumlBuildVideoFormatQuery(packet, _session.sequenceCounter++);
    }
    _nextIs6d = !_nextIs6d;
    _session.pControlChar->writeValue(packet, len, false);
}

// ──────────────────────────────────────────────────────────────────────────────
// Forward declarations
// ──────────────────────────────────────────────────────────────────────────────
void        djiNanoStartScan();
static void notifyCallback(NimBLERemoteCharacteristic *pChar, uint8_t *pData,
                            size_t length, bool isNotify);
static bool isDjiNanoDevice(const NimBLEAdvertisedDevice *device);

// ──────────────────────────────────────────────────────────────────────────────
// BLE Callbacks
// ──────────────────────────────────────────────────────────────────────────────
class NanoClientCallbacks : public NimBLEClientCallbacks {
    // Async connect (NimBLE 2.x): onConnect fires when the link comes up,
    // before GATT discovery — dumlUpdate() finishes the connect in loop().
    void onConnect(NimBLEClient *pClient) override {
        DBG("NANO: Connected to camera");
        dumlOnConnect(_session);
    }
    void onMTUChange(NimBLEClient *pClient, uint16_t mtu) override {
        dumlOnMtuChange(_session);
    }
    void onConnectFail(NimBLEClient *pClient, int reason) override {
        // A link that dies in its first few connection events is reported
        // here instead of onDisconnect — clean up the same way if so.
        if (!dumlOnConnectFail(_session, reason)) onDisconnect(pClient, reason);
    }
    void onDisconnect(NimBLEClient *pClient, int reason) override {
        DBG("NANO: Disconnected from camera");
        _session.bleState = BLE_DISCONNECTED;
        _session.sessionEstablished = false;
        _session.pControlChar   = nullptr;
        _session.pTelemetryChar = nullptr;
        _session.pAuthChar      = nullptr;
        _telemetry.dataValid = false;
        _telemetry.state     = CAM_STATE_UNKNOWN;
    }
};
static NanoClientCallbacks _clientCallbacks;

class NanoAdvertisedDeviceCallbacks : public DumlScanCallbacks {
    void onResult(const NimBLEAdvertisedDevice *advertisedDevice) override {
        bool isMatched = isDjiNanoDevice(advertisedDevice);
        if (!isMatched && scanResultsIsShowAll()) {
            std::string addr = advertisedDevice->getAddress().toString();
            isMatched = !addr.empty();
        }
        if (!isMatched) return;

        std::string macStr  = advertisedDevice->getAddress().toString();
        std::string nameStr = advertisedDevice->haveName()
                              ? advertisedDevice->getName() : "";
        int8_t rssi = advertisedDevice->getRSSI();

        scanResultsAdd(CAMERA_DJI_NANO, macStr.c_str(), nameStr.c_str(), rssi, isMatched);
        camRegistryRemember(CAMERA_DJI_NANO, macStr.c_str(), nameStr.c_str());

        if (camRegistryMayAutoConnect(CAMERA_DJI_NANO, macStr.c_str())) {
            dumlStopScan();
            _session.targetAddress    = advertisedDevice->getAddress();
            _session.hasTargetAddress = true;
            _session.doConnect        = true;
        }
    }
};
static NanoAdvertisedDeviceCallbacks _scanCallbacks;

// ──────────────────────────────────────────────────────────────────────────────
// Device identification — RENAME-PROOF
// ──────────────────────────────────────────────────────────────────────────────
// Name prefixes: "Osmo Nano" etc. added here — the previous combined
// dji_camera.cpp had NO Nano name entries at all, so a real Nano only ever
// matched via MAC OUI / service UUID / manufacturer ID. Adding the name
// signal is cheap and makes matching more robust/readable.
//
// The OUI list below is kept IDENTICAL to dji_action_camera.cpp's, on
// purpose: it's how this project's real Nano has been matching in practice,
// and it's unknown whether these OUIs are Nano-specific, Action-specific, or
// shared across DJI's camera line (likely, since OUIs are usually tied to a
// shared radio module/vendor, not a specific consumer product). Splitting
// this without real Action hardware to test against risks silently breaking
// the Nano's already-working auto-detect — safer to over-match on both
// files for now and narrow it once Action hardware is available.
static const char *DJI_NANO_NAME_PREFIXES[] = {
    "Osmo Nano", "DJI Nano", "OSMO NANO", "DJI OSMO NANO", "OsmoNano",
};
static const size_t DJI_NANO_NAME_PREFIX_COUNT =
    sizeof(DJI_NANO_NAME_PREFIXES) / sizeof(DJI_NANO_NAME_PREFIXES[0]);

static const char *DJI_NANO_OUI_PREFIXES[] = {
    "34:d2:62", "60:60:1f", "ec:9e:ea",
};
static const size_t DJI_NANO_OUI_COUNT =
    sizeof(DJI_NANO_OUI_PREFIXES) / sizeof(DJI_NANO_OUI_PREFIXES[0]);

static bool isDjiNanoDevice(const NimBLEAdvertisedDevice *device) {
    if (settingsGet().scanAll) {
        std::string addr = device->getAddress().toString();
        return !addr.empty();
    }

    // Signal 1: name prefix match.
    if (device->haveName()) {
        std::string name = device->getName();
        for (size_t i = 0; i < DJI_NANO_NAME_PREFIX_COUNT; i++) {
            if (name.find(DJI_NANO_NAME_PREFIXES[i]) != std::string::npos) return true;
        }
    }

    // Signal 2: MAC OUI match.
    std::string addr = device->getAddress().toString();
    for (size_t i = 0; i < DJI_NANO_OUI_COUNT; i++) {
        if (addr.rfind(DJI_NANO_OUI_PREFIXES[i], 0) == 0) return true;
    }

    // Signal 3: advertised service UUID 0xFFF0 (shared — see transport module).
    if (device->isAdvertisingService(DJI_DUML_ADV_SERVICE_UUID)) return true;

    // Signal 4: manufacturer data contains DJI / Xtra company id (shared).
    std::string mfr = device->getManufacturerData();
    if (!mfr.empty()) {
        if (dumlBytesContain(mfr, DJI_DUML_COMPANY_ID))   return true;
        if (dumlBytesContain(mfr, DJI_DUML_XTRA_COMPANY)) return true;
    }

    return false;
}

// ──────────────────────────────────────────────────────────────────────────────
// Notification Callback
// ──────────────────────────────────────────────────────────────────────────────
static void notifyCallback(NimBLERemoteCharacteristic *pChar, uint8_t *pData,
                            size_t length, bool isNotify) {
    const char *charName = (pChar == _session.pAuthChar) ? "FFF4" : "FFF5";
    _session.lastRxMs = millis();  // Any inbound traffic proves the link is alive

    DumlFrameHeader hdr;
    if (!dumlParseHeader(pData, length, hdr)) {
        dumlLogNonDuml(charName, pData, length);
        return;
    }

    dumlFrameLog(_frameLog, DJI_NANO_FRAME_DISCOVERY, "NANO", charName, pData, length, hdr);

    if (dumlApplyVideoFormatReply(hdr, pData, length, _telemetry)) {
        if (!_formatKnown) DBG("NANO: video format %s %s %ufps", _telemetry.resLabel,
                               _telemetry.aspectLabel, _telemetry.fps);
        _formatKnown = true;
        if (length >= 17) {
            _specialMode = pData[16] == 0x04;
            if (!_specialMode) { _recMode = 0; _recModeAwaiting = false; }
            updateModeLabel();
        }
        return;
    }
    if (applyRecordModeReply(hdr, pData, length)) return;
#if DJI_NANO_GET_PROBE
    if (probeHandleReply(hdr, pData, length)) return;
#endif

    if (dumlHandlePairingFrame(_session, hdr, pData, length)) return;

    // Record-control response (flags=0xC0, set=0x02, id=0x02): first
    // payload byte is the camera's reply code (MEDIA_PROTOCOL.md):
    //   00 = OK, d8 = resource busy, d9 = wrong state, df = wrong param,
    //   e3 = bad param, e0 = not supported, silence = receiver missing.
    if (hdr.flags == 0xC0 && hdr.cmdSet == 0x02 && hdr.cmdId == 0x02 && length >= 12) {
        uint8_t reply = pData[11];
        switch (reply) {
            case 0x00: DBG("NANO: record command OK"); break;
            case 0xd8: DBG("NANO: record cmd: resource not ready"); break;
            case 0xd9: DBG("NANO: record cmd: wrong state (already rec?)"); break;
            case 0xdf: DBG("NANO: record cmd: wrong parameter"); break;
            case 0xe3: DBG("NANO: record cmd: bad/missing parameter"); break;
            case 0xe0: DBG("NANO: record cmd: NOT SUPPORTED by camera"); break;
            default:   DBG("NANO: record cmd reply 0x%02X", reply); break;
        }
    }

    // General Status Push (flags=0x00, set=0x02, id=0x80). HARDWARE-VERIFIED.
    // pData[11]: 0x01 idle, 0x41 arming/starting, 0x81 recording (bit 0x80 =
    // active). pData[15]: 0x01 video mode, 0x00 photo mode (unused on this
    // build — FPV-only, photo mode deliberately left unparsed).
    // pData[16:19] LE: card total MB, pData[20:23] LE: card free MB (the
    // "SD Card Total / Free Size" fields of DJI's Camera State Info).
    // pData[28:29] LE: estimated remaining record time (standby only).
    if (hdr.flags == 0x00 && hdr.cmdSet == 0x02 && hdr.cmdId == 0x80 && length >= 30) {
#if DJI_NANO_STATUS_DIFF
        statusDiffLog(pData, length);
#endif
        _telemetry.dataValid = true;

        uint8_t recByte     = pData[11];
        bool    isRecording = (recByte & 0x80) != 0;

        if (isRecording)           _telemetry.state = CAM_STATE_RECORDING;
        else if (recByte == 0x01)  _telemetry.state = CAM_STATE_STANDBY;
        // 0x41 (arming) intentionally left as previous state — too brief to act on yet.

        // Edge-detect standby -> recording so the elapsed-time clock starts
        // from the moment recording actually began, not from whenever the
        // Web UI next polls /api/status.
        if (isRecording && !_wasRecording) {
            _recordStartMs = millis();
        }
        _wasRecording = isRecording;

        _telemetry.captureMode = pData[15];
        uint32_t freeMb = (uint32_t)pData[20] | ((uint32_t)pData[21] << 8) |
                          ((uint32_t)pData[22] << 16) | ((uint32_t)pData[23] << 24);
        if (freeMb != _telemetry.freeMb)
            DBG("NANO: card free %lu MB", (unsigned long)freeMb);
        _telemetry.freeMb      = freeMb;
        _telemetry.storageRaw  = freeMb > 0xFFFF ? 0xFFFF : (uint16_t)freeMb;
        if (length >= 71 && pData[68] != _statusMode) {
            DBG("NANO: 02/80 camera mode 0x%02X", pData[68]);
            _statusMode = pData[68];
        }
        // Camera work mode for the OSD MODE element (hardware-verified:
        // 0x01 video, 0x00 photo). Resolution / fps aren't in this push.
        updateModeLabel();   // + slo-mo / SuperNight flag from the 02/19 reply

        if (isRecording) {
            // While recording: locally-tracked ELAPSED time (camera doesn't
            // push this directly — pData[28:29] goes stale/irrelevant here).
            _telemetry.recTimeSeconds = (uint16_t)((millis() - _recordStartMs) / 1000);
        } else {
            // Standby: camera's own estimated REMAINING record time.
            _telemetry.recTimeSeconds = pData[28] | (pData[29] << 8);
        }
    }

    // Battery Status Push (flags=0x00, set=0x0D, id=0x02). HARDWARE-VERIFIED.
    // pData[31]: battery % — confirmed against real drain across sessions.
    if (hdr.flags == 0x00 && hdr.cmdSet == 0x0D && hdr.cmdId == 0x02 && length >= 32) {
        _telemetry.batteryPercent = pData[31];
        _telemetry.dataValid = true;
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Public API
// ──────────────────────────────────────────────────────────────────────────────
void djiNanoInit() {
    DBG("NANO: Backend ready (NimBLE stack shared)");
    _session   = DjiDumlSession();
    _telemetry = CameraTelemetry();
    dumlFrameLogReset(_frameLog);
    _lastFormatQueryMs = 0;
    _formatKnown       = false;
    _specialMode       = false;
    _statusMode        = 0xFF;
#if DJI_NANO_STATUS_DIFF
    _lastStatusLen     = 0;
#endif
#if DJI_NANO_GET_PROBE
    memset(_probeHash, 0, sizeof(_probeHash));
    memset(_probeAcked, 0, sizeof(_probeAcked));
    _probeNext = 0; _probeLastMs = 0; _probeSweep = 0;
#endif
    _nextIs6d          = false;
    _recMode           = 0;
    _recModeParam      = 0;
    _recModeAwaiting   = false;
}

void djiNanoUpdate() {
    dumlUpdate(_session, _telemetry, CAMERA_DJI_NANO, MODEL_NAME,
               false, &_clientCallbacks, notifyCallback);
    formatQueryTick();
#if DJI_NANO_GET_PROBE
    probeTick();
#endif
}

void djiNanoStartScan() {
    dumlStartScan(_session, &_scanCallbacks);
}

bool djiNanoSendStartRecord() {
    if (_session.bleState != BLE_CONNECTED || !_session.sessionEstablished) return false;

    uint8_t packet[32];
    uint8_t payload[] = {0x01}; // 1 = Start

    // Hardware-verified against the Osmo Nano: CmdSet 0x02, CmdId 0x02,
    // payload 0x01 = start.
    size_t len = dumlBuildPacket(packet, 0x02, 0x01, _session.sequenceCounter++,
                                  0x40, 0x02, 0x02, payload, sizeof(payload));

    if (_session.pControlChar && _session.pControlChar->canWriteNoResponse()) {
        _session.pControlChar->writeValue(packet, len, false);
        DBG("NANO: Sent Start Record to FFF5");
        return true;
    }
    return false;
}

bool djiNanoSendStopRecord() {
    if (_session.bleState != BLE_CONNECTED || !_session.sessionEstablished) return false;

    uint8_t packet[32];
    uint8_t payload[] = {0x00}; // 0 = Stop

    size_t len = dumlBuildPacket(packet, 0x02, 0x01, _session.sequenceCounter++,
                                  0x40, 0x02, 0x02, payload, sizeof(payload));

    if (_session.pControlChar && _session.pControlChar->canWriteNoResponse()) {
        _session.pControlChar->writeValue(packet, len, false);
        DBG("NANO: Sent Stop Record to FFF5");
        return true;
    }
    return false;
}

BleConnectionState djiNanoGetState() { return _session.bleState; }
const CameraTelemetry& djiNanoGetTelemetry() { return _telemetry; }
bool djiNanoIsReady() { return (_session.bleState == BLE_CONNECTED) && _session.sessionEstablished; }
const char* djiNanoGetLastError() { return _session.lastError; }

void djiNanoTargetMac(const char *mac) {
    dumlTargetMac(_session, mac, "NANO");
}