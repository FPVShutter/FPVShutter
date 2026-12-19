// ============================================================================
// dji_duml_transport.h — Shared DUML-over-BLE transport for the DJI Osmo family
// ============================================================================
// PROTOTYPE — extracted from dji_camera.cpp as part of splitting the DJI
// backend into dji_action_camera.* (untested, assumed-compatible) and
// dji_nano_camera.* (hardware-verified). See PROTOTYPE_NOTES.md.
//
// Packet framing, GATT layout, the connect/auth/keepalive state machine, and
// the pairing handshake are — as far as has been verified — identical across
// the DJI Osmo Action + Nano DUML-over-BLE product line, so this is the one
// place both per-model backends build on. A transport-level fix (reconnect
// timing, pairing edge cases, the FC-UART-passthrough reconnect guard, etc.)
// only has to be made once and both backends get it.
//
// What is deliberately NOT here, because it's genuinely per-model and still
// needs real Action hardware to pin down: device-identification filters
// (name prefixes / MAC OUI), record command opcodes, and telemetry field
// offsets. Those stay in each model's own .cpp.
// ============================================================================

#ifndef DJI_DUML_TRANSPORT_H
#define DJI_DUML_TRANSPORT_H

#include "camera_common.h"
#include "settings.h"
#include <NimBLEDevice.h>

// ──────────────────────────────────────────────────────────────────────────────
// GATT layout — DJI "Camera Control" BLE service. Confirmed identical on the
// Osmo Nano; assumed identical on Action (same as the rest of this file).
// ──────────────────────────────────────────────────────────────────────────────
extern const NimBLEUUID DJI_DUML_SERVICE_UUID;      // 0xFFF0
extern const NimBLEUUID DJI_DUML_CHAR_FFF3;         // Telemetry notify
extern const NimBLEUUID DJI_DUML_CHAR_FFF4;         // Pairing arm + notifications
extern const NimBLEUUID DJI_DUML_CHAR_FFF5;         // DUML commands (WriteNoResponse)
extern const NimBLEUUID DJI_DUML_ADV_SERVICE_UUID;  // Same UUID, advertised form

// BLE Company Identifiers (Bluetooth SIG-assigned to DJI as a company, so
// brand-wide rather than per-model — safe to share):
//   0x08AA = DJI   (little-endian on the wire: 0xAA, 0x08 in adv payload)
//   0xAAF7 = Xtra  (silicon shared by some DJI cameras)
extern const uint8_t DJI_DUML_COMPANY_ID[2];
extern const uint8_t DJI_DUML_XTRA_COMPANY[2];

/// True if `haystack` contains the 2-byte needle anywhere. Used by each
/// model's isXxxDevice() to scan BLE manufacturer-data payloads.
bool dumlBytesContain(const std::string &haystack, const uint8_t *needle);

// ──────────────────────────────────────────────────────────────────────────────
// Per-protocol link hooks. The GATT layer (service 0xFFF0, notify FFF4,
// write FFF5), connect/reconnect policy, auth timeout and liveness watchdog
// are shared by every DJI Osmo camera, but the protocol spoken on top is
// not: the Nano / Action 2 speak DUML (0x55 frames, 07/45 PIN pairing), the
// Action 4 / 5 Pro / 6 and Osmo 360 speak DJI's R SDK (0xAA frames, 0019
// connection handshake). A backend that isn't DUML points
// DjiDumlSession::hooks at one of these; any hook left nullptr (or no hooks
// at all) keeps the original DUML behaviour, so the Nano and Action 2
// backends are untouched.
// ──────────────────────────────────────────────────────────────────────────────
struct DjiDumlSession;
struct DjiLinkHooks {
    /// GATT connected + subscribed; replaces the DUML pairing arm.
    void (*onLinkUp)(DjiDumlSession &s);
    /// Every loop() tick while BLE_AUTHENTICATING; replaces the DUML PIN
    /// send. The shared 30 s auth timeout still applies. The hook sets
    /// s.sessionEstablished + s.bleState = BLE_CONNECTED when done.
    void (*onAuthTick)(DjiDumlSession &s, uint32_t now);
    /// Every BLE_KEEPALIVE_INTERVAL_MS once connected; replaces 00/F1.
    void (*onKeepAlive)(DjiDumlSession &s);
    /// Stale link with softRecoverOnStale set; replaces the PIN re-send.
    void (*onSoftRecover)(DjiDumlSession &s);
};

// ──────────────────────────────────────────────────────────────────────────────
// Session state — one instance per DJI backend (dji_action_camera.cpp and
// dji_nano_camera.cpp each keep their own static DjiDumlSession). Only one
// is ever driven per loop() tick (camera_manager dispatches to exactly one
// active backend), but keeping state in an explicit struct — instead of the
// file-scope statics the original dji_camera.cpp used — is what lets the
// transport functions below be reusable without copy-pasting them.
// ──────────────────────────────────────────────────────────────────────────────
struct DjiDumlSession {
    BleConnectionState bleState = BLE_DISCONNECTED;

    NimBLEClient               *pClient        = nullptr;
    NimBLERemoteCharacteristic *pControlChar   = nullptr;  // fff5
    NimBLERemoteCharacteristic *pTelemetryChar = nullptr;  // fff3
    NimBLERemoteCharacteristic *pAuthChar      = nullptr;  // fff4

    NimBLEAddress targetAddress;
    bool     hasTargetAddress   = false;
    bool     doConnect          = false;
    bool     sessionEstablished = false;
    uint16_t sequenceCounter    = 1;

    uint32_t lastReconnectAttempt = 0;
    uint32_t lastKeepAlive        = 0;
    uint32_t pairingArmedTime     = 0;
    uint32_t authStartMs          = 0;  // When pairing handshake began
    uint32_t lastRxMs             = 0;  // Last inbound DUML notification (ANY traffic)

    // Per-model liveness policy. Defaults reproduce the original (Nano)
    // behaviour exactly: hard reconnect once nothing has arrived for
    // DJI_LINK_STALE_MS.
    //
    // softRecoverOnStale (Action 2): a camera that only ANSWERS queries can
    // go quiet because its DUML session lapsed while the BLE link itself is
    // still fine. Instead of tearing the link down straight away, the
    // watchdog first re-sends the pairing PIN in place (the camera answers
    // "already paired" within ~100 ms and the session resumes), and only
    // does the full disconnect/reconnect if that ALSO gets no reply within
    // DJI_SOFT_RECOVER_GRACE_MS.
    bool     softRecoverOnStale   = false;
    uint32_t softRecoverAtMs      = 0;  // 0 = no in-place recovery in progress
    uint32_t softRecoverCount     = 0;  // diagnostics: recoveries this session

    // Protocol hooks (see DjiLinkHooks). nullptr = DUML (Nano / Action 2).
    const DjiLinkHooks *hooks = nullptr;

    // true = list ALL services (ATT Read By Group Type) before looking up
    // 0xFFF0, instead of NimBLE's by-UUID lookup (ATT Find By Type Value).
    // DJI's own remote demo and Android remotes do a full discovery; the
    // Osmo Action 4 never answered the by-UUID request on the bench and
    // hung up ~4.5 s later. false keeps the Nano / Action 2 path unchanged.
    bool fullServiceDiscovery = false;

    // Async connect bookkeeping (NimBLE 2.x asyncConnect). connectEvent,
    // connectFailReason and mtuDone are written from the NimBLE host task by
    // the per-model client callbacks (via dumlOnConnect / dumlOnConnectFail /
    // dumlOnMtuChange) and read by dumlUpdate() in loop().
    volatile uint8_t connectEvent      = 0;  // DUML_CONN_* below
    volatile int     connectFailReason = 0;
    volatile bool    mtuDone           = false;
    volatile uint32_t linkUpMs         = 0;  // millis() when the link came up
    uint32_t connectStartMs            = 0;  // millis() when connect() was issued

    // A user Scan that arrived while a connect attempt was in flight. The
    // controller can't scan while it's initiating a connection, so the
    // attempt is cancelled first and the scan starts once it has resolved.
    bool                 scanPending          = false;
    NimBLEScanCallbacks *pendingScanCallbacks = nullptr;

    // User-facing error from the last connect attempt. Empty = no error.
    char lastError[48] = "";

    void resetError()            { lastError[0] = '\0'; }
    void setError(const char *m) { strlcpy(lastError, m, sizeof(lastError)); }
};

// Values for DjiDumlSession::connectEvent.
enum : uint8_t {
    DUML_CONN_NONE    = 0,  // no attempt in flight
    DUML_CONN_PENDING = 1,  // connect() issued, waiting on the stack
    DUML_CONN_UP      = 2,  // link established, discovery not done yet
    DUML_CONN_FAILED  = 3,  // attempt failed / timed out / was cancelled
};

/// Plain function-pointer notify callback, matching what NimBLERemoteCharacteristic
/// ::subscribe() accepts. Each per-model file supplies its own static function
/// (NimBLE's callback has no user-data slot, so it can't close over a specific
/// DjiDumlSession — that's why this stays per-model even though most of its
/// BODY can call into the shared helpers below).
typedef void (*DumlNotifyCallback)(NimBLERemoteCharacteristic *pChar, uint8_t *pData,
                                    size_t length, bool isNotify);

// ──────────────────────────────────────────────────────────────────────────────
// Packet framing (byte-identical across the family — pure DUML, no model
// specifics).
// ──────────────────────────────────────────────────────────────────────────────
uint8_t  dumlCrc8(const uint8_t *data, size_t len);
uint16_t dumlCrc16(const uint8_t *data, size_t len);
size_t   dumlBuildPacket(uint8_t *buffer, uint8_t sender, uint8_t receiver,
                          uint16_t msgId, uint8_t flags, uint8_t cmdSet, uint8_t cmdId,
                          const uint8_t *payload, size_t payloadLen);

/// Parsed common DUML frame header (flags/cmdSet/cmdId). Every model's
/// notifyCallback should update session.lastRxMs itself FIRST (any inbound
/// traffic — even a non-DUML frame — proves the link is alive), then call
/// dumlParseHeader(); on false, log the raw bytes (dumlLogNonDuml()) and stop.
struct DumlFrameHeader {
    uint8_t flags;
    uint8_t cmdSet;
    uint8_t cmdId;
};
bool dumlParseHeader(const uint8_t *pData, size_t length, DumlFrameHeader &out);

/// Hex-dumps a non-DUML notification for debugging, matching the original
/// file's behaviour (first 32 bytes only).
void dumlLogNonDuml(const char *charName, const uint8_t *pData, size_t length);

// ──────────────────────────────────────────────────────────────────────────────
// Video format (02/19 "Video Format Get")
// ──────────────────────────────────────────────────────────────────────────────
// Request: app 0x02 -> camera 0x01, flags 0x20, empty payload. The Osmo Nano
// answers twice with the request's sequence number: first a short ack
// (payload 01), then the result:
//   00 | resolution | fps index | 00 00 00 (unknown)
// Resolution and fps index use the SAME enums as DJI's R SDK 1D02 push
// (rsdkResolutionLabel / rsdkFpsFromIdx) — bench-verified on the Nano
// 2026-09-27: 5F 05 = 2.7K 4:3 50, 10 06 = 4K 16:9 60, 5F 06, 2D 06 (2.7K
// 16:9 60), 0A 05 / 0A 06 (1080p 50/60), each matching the camera's menu.
size_t dumlBuildVideoFormatQuery(uint8_t *packet, uint16_t seq);

/// If this frame is the 02/19 result, fill tel.resLabel / aspectLabel / fps
/// and return true. Returns false for the short ack and anything else.
bool dumlApplyVideoFormatReply(const DumlFrameHeader &hdr, const uint8_t *pData,
                               size_t length, CameraTelemetry &tel);

// ──────────────────────────────────────────────────────────────────────────────
// Bench aid: inbound frame discovery log (shared by every DUML backend)
// ──────────────────────────────────────────────────────────────────────────────
// Each backend owns one DumlFrameLog and calls dumlFrameLog() from its
// notifyCallback right after dumlParseHeader(), gated by its own config.h
// flag (DJI_NANO_FRAME_DISCOVERY / DJI_ACTION_FRAME_DISCOVERY):
//   level 1: hex-dump the FIRST frame of each distinct (flags, set, id,
//            sender) type, once per boot/backend init.
//   level 2: also re-dump a type whenever its bytes change. Noisy (a status
//            push with a running counter logs every time) but it's how you
//            find where a setting lives: change it on the camera and see
//            which frame changes.
// Keys beyond DUML_FRAME_LOG_MAX types are ignored. Called from the NimBLE
// host task: a small table scan plus one DBG line per logged frame.
#define DUML_FRAME_LOG_MAX 32

struct DumlFrameLog {
    uint32_t keys[DUML_FRAME_LOG_MAX];
    uint32_t hashes[DUML_FRAME_LOG_MAX];   // FNV-1a of the last logged frame (level 2)
    uint8_t  count = 0;
};

void dumlFrameLogReset(DumlFrameLog &log);
void dumlFrameLog(DumlFrameLog &log, uint8_t level, const char *tag, const char *charName,
                  const uint8_t *pData, size_t length, const DumlFrameHeader &hdr);

// ──────────────────────────────────────────────────────────────────────────────
// Pairing handshake. NOTE: the identifier+token scheme here is commented in
// the original dji_camera.cpp as "hardware-verified by the osmosis project,
// Action 5 Pro / Osmo Nano" — i.e. unlike the record opcode, this piece
// already has an external claim of cross-model verification, not just this
// project's own Nano testing. Treated as shared on that basis.
// ──────────────────────────────────────────────────────────────────────────────
void dumlSendPairingArm(DjiDumlSession &s);
void dumlSendPairingPin(DjiDumlSession &s);
void dumlSendKeepAlive(DjiDumlSession &s);

/// Handles the two pairing-related notification frames (PairingStatus
/// 0x07/0x45 and PairingApproved 0x07/0x46) that are identical regardless of
/// model. Returns true if it consumed the frame — the caller's notifyCallback
/// should return immediately without any further per-model handling of it.
bool dumlHandlePairingFrame(DjiDumlSession &s, const DumlFrameHeader &hdr,
                             const uint8_t *pData, size_t length);

// ──────────────────────────────────────────────────────────────────────────────
// Connection lifecycle
// ──────────────────────────────────────────────────────────────────────────────

/// Starts a NON-BLOCKING connect to s.targetAddress and returns at once
/// (s.bleState = BLE_CONNECTING). dumlUpdate() picks up the result on a
/// later tick: once the link is up (and the MTU exchange has finished, or
/// BLE_MTU_WAIT_MS has passed) it discovers the 0xFFF0 service, subscribes
/// fff4/fff5, sets `modelName` into the shared CameraTelemetry.model field
/// and kicks off the pairing-arm handshake. Returns false (with s.lastError
/// set) only if the stack refused to start the attempt.
bool dumlStartConnect(DjiDumlSession &s, NimBLEClientCallbacks *clientCallbacks);

/// Call these from the per-model NimBLEClientCallbacks. They run on the
/// NimBLE host task and only set flags in `s` for dumlUpdate() to act on.
void dumlOnConnect(DjiDumlSession &s);
void dumlOnMtuChange(DjiDumlSession &s);
/// Returns true if this was a failed connect ATTEMPT (handled here). Returns
/// false if the link had already been handed over to the protocol layer —
/// NimBLE reports a link that dies within its first few connection events
/// through onConnectFail instead of onDisconnect — in which case the caller
/// must run its normal onDisconnect cleanup.
bool dumlOnConnectFail(DjiDumlSession &s, int reason);

/// Stop a discovery scan we started and mark the scan window complete.
/// NimBLE 2.x no longer fires onScanEnd when the app calls stop() itself,
/// so without this scanResults' _scanning flag would stay stuck true and
/// every later Scan request would be rejected as "already scanning".
void dumlStopScan();

/// Base class for the per-model scan callbacks: supplies onScanEnd (the
/// replacement for the old scan-complete function pointer). Derived classes
/// only implement onResult().
class DumlScanCallbacks : public NimBLEScanCallbacks {
  public:
    void onScanEnd(const NimBLEScanResults &results, int reason) override;
};

/// Starts a one-shot 5s discovery scan window with the given scan callback
/// object. Mirrors the duty-cycle/window tuning that keeps the Wi-Fi SoftAP
/// beaconing during scans (40ms window / 100ms interval).
void dumlStartScan(DjiDumlSession &s, NimBLEScanCallbacks *scanCallbacks);

/// Drives the shared state machine for one loop() tick: honours a pending
/// doConnect, direct-reconnects to the registry's active saved MAC of
/// `camType` (skipping discovery entirely — same as the original), handles
/// the scanning→disconnected transition, the pairing-arm→PIN timing + 30s
/// auth timeout, and the connected-state keepalive/staleness watchdog.
///
/// `skipAutoReconnect` suppresses only the *automatic* periodic reconnect
/// (e.g. the R SDK backend's backoff after the camera rejected us); a
/// user-initiated connect (s.doConnect) is never skipped. Connects no longer
/// block loop(), so this is no longer needed as a guard for bench sessions
/// over the FC-UART passthrough.
void dumlUpdate(DjiDumlSession &s, CameraTelemetry &telemetry, CameraType camType,
                 const char *modelName, bool skipAutoReconnect,
                 NimBLEClientCallbacks *clientCallbacks,
                 DumlNotifyCallback notifyCallback);

/// Stop scanning and connect directly to this MAC (user-approved pairing /
/// saved-camera kick). `logPrefix` is just the DBG() tag ("ACTION"/"NANO").
void dumlTargetMac(DjiDumlSession &s, const char *mac, const char *logPrefix);

#endif // DJI_DUML_TRANSPORT_H