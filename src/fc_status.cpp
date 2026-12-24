// ============================================================================
// fc_status.cpp — Flight Controller state polling via MSP
// ============================================================================
//
// Arming detection:
//   MSP_BOXIDS returns the list of active "box" IDs.  Betaflight's ARM box
//   has ID 0; its *position* within the BOXIDS array is the bit index used
//   in MSP_STATUS.flightModeFlags.  This mirrors how OSD devices detect ARM.
// ============================================================================

#include "fc_status.h"

// ──────────────────────────────────────────────────────────────────────────────
// Internal state
// ──────────────────────────────────────────────────────────────────────────────

static FcTelemetry _fc = {false, false, 0, 0, 0, false};

static uint32_t _lastStatusPoll    = 0;
static uint32_t _lastAnalogPoll    = 0;
static uint32_t _lastBoxIdsPoll    = 0;
static uint32_t _lastMspRxTime     = 0;
static int8_t   _armBitIndex       = -1;     // -1 = unknown yet

// One-shot identity fetch state machine
static bool     _identityDone      = false;
static uint32_t _lastIdentityReq   = 0;
static uint8_t  _identityStep      = 0;

static char _apiVersion[10]  = {0};
static uint8_t _apiMajor     = 0;      // 0 = not known yet
static uint8_t _apiMinor     = 0;
static char _variant[6]      = {0};
static char _fwVersion[12]   = {0};
static char _boardName[21]   = {0};   // Betaflight board names are up to 20 chars

// ──────────────────────────────────────────────────────────────────────────────
// Public API
// ──────────────────────────────────────────────────────────────────────────────

void fcStatusInit() {
    _fc.armed   = false;
    _fc.fcAlive = false;
    _fc.statusKnown = false;
    // Reset identity discovery state machine
    _identityDone      = false;
    _identityStep      = 0;
    _armBitIndex       = -1;
    _lastMspRxTime     = 0;
    _lastIdentityReq   = 0;
    // Clear identity strings
    memset(_apiVersion, 0, sizeof(_apiVersion));
    _apiMajor = _apiMinor = 0;
    memset(_variant, 0, sizeof(_variant));
    memset(_fwVersion, 0, sizeof(_fwVersion));
    memset(_boardName, 0, sizeof(_boardName));
}

const FcTelemetry& fcGetTelemetry() { return _fc; }
const char* fcApiVersion()      { return _apiVersion; }
const char* fcVariant()         { return _variant; }
const char* fcFirmwareVersion() { return _fwVersion; }
const char* fcBoardName()       { return _boardName; }

bool fcApiKnown() { return _apiMajor != 0; }

bool fcUsesFeaturePorts() {
    if (_apiMajor == 0) return false;
    return _apiMajor > 1 ||
           (_apiMajor == 1 && _apiMinor >= FC_API_FEATURE_PORTS_MINOR);
}

// ──────────────────────────────────────────────────────────────────────────────
// Feed parsed MSP responses
// ──────────────────────────────────────────────────────────────────────────────

/// Copy `len` characters at `start` into _boardName. Leaves it alone if the
/// text is empty or doesn't fit in the reply. The result goes into JSON, so
/// anything that would need escaping is replaced.
static void readBoardText(const MspMessage &msg, uint16_t start, uint8_t len) {
    if (len == 0 || start + len > msg.payloadSize) return;
    if (len > sizeof(_boardName) - 1) len = sizeof(_boardName) - 1;
    for (uint8_t i = 0; i < len; i++) {
        char c = (char)msg.payload[start + i];
        _boardName[i] = (c < 0x20 || c > 0x7E || c == '"' || c == '\\') ? ' ' : c;
    }
    _boardName[len] = '\0';
}

void fcStatusFeed(const MspMessage &msg) {
    if (!msg.valid || msg.isError) return;
    _lastMspRxTime = millis();

    switch (msg.cmd) {

        case MSP_STATUS: {
            // cycleTime u16 | i2cErrors u16 | sensors u16 | flags u32 | profile u8
            if (msg.payloadSize < 11) break;
            _fc.cycleTimeUs = mspReadU16(msg, 0);
            uint32_t flags  = mspReadU32(msg, 6);

            if (_armBitIndex >= 0) {
                _fc.armed = (flags >> _armBitIndex) & 0x01;
            } else {
                // BOXIDS not received yet — assume the common default (bit 0).
                _fc.armed = flags & 0x01;
            }
            _fc.statusKnown = true;
            break;
        }

        case MSP_ANALOG: {
            // vbat u8 (0.1 V units) | mAhDrawn u16 | rssi u16 | amperage i16
            if (msg.payloadSize < 5) break;
            _fc.vbat10 = msg.payload[0];
            _fc.rssi   = mspReadU16(msg, 3);
            break;
        }

        case MSP_BOXIDS: {
            // Array of active box IDs. Find position of box 0 (= ARM).
            for (uint8_t i = 0; i < msg.payloadSize; i++) {
                if (msg.payload[i] == 0) {
                    if (_armBitIndex != (int8_t)i) {
                        DBG("FC: ARM bit index = %d", i);
                    }
                    _armBitIndex = (int8_t)i;
                    break;
                }
            }
            break;
        }

        case MSP_API_VERSION: {
            if (msg.payloadSize < 3) break;
            _apiMajor = msg.payload[1];
            _apiMinor = msg.payload[2];
            snprintf(_apiVersion, sizeof(_apiVersion), "%u.%u",
                     _apiMajor, _apiMinor);
            DBG("FC: API version %s (%s port model)", _apiVersion,
                fcUsesFeaturePorts() ? "2026.12+ per-feature / CLI msp_N_uart"
                                     : "legacy Ports tab");
            break;
        }

        case MSP_FC_VARIANT: {
            if (msg.payloadSize < 4) break;
            memcpy(_variant, msg.payload, 4);
            _variant[4] = '\0';
            DBG("FC: variant %s", _variant);
            break;
        }

        case MSP_FC_VERSION: {
            if (msg.payloadSize < 3) break;
            snprintf(_fwVersion, sizeof(_fwVersion), "%u.%u.%u",
                     msg.payload[0], msg.payload[1], msg.payload[2]);
            DBG("FC: firmware %s", _fwVersion);
            break;
        }

        case MSP_BOARD_INFO: {
            if (msg.payloadSize < 4) break;
            // identifier[4] | hwRevision u16 | type u8 | capabilities u8 |
            // target name | board name | manufacturer | signature...
            // The names are a length byte followed by the characters. Best
            // available: board name, then target name, then the identifier.
            readBoardText(msg, 0, 4);
            if (msg.payloadSize > 8) {
                uint8_t len = msg.payload[8];
                readBoardText(msg, 9, len);
                uint16_t next = 9 + len;
                if (next < msg.payloadSize) {
                    readBoardText(msg, next + 1, msg.payload[next]);
                }
            }
            DBG("FC: board %s", _boardName);
            break;
        }
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Periodic polling — call from loop()
// ──────────────────────────────────────────────────────────────────────────────

void fcStatusUpdate() {
    uint32_t now = millis();

    // Detect FC link loss: no MSP traffic for > 5 seconds
    bool fcLinkLost = (_lastMspRxTime != 0 && (now - _lastMspRxTime) > 5000);
    
    // Auto-reset identity discovery if FC reboots or link is lost
    if (fcLinkLost && _identityDone) {
        DBG("FC: link lost, resetting identity discovery");
        _identityDone      = false;
        _identityStep      = 0;
        _armBitIndex       = -1;
        _lastIdentityReq   = 0;
        memset(_apiVersion, 0, sizeof(_apiVersion));
        _apiMajor = _apiMinor = 0;
        memset(_variant, 0, sizeof(_variant));
        memset(_fwVersion, 0, sizeof(_fwVersion));
        memset(_boardName, 0, sizeof(_boardName));
    }

    _fc.fcAlive = (_lastMspRxTime != 0 && (now - _lastMspRxTime) <= 2000);

    // Staggered identity queries during the first seconds after boot.
    if (!_identityDone) {
        static const uint8_t kIdentityCmds[] = {
            MSP_API_VERSION, MSP_FC_VARIANT, MSP_FC_VERSION, MSP_BOARD_INFO
        };
        if (now - _lastIdentityReq >= 300) {
            _lastIdentityReq = now;
            mspSendRequest(kIdentityCmds[_identityStep]);
            if (++_identityStep >= sizeof(kIdentityCmds)) {
                _identityDone = true;
                // Kick off regular polls immediately afterwards.
                _lastStatusPoll = _lastAnalogPoll = _lastBoxIdsPoll = 0;
            }
        }
        return;  // Don't interleave regular polls with identity discovery
    }

    // Any of those replies can get lost (the first request after a reset
    // often is), so keep asking for whatever is still missing.
    if (now - _lastIdentityReq >= FC_IDENTITY_RETRY_MS) {
        uint8_t missing = _apiMajor == 0     ? MSP_API_VERSION
                        : _variant[0] == 0   ? MSP_FC_VARIANT
                        : _fwVersion[0] == 0 ? MSP_FC_VERSION
                        : _boardName[0] == 0 ? MSP_BOARD_INFO : 0;
        if (missing) {
            _lastIdentityReq = now;
            mspSendRequest(missing);
        }
    }

    if (now - _lastStatusPoll >= MSP_STATUS_POLL_INTERVAL_MS) {
        _lastStatusPoll = now;
        mspSendRequest(MSP_STATUS);
    }

    if (now - _lastBoxIdsPoll >= MSP_BOXIDS_POLL_INTERVAL_MS) {
        _lastBoxIdsPoll = now;
        mspSendRequest(MSP_BOXIDS);
    }

    if (now - _lastAnalogPoll >= MSP_ANALOG_POLL_INTERVAL_MS) {
        _lastAnalogPoll = now;
        mspSendRequest(MSP_ANALOG);
    }
}
