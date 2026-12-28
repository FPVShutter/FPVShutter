// ============================================================================
// configurator_link.cpp — Wireless Configurator (Betaflight app over Bluetooth)
// ============================================================================
// Threading: NimBLE callbacks run on the BLE host task. They only set flags
// and push bytes into a stream buffer. Serial1, advertising and notifications
// are only touched from loop().
//
// Written from scratch for FPVShutter (MIT). The official bridge is GPL-3.0;
// only its public BLE interface (Nordic UART, both characteristics writable
// and notifying) is matched, so the app treats the two alike.
// ============================================================================

#include "configurator_link.h"

#include <NimBLEDevice.h>
#include <freertos/FreeRTOS.h>
#include <freertos/stream_buffer.h>
#if ESP_ARDUINO_VERSION_MAJOR >= 3
#include <esp_mac.h>   // esp_read_mac() moved here in ESP-IDF 5 (C6 build)
#endif

#include "config.h"
#include "fc_status.h"
#include "msp_protocol.h"
#include "osd_slots.h"
#include "serial_config.h"
#include "settings.h"

// Nordic UART service. Apps disagree on which characteristic carries which
// direction, so both accept writes and data goes out on whichever one the
// app subscribed to.
#define NUS_SERVICE_UUID "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_CHAR_A_UUID  "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define NUS_CHAR_B_UUID  "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

// ──────────────────────────────────────────────────────────────────────────────
// State
// ──────────────────────────────────────────────────────────────────────────────

static NimBLEServer        *_server = nullptr;   // nullptr = not registered
static StreamBufferHandle_t _toFc   = nullptr;   // app -> FC bytes
static bool     _failed = false;
static char     _name[20] = "";

// Written by the BLE host task, read by loop().
static volatile uint16_t _conn = BLE_HS_CONN_HANDLE_NONE;
static volatile uint32_t _connGen = 0;            // Counts connections: handles get reused
static volatile uint32_t _connectedAt = 0;
static volatile uint32_t _dropped = 0;
static NimBLECharacteristic *volatile _notifyChar = nullptr;

// loop() only.
static bool     _session = false;
static uint16_t _sessionConn = BLE_HS_CONN_HANDLE_NONE;
static uint32_t _sessionGen = 0;
static uint32_t _settleUntil = 0;
static uint32_t _lastAdvTry = 0;
static uint32_t _dropGen = 0;                    // Connection already told to leave
static uint32_t _osdResendAt = 0;                // 0 = nothing due
static uint8_t  _out[CFGLINK_NOTIFY_MAX];        // FC -> app, not sent yet
static size_t   _outLen = 0;
static uint32_t _outLastByteMs = 0;

// ──────────────────────────────────────────────────────────────────────────────
// BLE callbacks (host task)
// ──────────────────────────────────────────────────────────────────────────────

class LinkServerCallbacks : public NimBLEServerCallbacks {
    void onConnect(NimBLEServer *server, NimBLEConnInfo &info) override {
        if (_conn != BLE_HS_CONN_HANDLE_NONE) {   // One app at a time
            server->disconnect(info.getConnHandle());
            return;
        }
        _notifyChar = nullptr;
        _connectedAt = millis();
        _connGen = _connGen + 1;
        _conn = info.getConnHandle();
        // 15-30 ms interval, 4 s supervision timeout: quick enough for MSP
        // while leaving radio time for the camera link.
        server->updateConnParams(info.getConnHandle(), 12, 24, 0, 400);
    }
    void onDisconnect(NimBLEServer *, NimBLEConnInfo &info, int) override {
        if (info.getConnHandle() != _conn) return;
        _notifyChar = nullptr;
        _conn = BLE_HS_CONN_HANDLE_NONE;
    }
};

class LinkCharCallbacks : public NimBLECharacteristicCallbacks {
    void onWrite(NimBLECharacteristic *chr, NimBLEConnInfo &info) override {
        if (info.getConnHandle() != _conn) return;
        NimBLEAttValue v = chr->getValue();
        // BLE is faster than the 115200 UART, so a big paste can fill the
        // buffer. Wait briefly for loop() to drain it before giving up.
        size_t sent = xStreamBufferSend(_toFc, v.data(), v.size(),
                                        pdMS_TO_TICKS(CFGLINK_WRITE_WAIT_MS));
        if (sent < v.size()) _dropped = _dropped + (v.size() - sent);
    }
    void onSubscribe(NimBLECharacteristic *chr, NimBLEConnInfo &info, uint16_t sub) override {
        if (info.getConnHandle() != _conn) return;
        if (sub & 0x0001) {
            _notifyChar = chr;
        } else if (_notifyChar == chr) {
            _notifyChar = nullptr;
        }
    }
};

static LinkServerCallbacks _serverCallbacks;
static LinkCharCallbacks   _charCallbacks;

// ──────────────────────────────────────────────────────────────────────────────
// Arm-state sniffer
// ──────────────────────────────────────────────────────────────────────────────
// Our own MSP polling is paused during a session, so take the arm state from
// the replies to the app's own polling. MSP_STATUS_EX starts with the same
// fields as MSP_STATUS. Everything else is ignored.

static void sniffFcByte(uint8_t b) {
    enum { IDLE, M, DIR, SIZE, CMD, PAYLOAD, CRC };
    static uint8_t st = IDLE, size, cmd, crc, idx;
    static MspMessage msg;
    switch (st) {
        case IDLE: if (b == '$') st = M; break;
        case M:    st = b == 'M' ? DIR : IDLE; break;
        case DIR:  st = b == '>' ? SIZE : IDLE; break;
        case SIZE: size = crc = b; idx = 0; st = CMD; break;
        case CMD:
            cmd = b;
            crc ^= b;
            st = size == 255 ? IDLE : (size ? PAYLOAD : CRC);   // 255 = jumbo frame
            break;
        case PAYLOAD:
            if (idx < sizeof(msg.payload)) msg.payload[idx] = b;
            crc ^= b;
            if (++idx >= size) st = CRC;
            break;
        case CRC:
            st = IDLE;
            if (b == crc && (cmd == MSP_STATUS || cmd == CFGLINK_MSP_STATUS_EX)) {
                msg.cmd = MSP_STATUS;
                msg.payloadSize = size < sizeof(msg.payload) ? size : sizeof(msg.payload);
                msg.isError = false;
                msg.valid = true;
                fcStatusFeed(msg);
            }
            break;
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Setup
// ──────────────────────────────────────────────────────────────────────────────

void configuratorLinkInit() {
    if (!settingsGet().configuratorLink || _server || _failed) return;

    uint32_t heapBefore = ESP.getFreeHeap();

    _toFc = xStreamBufferCreate(CFGLINK_TO_FC_BUF, 1);
    NimBLEServer *server = NimBLEDevice::createServer();
    NimBLEService *svc = server ? server->createService(NUS_SERVICE_UUID) : nullptr;
    if (!_toFc || !svc) {
        _failed = true;
        DBG("CFGLINK: could not create the BLE service");
        return;
    }
    const uint32_t props = NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR |
                           NIMBLE_PROPERTY::NOTIFY;
    svc->createCharacteristic(NUS_CHAR_A_UUID, props)->setCallbacks(&_charCallbacks);
    svc->createCharacteristic(NUS_CHAR_B_UUID, props)->setCallbacks(&_charCallbacks);
    server->setCallbacks(&_serverCallbacks, false);
    server->advertiseOnDisconnect(false);   // configuratorLinkUpdate() decides
    if (!server->start()) {
        _failed = true;
        DBG("CFGLINK: could not start the BLE service");
        return;
    }

    // The last two MAC bytes tell several quads apart in the app's list.
    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_BT);
    snprintf(_name, sizeof(_name), "FPVShutter %02X%02X", mac[4], mac[5]);

    // A 128-bit UUID and the name don't fit in one packet, so the name goes
    // in the scan response.
    NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
    NimBLEAdvertisementData data, scan;
    data.setFlags(BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP);
    data.addServiceUUID(NimBLEUUID(NUS_SERVICE_UUID));
    scan.setName(_name);
    adv->enableScanResponse(true);
    adv->setAdvertisementData(data);
    adv->setScanResponseData(scan);
    adv->setMinInterval(160);   // 100 ms
    adv->setMaxInterval(240);   // 150 ms

    _server = server;
    DBG("CFGLINK: ready as '%s' (used %u bytes of heap, %u free)", _name,
        (unsigned)(heapBefore - ESP.getFreeHeap()), (unsigned)ESP.getFreeHeap());
}

// ──────────────────────────────────────────────────────────────────────────────
// Session
// ──────────────────────────────────────────────────────────────────────────────

static void endSession() {
    if (!_session) return;
    _session = false;
    _outLen = 0;
    uint8_t junk[64];                      // Unsent bytes must not reach the next session
    while (xStreamBufferReceive(_toFc, junk, sizeof(junk), 0) > 0) {}
    // The app often reboots the FC, which clears its custom messages. Slots
    // are only sent when they change, so resend them now, and again once a
    // rebooting FC should be back.
    osdSlotsInit();
    _osdResendAt = millis() + CFGLINK_OSD_RESEND_MS;
    DBG("CFGLINK: app gone, FC UART released (%u bytes dropped, heap %u)",
        (unsigned)_dropped, (unsigned)ESP.getFreeHeap());
}

static void dropClient(const char *why) {
    if (_dropGen == _connGen) return;
    _dropGen = _connGen;
    DBG("CFGLINK: disconnecting app (%s)", why);
    _server->disconnect(_conn);
}

static bool blocked() {
    const FcTelemetry &fc = fcGetTelemetry();
    return !settingsGet().configuratorLink || !fc.statusKnown || fc.armed;
}

void configuratorLinkUpdate() {
    if (!_server) return;

    uint32_t now = millis();
    uint16_t conn = _conn;

    // The app left, or left and came straight back.
    if (_session && (conn == BLE_HS_CONN_HANDLE_NONE || _connGen != _sessionGen)) endSession();

    if (_osdResendAt && !_session && (int32_t)(now - _osdResendAt) >= 0) {
        _osdResendAt = 0;
        osdSlotsInit();
    }

    if (conn == BLE_HS_CONN_HANDLE_NONE) {
        bool want = !blocked() && !serialConfigFcUartActive();
        NimBLEAdvertising *adv = NimBLEDevice::getAdvertising();
        if (!want) {
            if (adv->isAdvertising()) adv->stop();
        } else if (!adv->isAdvertising() && now - _lastAdvTry >= CFGLINK_ADV_RETRY_MS) {
            // Can fail while the camera connection is being set up; retried.
            _lastAdvTry = now;
            adv->start();
        }
        return;
    }

    if (blocked()) {
        dropClient(fcGetTelemetry().armed ? "FC armed" : "not available");
        endSession();
        return;
    }

    if (!_session) {
        if (_dropGen == _connGen) return;
        if (_notifyChar == nullptr) {
            // Something connected but never opened the serial service.
            if (now - _connectedAt > CFGLINK_SUBSCRIBE_TIMEOUT_MS) dropClient("no subscribe");
            return;
        }
        if (serialConfigFcUartActive()) return;   // USB passthrough owns the UART
        _session = true;
        _sessionConn = conn;
        _sessionGen = _connGen;
        _outLen = 0;
        _dropped = 0;
        // Let replies to our own last requests arrive before the app talks.
        _settleUntil = now + CFGLINK_SETTLE_MS;
        DBG("CFGLINK: app connected, FC UART handed over (MTU %u, heap %u)",
            (unsigned)_server->getPeerMTU(conn), (unsigned)ESP.getFreeHeap());
    }

    if ((int32_t)(now - _settleUntil) < 0) return;

    // app -> FC. Only write what the UART can take now, so loop() never blocks.
    int room = Serial1.availableForWrite();
    while (room > 0) {
        uint8_t buf[64];
        size_t n = xStreamBufferReceive(_toFc, buf,
                                        room < (int)sizeof(buf) ? room : sizeof(buf), 0);
        if (n == 0) break;
        Serial1.write(buf, n);
        room -= (int)n;
    }
}

void configuratorLinkPumpFc() {
    if (!_session) return;
    uint32_t now = millis();
    bool settling = (int32_t)(now - _settleUntil) < 0;

    uint16_t mtu = _server->getPeerMTU(_sessionConn);
    size_t max = mtu > 23 ? mtu - 3 : 20;
    if (max > sizeof(_out)) max = sizeof(_out);

    // A few packets per pass keeps loop() responsive. Bytes that don't go out
    // wait in the (enlarged) Serial1 receive buffer.
    for (int i = 0; i < 4; i++) {
        while (_outLen < max && Serial1.available()) {
            uint8_t b = Serial1.read();
            sniffFcByte(b);
            if (settling) continue;               // Reply to one of our own polls
            _out[_outLen++] = b;
            _outLastByteMs = now;
        }
        if (_outLen == 0) return;
        // Send full packets straight away, partial ones once the FC pauses.
        if (_outLen < max && now - _outLastByteMs < CFGLINK_FLUSH_MS) return;

        NimBLECharacteristic *chr = _notifyChar;
        if (!chr || _connGen != _sessionGen) return;
        // Leave some BLE buffers for the camera link.
        if (os_msys_num_free() < CFGLINK_MIN_FREE_MBUFS) return;
        if (!chr->notify(_out, _outLen, _sessionConn)) return;   // Retried next pass
        _outLen = 0;
    }
}

// ──────────────────────────────────────────────────────────────────────────────
// Status
// ──────────────────────────────────────────────────────────────────────────────

bool configuratorLinkActive() { return _session; }

const char *configuratorLinkName() { return _name; }

ConfiguratorLinkState configuratorLinkState() {
    if (!settingsGet().configuratorLink) return CFGLINK_OFF;
    if (_failed)                         return CFGLINK_ERROR;
    if (!_server)                        return CFGLINK_NEEDS_REBOOT;
    if (_session)                        return CFGLINK_CONNECTED;
    if (!fcGetTelemetry().statusKnown)   return CFGLINK_WAIT_FC;
    if (fcGetTelemetry().armed)          return CFGLINK_ARMED;
    if (serialConfigFcUartActive())      return CFGLINK_PAUSED;
    return CFGLINK_ADVERTISING;
}
