#pragma once
#include <Arduino.h>
#include <vector>
#define BLE_HS_CONN_HANDLE_NONE 0xffff
#define BLE_HS_ADV_F_DISC_GEN 2
#define BLE_HS_ADV_F_BREDR_UNSUP 4
namespace NIMBLE_PROPERTY { enum { WRITE = 1, WRITE_NR = 2, NOTIFY = 4 }; }
extern int g_freeMbufs; inline int os_msys_num_free() { return g_freeMbufs; }
struct NimBLEConnInfo { uint16_t h; uint16_t getConnHandle() const { return h; } };
struct NimBLEServer; struct NimBLECharacteristic;
struct NimBLEServerCallbacks { virtual ~NimBLEServerCallbacks() {}
    virtual void onConnect(NimBLEServer *, NimBLEConnInfo &) {} virtual void onDisconnect(NimBLEServer *, NimBLEConnInfo &, int) {} };
struct NimBLECharacteristicCallbacks { virtual ~NimBLECharacteristicCallbacks() {}
    virtual void onWrite(NimBLECharacteristic *, NimBLEConnInfo &) {} virtual void onSubscribe(NimBLECharacteristic *, NimBLEConnInfo &, uint16_t) {} };
using NimBLEAttValue = std::vector<uint8_t>;
struct NimBLECharacteristic { NimBLECharacteristicCallbacks *cb = nullptr; NimBLEAttValue val; std::vector<std::string> sent; bool ok = true;
    void setCallbacks(NimBLECharacteristicCallbacks *c) { cb = c; } NimBLEAttValue getValue() { return val; }
    bool notify(const uint8_t *d, size_t n, uint16_t) { if (!ok) return false; sent.emplace_back((const char *)d, n); return true; } };
struct NimBLEService { std::vector<NimBLECharacteristic *> chars;
    NimBLECharacteristic *createCharacteristic(const char *, uint32_t) { chars.push_back(new NimBLECharacteristic); return chars.back(); } };
struct NimBLEServer { NimBLEServerCallbacks *cb = nullptr; NimBLEService svc; std::vector<uint16_t> dropped; uint16_t mtu = 247;
    NimBLEService *createService(const char *) { return &svc; } void setCallbacks(NimBLEServerCallbacks *c, bool) { cb = c; }
    void advertiseOnDisconnect(bool) {} bool start() { return true; } bool disconnect(uint16_t h) { dropped.push_back(h); return true; }
    void updateConnParams(uint16_t, uint16_t, uint16_t, uint16_t, uint16_t) {} uint16_t getPeerMTU(uint16_t) { return mtu; } };
struct NimBLEUUID { NimBLEUUID(const char *) {} };
struct NimBLEAdvertisementData { void setFlags(int) {} void addServiceUUID(NimBLEUUID) {} void setName(const char *) {} };
struct NimBLEAdvertising { bool on = false; bool isAdvertising() { return on; } bool start() { on = true; return true; } bool stop() { on = false; return true; }
    void enableScanResponse(bool) {} void setAdvertisementData(const NimBLEAdvertisementData &) {} void setScanResponseData(const NimBLEAdvertisementData &) {}
    void setMinInterval(int) {} void setMaxInterval(int) {} };
extern NimBLEServer g_server; extern NimBLEAdvertising g_adv; extern int g_serversMade;
struct NimBLEDevice { static NimBLEServer *createServer() { g_serversMade++; return &g_server; } static NimBLEAdvertising *getAdvertising() { return &g_adv; } };
