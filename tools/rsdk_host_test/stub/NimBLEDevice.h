#pragma once
// Minimal host-side stand-in for NimBLE-Arduino 2.x (only what the R SDK
// backend + shared DJI transport use). Connects are asynchronous like the
// real library: connect(..., asyncConnect=true) returns at once and the
// outcome arrives through NimBLEClientCallbacks. g_connectMode picks it:
//   CONNECT_INSTANT - onConnect + onMTUChange fire inside connect() (a camera
//                     that is on and in range)
//   CONNECT_PENDING - nothing happens until the test calls failPendingConnect()
//                     or the code under test calls cancelConnect() (a camera
//                     that is off)
#include <Arduino.h>
#include <string>
#include <vector>
#define BLE_ADDR_PUBLIC 0
#define BLE_HS_IO_NO_INPUT_OUTPUT 3
#define BLE_ERR_REM_USER_CONN_TERM 0x13
typedef int esp_power_level_t;
enum { ESP_PWR_LVL_N9, ESP_PWR_LVL_N0, ESP_PWR_LVL_P9 };
enum { CONNECT_INSTANT, CONNECT_PENDING };
inline int ble_gap_conn_active(){return 0;} inline int ble_gap_conn_cancel(){return 0;}
class NimBLEUUID { public: NimBLEUUID(const char*){} NimBLEUUID(uint16_t){} std::string toString() const {return "0xfff0";} };
class NimBLEAddress { public: NimBLEAddress(){} NimBLEAddress(const std::string&, uint8_t){} std::string toString() const {return "aa:bb:cc:dd:ee:ff";} };
class NimBLERemoteCharacteristic;
typedef void (*notify_callback)(NimBLERemoteCharacteristic*,uint8_t*,size_t,bool);
extern std::vector<std::vector<uint8_t>> g_writes; extern notify_callback g_notify;
extern int g_disconnects, g_connectMode, g_connectCalls, g_cancels;
class NimBLERemoteCharacteristic { public: bool canWrite() const {return 1;} bool canWriteNoResponse() const {return 1;} bool canNotify() const {return 1;}
  bool writeValue(const uint8_t*d,size_t n,bool=false) const {g_writes.emplace_back(d,d+n);return 1;}
  bool subscribe(bool, notify_callback cb, bool=true) const {g_notify=cb;return 1;} };
class NimBLERemoteService { public: NimBLERemoteCharacteristic* getCharacteristic(const NimBLEUUID&){static NimBLERemoteCharacteristic c; return &c;}
  NimBLEUUID getUUID() const {return NimBLEUUID("0000fff0-0000-1000-8000-00805f9b34fb");} };
class NimBLEConnInfo { public: bool isEncrypted() const {return 0;} bool isAuthenticated() const {return 0;} bool isBonded() const {return 0;} };
class NimBLEClient;
class NimBLEClientCallbacks { public: virtual ~NimBLEClientCallbacks(){}
  virtual void onConnect(NimBLEClient*){} virtual void onConnectFail(NimBLEClient*, int){}
  virtual void onDisconnect(NimBLEClient*, int){} virtual void onAuthenticationComplete(NimBLEConnInfo&){}
  virtual void onMTUChange(NimBLEClient*, uint16_t){} };
class NimBLEClient { public:
  NimBLEClientCallbacks* cb=nullptr; bool connected=false; bool pending=false;
  void setClientCallbacks(NimBLEClientCallbacks* c,bool=true){cb=c;} void setConnectTimeout(uint32_t){}
  bool connect(const NimBLEAddress&, bool=true, bool async=false, bool=true){
    g_connectCalls++; if(connected||pending) return false;
    if(g_connectMode==CONNECT_INSTANT){ connected=true; if(async){cb->onConnect(this); cb->onMTUChange(this,256);} return true; }
    pending=true; return true; }
  bool cancelConnect(){ g_cancels++; if(pending){ pending=false; cb->onConnectFail(this, 13); } return true; }
  void failPendingConnect(int reason=13){ if(pending){ pending=false; cb->onConnectFail(this, reason); } }
  int getLastError() const {return 0;}
  bool secureConnection(bool=false) const {return true;}
  bool isConnected() const {return connected;}
  bool disconnect(uint8_t=BLE_ERR_REM_USER_CONN_TERM){ g_disconnects++; connected=false; return true; }
  NimBLERemoteService* getService(const NimBLEUUID&){static NimBLERemoteService sv; return &sv;}
  const std::vector<NimBLERemoteService*>& getServices(bool=false){static std::vector<NimBLERemoteService*> v{getService(NimBLEUUID(""))}; return v;} };
class NimBLEAdvertisedDevice { public: NimBLEAddress getAddress() const {return {};} bool haveName() const {return 1;} std::string getName() const {return "";} int8_t getRSSI() const {return -50;}
  std::string getManufacturerData(uint8_t=0) const {return "";} bool isAdvertisingService(const NimBLEUUID&) const {return 0;} };
class NimBLEScanResults { public: int getCount() const {return 0;} };
class NimBLEScanCallbacks { public: virtual ~NimBLEScanCallbacks(){} virtual void onDiscovered(const NimBLEAdvertisedDevice*){}
  virtual void onResult(const NimBLEAdvertisedDevice*){} virtual void onScanEnd(const NimBLEScanResults&, int){} };
class NimBLEScan { public: void setScanCallbacks(NimBLEScanCallbacks*,bool=false){} void setActiveScan(bool){} void setInterval(uint16_t){} void setWindow(uint16_t){}
  void setMaxResults(uint8_t){} bool start(uint32_t, bool=false, bool=true){return 1;} bool isScanning(){return 0;} bool stop(){return 1;} };
class NimBLEDevice { public: static void init(const std::string&){} static bool setPowerLevel(esp_power_level_t){return 1;} static void setSecurityAuth(bool,bool,bool){}
  static void setSecurityIOCap(uint8_t){} static NimBLEScan* getScan(){static NimBLEScan s; return &s;}
  static NimBLEClient* createClient(){ extern NimBLEClient* g_lastClient; g_lastClient=new NimBLEClient; return g_lastClient; }
  static std::vector<NimBLEClient*> getConnectedClients(){return {};} static NimBLEAddress getAddress(){return {};} };
