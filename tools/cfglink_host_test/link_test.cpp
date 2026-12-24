// Host test for src/configurator_link.cpp: who owns the FC UART, and when.
#include "configurator_link.h"
#include "fc_status.h"
#include "settings.h"
#include <NimBLEDevice.h>

uint32_t g_ms = 5000; FakeSerial Serial, Serial1; FakeEsp ESP;
int g_freeMbufs = 12, g_serversMade = 0; NimBLEServer g_server; NimBLEAdvertising g_adv;
static ShutterSettings g_set; static FcTelemetry g_fc; static bool g_usb = false; static int g_osd = 0;
ShutterSettings &settingsGet() { return g_set; }
const FcTelemetry &fcGetTelemetry() { return g_fc; }
bool serialConfigFcUartActive() { return g_usb; }
void osdSlotsInit() { g_osd++; }
void fcStatusFeed(const MspMessage &m) { if (m.payloadSize >= 11) { g_fc.armed = m.payload[6] & 1; g_fc.statusKnown = true; } }

static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static void run(uint32_t ms) {   // main.cpp's loop order, 1 ms per pass
    while (ms--) { g_ms++; configuratorLinkUpdate(); if (configuratorLinkActive()) configuratorLinkPumpFc(); }
}
static void connect(uint16_t h) { NimBLEConnInfo i{h}; g_adv.on = false; g_server.cb->onConnect(&g_server, i); }
static void leave(uint16_t h) { NimBLEConnInfo i{h}; g_server.cb->onDisconnect(&g_server, i, 0); }
static void sub(int c, uint16_t h) { NimBLEConnInfo i{h}; auto *x = g_server.svc.chars[c]; x->cb->onSubscribe(x, i, 1); }
static void app(int c, uint16_t h, const std::string &s) { NimBLEConnInfo i{h}; auto *x = g_server.svc.chars[c]; x->val.assign(s.begin(), s.end()); x->cb->onWrite(x, i); }
static void fc(const std::string &s) { for (char c : s) Serial1.rx.push_back((uint8_t)c); }
static std::string got(int c) { std::string r; for (auto &s : g_server.svc.chars[c]->sent) r += s; g_server.svc.chars[c]->sent.clear(); return r; }
static std::string status(uint8_t cmd, bool armed) {
    std::string p(16, '\0'); p[6] = armed; std::string f = "$M>"; f += (char)p.size(); f += (char)cmd; f += p;
    uint8_t crc = 0; for (size_t i = 3; i < f.size(); i++) crc ^= (uint8_t)f[i]; f += (char)crc; return f;
}

int main() {
    // Off: nothing is registered. Turned on later: needs a restart.
    configuratorLinkInit(); run(2000);
    CHECK(g_serversMade == 0 && !g_adv.on && configuratorLinkState() == CFGLINK_OFF);
    g_set.configuratorLink = true; run(10);
    CHECK(configuratorLinkState() == CFGLINK_NEEDS_REBOOT && !g_adv.on);

    // On, but hidden until the FC has said it is disarmed.
    configuratorLinkInit(); run(3000);
    CHECK(g_serversMade == 1 && !g_adv.on && configuratorLinkState() == CFGLINK_WAIT_FC);
    CHECK(!strcmp(configuratorLinkName(), "FPVShutter A1B2"));
    g_fc.statusKnown = true; g_fc.armed = true; run(2000);
    CHECK(!g_adv.on && configuratorLinkState() == CFGLINK_ARMED);
    g_fc.armed = false; run(1100);
    CHECK(g_adv.on && configuratorLinkState() == CFGLINK_ADVERTISING);
    g_fc.armed = true; run(2); CHECK(!g_adv.on);
    g_fc.armed = false; run(1100); CHECK(g_adv.on);
    g_usb = true; run(2); CHECK(!g_adv.on && configuratorLinkState() == CFGLINK_PAUSED);
    g_usb = false; run(1100); CHECK(g_adv.on);

    // Connecting alone doesn't take the UART; subscribing does.
    connect(1); run(100); CHECK(!configuratorLinkActive());
    fc("late reply to our poll"); sub(1, 1); app(0, 1, "$M<hello"); run(5);
    CHECK(configuratorLinkActive() && configuratorLinkState() == CFGLINK_CONNECTED);
    CHECK(Serial1.tx.empty());                          // settling
    run(100); CHECK(Serial1.tx == "$M<hello" && got(1).empty());

    // FC -> app, on the subscribed characteristic, in MTU-sized pieces.
    std::string big; for (int i = 0; i < 3000; i++) big += (char)(i * 7);
    fc(big); run(50);
    bool sizes = true; for (auto &s : g_server.svc.chars[1]->sent) sizes &= s.size() <= 244;
    CHECK(sizes && g_server.svc.chars[1]->sent.size() == 13); CHECK(got(1) == big && got(0).empty());
    fc("x"); run(10); CHECK(got(1) == "x");             // short reply isn't held back

    // Nothing lost when the BLE stack is busy, or the UART is full.
    g_freeMbufs = 3; fc("abc"); run(50); CHECK(got(1).empty()); g_freeMbufs = 12; run(10); CHECK(got(1) == "abc");
    g_server.svc.chars[1]->ok = false; fc("def"); run(50); g_server.svc.chars[1]->ok = true; run(10); CHECK(got(1) == "def");
    Serial1.tx.clear(); Serial1.room = 0; app(0, 1, "wait"); run(20); CHECK(Serial1.tx.empty());
    Serial1.room = 3; run(5); CHECK(Serial1.tx == "wait"); Serial1.room = 128;

    // A second client is refused and can't inject anything.
    connect(2); CHECK(g_server.dropped.size() == 1 && g_server.dropped[0] == 2);
    Serial1.tx.clear(); app(0, 2, "evil"); leave(2); run(20); CHECK(Serial1.tx.empty() && configuratorLinkActive());

    // Arm state comes from the app's own polling; bad CRC is ignored.
    std::string bad = status(150, true); bad.back() ^= 1; fc(bad); run(20); CHECK(configuratorLinkActive()); got(1);
    fc(status(101, false)); run(20); CHECK(configuratorLinkActive()); got(1);
    fc(status(150, true)); run(20);
    CHECK(!configuratorLinkActive() && g_server.dropped.size() == 2 && g_server.dropped[1] == 1);
    run(100); CHECK(g_server.dropped.size() == 2);      // asked once only
    leave(1); run(1200); CHECK(!g_adv.on); g_fc.armed = false; run(1100); CHECK(g_adv.on);
    CHECK(g_osd == 1); run(6000); CHECK(g_osd == 2);    // OSD text resent twice

    // Fast reconnect with the same handle: old bytes don't leak across.
    connect(1); sub(0, 1); run(100); CHECK(configuratorLinkActive());
    Serial1.room = 0; Serial1.tx.clear(); app(0, 1, "old"); leave(1); connect(1); sub(0, 1); run(1);
    Serial1.room = 128; app(0, 1, "new"); run(100); CHECK(Serial1.tx == "new" && configuratorLinkActive());
    fc("ok"); run(10); CHECK(got(0) == "ok");

    // Turned off mid-session.
    g_set.configuratorLink = false; run(2); CHECK(!configuratorLinkActive() && g_server.dropped.size() == 3);
    leave(1); run(2000); CHECK(!g_adv.on && configuratorLinkState() == CFGLINK_OFF);

    // A client that never subscribes is dropped.
    g_set.configuratorLink = true; run(1100); connect(3); run(14000); CHECK(g_server.dropped.size() == 3);
    run(2000); CHECK(g_server.dropped.size() == 4 && !configuratorLinkActive());

    printf("%d checks, %d failed\n", checks, fails); return fails ? 1 : 0;
}
