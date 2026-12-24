// Host stand-ins for what configurator_link.cpp needs. Time is a variable.
#pragma once
#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <deque>
#include <string>
using String = std::string;
extern uint32_t g_ms;
inline uint32_t millis() { return g_ms; }
inline int log_printf(const char *, ...) { return 0; }
#define SERIAL_8N1 0
#define PROGMEM
struct FakeSerial {
    std::deque<uint8_t> rx; std::string tx; int room = 128;
    void begin(...) {}
    size_t write(uint8_t b) { tx += (char)b; return 1; }
    void flush() {}
    int available() { return (int)rx.size(); }
    int read() { int b = rx.front(); rx.pop_front(); return b; }
    int availableForWrite() { return room; }
    size_t write(const uint8_t *b, size_t n) { tx.append((const char *)b, n); return n; }
    int printf(const char *, ...) { return 0; }
    int println(const char *) { return 0; }
};
using HardwareSerial = FakeSerial;
extern FakeSerial Serial, Serial1;
struct FakeEsp { uint32_t getFreeHeap() { return 100000; } };
extern FakeEsp ESP;
#define ESP_MAC_BT 0
inline int esp_read_mac(uint8_t *m, int) { m[4] = 0xA1; m[5] = 0xB2; return 0; }
