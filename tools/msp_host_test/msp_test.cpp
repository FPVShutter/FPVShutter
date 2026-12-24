// Host test: MSP v1 parser with long replies, and the FC board name.
#include "fc_status.h"
#include <Arduino.h>
uint32_t g_ms = 1000; FakeSerial Serial, Serial1; FakeEsp ESP;
static int fails = 0, checks = 0;
#define CHECK(c) do { checks++; if (!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

static std::string frame(uint8_t cmd, const std::string &p) {
    std::string f = "$M>"; f += (char)p.size(); f += (char)cmd; f += p;
    uint8_t crc = 0; for (size_t i = 3; i < f.size(); i++) crc ^= (uint8_t)f[i];
    return f + (char)crc;
}
static int feed(const std::string &f, MspMessage &m) {
    int n = 0; for (char c : f) if (mspParseByte((uint8_t)c, m)) { n++; fcStatusFeed(m); } return n;
}
static std::string pstr(const std::string &s) { return std::string(1, (char)s.size()) + s; }
static std::string board(const std::string &target, const std::string &name) {
    return std::string("S7X2\0\0\2\x0B", 8) + pstr(target) + pstr(name) + pstr("SPBE") + std::string(32, '\xAA') + std::string(15, '\1');
}
int main() {
    MspMessage m;
    fcStatusInit();
    std::string b = board("STM32F7X2", "SPEEDYBEEF7V3");
    CHECK(b.size() > MSP_MAX_PAYLOAD_SIZE);
    CHECK(feed(frame(MSP_BOARD_INFO, b), m) == 1 && m.truncated && m.payloadSize == MSP_MAX_PAYLOAD_SIZE);
    CHECK(!strcmp(fcBoardName(), "SPEEDYBEEF7V3"));
    fcStatusInit(); feed(frame(MSP_BOARD_INFO, board("STM32F405", "")), m); CHECK(!strcmp(fcBoardName(), "STM32F405"));
    fcStatusInit(); feed(frame(MSP_BOARD_INFO, "ABCD"), m); CHECK(!strcmp(fcBoardName(), "ABCD"));
    fcStatusInit(); feed(frame(MSP_BOARD_INFO, board("T", "A\"B\\C")), m); CHECK(!strcmp(fcBoardName(), "A B C"));
    fcStatusInit(); feed(frame(MSP_BOARD_INFO, board("T", std::string(20, 'N'))), m); CHECK(strlen(fcBoardName()) == 20);
    fcStatusInit(); feed(frame(MSP_BOARD_INFO, board("T", std::string(60, 'N'))), m); CHECK(!strcmp(fcBoardName(), "T"));
    // Sizes around the buffer limit, a bad CRC in a long reply, and recovery.
    for (int n : {0, 1, 63, 64, 65, 200, 254}) {
        CHECK(feed(frame(116, std::string(n, 'x')), m) == 1);
        CHECK(m.payloadSize == (n > 64 ? 64 : n) && m.truncated == (n > 64));
    }
    std::string bad = frame(116, std::string(200, 'x')); bad.back() ^= 1; CHECK(feed(bad, m) == 0);
    CHECK(feed(frame(MSP_RC, std::string(32, '\5')), m) == 1 && m.cmd == MSP_RC && !m.truncated && mspGetRcChannel(m, 4) == 0x0505);
    // Lost identity replies are asked for again until they arrive, then no more.
    fcStatusInit(); mspInit(Serial1);
    auto asked = [](uint8_t cmd) { int n = 0; std::string f = std::string("$M<\0", 4) + (char)cmd + (char)cmd;
        for (size_t p = 0; (p = Serial1.tx.find(f, p)) != std::string::npos; p += 6) n++; return n; };
    auto run = [&](uint32_t ms) { Serial1.tx.clear(); while (ms--) { g_ms++; fcStatusUpdate(); if (g_ms % 500 == 0) feed(frame(MSP_STATUS, std::string(11, '\0')), m); } };
    run(1300); CHECK(asked(MSP_API_VERSION) == 1 && asked(MSP_BOARD_INFO) == 1);
    feed(frame(MSP_FC_VARIANT, "BTFL"), m); feed(frame(MSP_FC_VERSION, "\x1a\x0c\x02"), m); feed(frame(MSP_BOARD_INFO, b), m);
    CHECK(!fcApiKnown());                               // API reply was lost
    run(2100); CHECK(asked(MSP_API_VERSION) == 1 && asked(MSP_BOARD_INFO) == 0 && asked(MSP_STATUS) > 0);
    feed(frame(MSP_API_VERSION, std::string("\0\1\x31", 3)), m);
    CHECK(fcUsesFeaturePorts() && !strcmp(fcApiVersion(), "1.49"));
    run(6000); CHECK(asked(MSP_API_VERSION) == 0 && asked(MSP_FC_VARIANT) == 0);
    printf("%d checks, %d failed\n", checks, fails); return fails ? 1 : 0;
}
