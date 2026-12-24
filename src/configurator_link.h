// ============================================================================
// configurator_link.h — Wireless Configurator (Betaflight app over Bluetooth)
// ============================================================================
// PROTOTYPE, off by default. Lets the Betaflight app connect to the FC over
// Bluetooth through this board, for FCs with no Bluetooth or where the
// onboard one has had to be turned off.
//
// The board advertises the Nordic UART service, which the app already knows,
// and passes raw bytes between it and the FC UART (Serial1). It does the same
// job as the official "Betaflight Bridge" but over the FC's MSP UART rather
// than its USB port, so it can't put the FC in DFU mode to flash it.
//
// Rules while in use:
//   • One app at a time. The camera keeps its own BLE connection.
//   • The app owns the FC UART: MSP polling and OSD pushes pause, so the
//     record switch, record-on-arm and OSD text are frozen until it leaves.
//   • Never while armed: no advertising, and an open session is dropped.
//   • There is no pairing or password (same as the official bridge).
// ============================================================================

#ifndef CONFIGURATOR_LINK_H
#define CONFIGURATOR_LINK_H

#include <Arduino.h>

/// Shown in the Web UI / bench console. Values are part of the status JSON.
enum ConfiguratorLinkState : uint8_t {
    CFGLINK_OFF          = 0,   // Setting is off
    CFGLINK_NEEDS_REBOOT = 1,   // Turned on, but the BLE service starts at boot
    CFGLINK_WAIT_FC      = 2,   // Waiting for the FC to report it is disarmed
    CFGLINK_ADVERTISING  = 3,   // Visible to the app
    CFGLINK_CONNECTED    = 4,   // App connected and using the FC UART
    CFGLINK_ARMED        = 5,   // Hidden because the FC is armed
    CFGLINK_PAUSED       = 6,   // Hidden: USB passthrough or a firmware update is running
    CFGLINK_ERROR        = 7,   // BLE service could not be started
};

/// Register the BLE service if the setting is on. Must run after
/// NimBLEDevice::init() and before any scan or connection starts, because
/// NimBLE can't change its GATT table while the radio is busy. That is why
/// turning the setting on needs a restart. Does nothing when the setting is off.
void configuratorLinkInit();

/// Call from loop(): starts/stops advertising and app -> FC bytes.
void configuratorLinkUpdate();

/// FC -> app. main.cpp owns Serial1 and calls this instead of its own MSP
/// reader whenever configuratorLinkActive() is true.
void configuratorLinkPumpFc();

/// True while the app owns the FC UART. Nothing else may use Serial1.
bool configuratorLinkActive();

ConfiguratorLinkState configuratorLinkState();

/// Advertised name, "FPVShutter A1B2" ("" until the service is registered).
const char *configuratorLinkName();

#endif // CONFIGURATOR_LINK_H
