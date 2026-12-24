// ============================================================================
// camera_manager.h — Runtime camera backend dispatcher
// ============================================================================
// Owns the shared NimBLE stack and forwards calls to the active backend
// (DJI Osmo Nano / DJI Osmo Action / GoPro) selected in the Web UI.
// ============================================================================

#ifndef CAMERA_MANAGER_H
#define CAMERA_MANAGER_H

#include "camera_common.h"
#include "settings.h"

/// Initialise the BLE stack + active backend (call once from setup()).
void camInit();

/// Call from loop(). Drives scan/connect/keep-alive for the active backend.
void camUpdate();

/// Send record start/stop to the active camera.
bool camSendStartRecord();
bool camSendStopRecord();

BleConnectionState   camGetState();
const CameraTelemetry& camGetTelemetry();

/// True when the active camera can accept commands right now.
bool camIsReady();

/// Human-readable name of the active backend ("DJI Osmo Nano" / "DJI Osmo
/// Action" / "GoPro").
const char* camGetName();

/// Last connect-attempt error from the active backend (empty = no error).
/// PROTOTYPE: added so api_core.cpp doesn't need to know about every
/// backend's own GetLastError() individually.
const char* camGetLastError();

/// Switch camera brand at runtime (disconnects current backend, persists
/// the choice).  Does NOT start a discovery scan — only changes which
/// backend is initialised.
void camSetCamera(CameraType type);

/// Immediately (re)connect to the registry's active saved camera: stops any
/// scan, points the backend at that MAC and initiates the connection.
void camKick();

/// User-initiated discovery scan.  Switches the backend to the brand pill
/// the user picked and calls that backend's startScan() once.  This is the
/// ONLY entry point for a discovery scan — the per-model Update() functions
/// will NOT auto-restart the scan after the 5 s window closes.
void camStartUserScan();

/// Disconnect current camera and stop any BLE operations (for UI disconnect).
void camDisconnect();

/// Apply a new BLE TX power level immediately (live, no reconnect needed).
/// Caller is responsible for persisting the choice via settingsSave() —
/// this only touches the radio. Safe to call any time after camInit(); a
/// no-op if the BLE stack isn't up yet (the level will still take effect
/// at the next camInit(), which reads it from settingsGet().blePower).
void camSetBlePower(BlePowerLevel level);

class NimBLEClient;
class NimBLEClientCallbacks;
/// The one NimBLE client every backend connects through, re-bound to the
/// caller's callbacks. NimBLE 2.x keeps a fixed pool of
/// CONFIG_BT_NIMBLE_MAX_CONNECTIONS clients (2 in platformio.ini: the second
/// connection is for the Betaflight app, see configurator_link.h) and
/// createClient() returns nullptr once it's used up, so backends must not
/// each create their own. Only the active backend calls this (right before
/// it connects), so the callbacks always belong to whoever is connecting.
/// Returns nullptr only if the BLE stack couldn't allocate a client at all.
NimBLEClient *camBleClient(NimBLEClientCallbacks *callbacks);

/// Sanitize device name to prevent XSS injection via BLE advertisements.
/// Only allows alphanumeric, space, dash, underscore, dot. Replaces others with '?'.
void sanitizeDeviceName(char* dest, const char* src, size_t maxSize);

#endif // CAMERA_MANAGER_H