// ============================================================================
// recorder.cpp — Recording decision engine
// ============================================================================

#include "recorder.h"
#include "config.h"
#include "settings.h"
#include "fc_status.h"
#include "camera_manager.h"

// ──────────────────────────────────────────────────────────────────────────────
// Internal state
// ──────────────────────────────────────────────────────────────────────────────

// RC switch tracking
static bool     _switchIsOn       = false;   // Current debounced state
static bool     _switchRawIsOn    = false;   // Raw (un-debounced) state
static uint32_t _switchLastChange = 0;       // millis() of last raw change
static uint16_t _lastRcValue      = 0;       // Last read RC channel value (µs)
static bool     _rcDataValid      = false;   // True after first valid MSP_RC

// Record-on-arm latch + suppression after manual stop
static bool     _roaLatched       = false;   // Latched by arming
static bool     _roaSuppress      = false;   // Manual stop while armed
static bool     _disarmStopPending = false; 
static uint32_t _disarmStopAt      = 0;      // Delay Time to stop recording

// Switch-mode manual overrides (Web UI start/stop while in switch mode)
static bool     _manualLatched    = false;   // Web UI start with switch low
static bool     _switchHold       = false;   // Web UI stop with switch high

// Trigger mode is exclusive: recordOnArm == true  -> arm state only,
//                                               the RC switch is ignored.
//                           recordOnArm == false -> RC switch only.
static bool     _modeValid        = false;
static bool     _lastArmMode      = false;

// Desired state / last sent command
static bool     _desired          = false;
static int8_t   _pendingCmd       = 0;    // 1 = start pending retry, -1 = stop

static bool     _lastArmed        = false;

// ──────────────────────────────────────────────────────────────────────────────
// Internal helpers
// ──────────────────────────────────────────────────────────────────────────────

static void sendStart() {
    if (camSendStartRecord()) {
        DBG("REC: start sent");
        _pendingCmd = 0;
    } else {
        DBG("REC: start deferred — camera not ready");
        _pendingCmd = 1;
    }
}

static void sendStop() {
    if (camSendStopRecord()) {
        DBG("REC: stop sent");
        _pendingCmd = 0;
    } else {
        DBG("REC: stop deferred — camera not ready");
        _pendingCmd = -1;
    }
}

/// Clear the record-on-arm latch when the pilot signals "stop" intent.
static void clearRoaIntent() {
    if (_roaLatched) DBG("REC: record-on-arm latch cleared");
    _roaLatched  = false;
    _roaSuppress = false;
    _disarmStopPending = false;
}

/// Clear the switch-mode manual overrides.
static void clearManualIntent() {
    _manualLatched = false;
    _switchHold    = false;
}

// ──────────────────────────────────────────────────────────────────────────────
// Public API
// ──────────────────────────────────────────────────────────────────────────────

void recorderInit() {
    _switchIsOn = false;
    _rcDataValid = false;
}

void recorderFeedRcValue(uint16_t rcValueUsec) {
    _lastRcValue = rcValueUsec;
    _rcDataValid = true;

    bool rawOn = (rcValueUsec > settingsGet().rcThresholdUs);
    if (rawOn != _switchRawIsOn) {
        _switchRawIsOn    = rawOn;
        _switchLastChange = millis();
    }
}

void recorderUpdate() {
    const ShutterSettings &cfg = settingsGet();
    uint32_t now = millis();
    const bool armMode = cfg.recordOnArm;

    // ── Trigger-mode change (settings saved at runtime): drop every latch
    //    from the old mode so nothing carries across. ─────────────────────
    if (!_modeValid || armMode != _lastArmMode) {
        if (_modeValid)
            DBG("REC: trigger mode -> %s", armMode ? "ARM" : "SWITCH");
        _modeValid   = true;
        _lastArmMode = armMode;
        clearRoaIntent();
        clearManualIntent();
    }

    // ── Debounce the RC switch ──────────────────────────────────────────
    if (_rcDataValid &&
        _switchRawIsOn != _switchIsOn &&
        (now - _switchLastChange >= cfg.debounceMs)) {
        _switchIsOn = _switchRawIsOn;

        DBG("SWITCH: ch%d %s (%u µs)", cfg.auxChannelIndex,
            _switchIsOn ? "ON" : "OFF", _lastRcValue);

        // Still tracked in arm mode so the Web UI can show the channel,
        // but it only drives recording in switch mode.
        if (!armMode) clearManualIntent();
    }

    // ── Arm-state edges ─────────────────────────────────────────────────
    const FcTelemetry &fc = fcGetTelemetry();
    static bool armValid = false;

    if (fc.fcAlive && (!armValid || fc.armed != _lastArmed)) {
        bool rising = fc.armed && !_lastArmed;
        _lastArmed = fc.armed;
        armValid   = true;

        DBG("FC: %s", fc.armed ? "ARMED" : "DISARMED");

        if (rising && armMode && !_roaSuppress) {
            DBG("REC: record-on-arm engaged");
            _roaLatched = true;
        }
        if (rising && _disarmStopPending) {
            // Re-armed before the delayed stop fired (e.g. Crash Flip
            // recovery) — cancel it, keep recording.
            DBG("REC: re-armed — delayed stop cancelled");
            _disarmStopPending = false;
        }
        if (!rising && armMode && cfg.stopOnDisarm) {
            if (cfg.stopOnDisarmDelayMs == 0) {
                clearRoaIntent();   // unchanged immediate behaviour
            } else {
                DBG("REC: disarmed — stop delayed %u ms", cfg.stopOnDisarmDelayMs);
                _disarmStopPending = true;
                _disarmStopAt      = now + cfg.stopOnDisarmDelayMs;
            }
        }
        if (!fc.armed) {
            _roaSuppress = false;
        }
    }

    // ── Delayed stop-on-disarm: fire once the grace period elapses,
    //    but only if we're still disarmed (re-arm above cancels this) ──
    if (_disarmStopPending && !fc.armed &&
        (int32_t)(now - _disarmStopAt) >= 0) {
        _disarmStopPending = false;
        clearRoaIntent();
    }

    // ── Compute desired state ───────────────────────────────────────────
    bool newDesired = armMode
        ? _roaLatched
        : ((_switchIsOn && !_switchHold) || _manualLatched);

    if (newDesired != _desired) {
        _desired = newDesired;
        if (_desired) sendStart(); else sendStop();
    }

    // ── Retry a deferred command once the camera becomes ready ─────────
    // Camera commands are absolute (start/stop), never toggles, so a retry
    // after reconnect is always safe.  Backed off to at most one retry per
    // second.
    static uint32_t lastRetry = 0;
    if (_pendingCmd != 0 && camIsReady() && now - lastRetry >= 1000) {
        lastRetry = now;
        if (_pendingCmd > 0) {
            sendStart();
        } else {
            sendStop();
        }
    }
}

void recorderManualStart() {
    // Manual start: behave like a fresh desired=true edge.
    clearRoaIntent();
    clearManualIntent();
    if (settingsGet().recordOnArm) {
        _roaLatched = true;     // Keep it running until disarm/manual stop
    } else {
        _manualLatched = true;  // Keep it running until a switch edge/manual stop
    }
    if (!_desired) _desired = true;
    sendStart();
}

void recorderManualStop() {
    clearRoaIntent();
    clearManualIntent();
    // Switch mode with the switch already high: hold the stop until the
    // switch is next moved, otherwise it would restart on the next update.
    if (!settingsGet().recordOnArm && _switchIsOn) _switchHold = true;
    _desired = false;
    // If armed with record-on-arm enabled and no stop-on-disarm, prevent an
    // immediate re-latch until the FC disarms.
    if (settingsGet().recordOnArm && fcGetTelemetry().armed &&
        !settingsGet().stopOnDisarm) {
        _roaSuppress = true;
    }
    sendStop();
}

bool recorderSwitchOn()         { return _switchIsOn; }
bool recorderDesiredRecording() { return _desired; }
uint16_t recorderLastRcValue()  { return _lastRcValue; }
