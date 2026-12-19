// ============================================================================
// recorder.h — Recording decision engine
// ============================================================================
// Turns one trigger source into a "recording desired" signal and drives the
// camera commands on transitions. The trigger mode is exclusive:
//
//   • Record-on-arm ON  -> FC arm state (MSP_STATUS, optional stop-on-disarm).
//                          The RC switch channel is ignored.
//   • Record-on-arm OFF -> RC record switch (debounced, threshold from settings).
//
// Manual start/stop from the Web UI works in either mode.
//
// Camera commands are absolute ("start"/"stop"), so re-sending after a BLE
// reconnect is always safe — never a toggle.
// ============================================================================

#ifndef RECORDER_H
#define RECORDER_H

#include <Arduino.h>

/// Initialise the recorder (call from setup()).
void recorderInit();

/// Feed the latest raw RC channel value in µs (from MSP_RC responses).
void recorderFeedRcValue(uint16_t rcValueUsec);

/// Call from loop(). Evaluates desired state and sends commands on edges.
void recorderUpdate();

/// Manual control from the Web UI.
void recorderManualStart();
void recorderManualStop();

/// Current inputs/state (for LED patterns, OSD, Web UI).
bool recorderSwitchOn();          // Debounced RC switch state
bool recorderDesiredRecording();  // Effective "should be recording" flag
uint16_t recorderLastRcValue();   // Last raw channel value (µs)

#endif // RECORDER_H
