// ============================================================================
// config.h — Project-wide configuration, pin definitions, and tunables
// ============================================================================
// FPVShutter (ESP32-C3 / S3 / C6): Betaflight ↔ DJI Osmo / GoPro camera bridge.
//
//
// Runtime-changeable options (camera brand, switch channel, record-on-arm,
// OSD slot contents, Wi-Fi credentials) live in settings.h / NVS and are
// edited from the built-in Web UI.  Only low-level defaults belong here.
// ============================================================================

#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// Firmware version string (shown in UI and OTA status endpoint)
#define FIRMWARE_VERSION "v2.5"

// ──────────────────────────────────────────────────────────────────────────────
// UART / MSP Configuration
// ──────────────────────────────────────────────────────────────────────────────

// Hardware UART pins for Serial1 (connected to Betaflight FC).
// Any GPIO can be mapped to UART1, so the C3, S3 and C6 boards share this wiring.
// (GPIO4/5 are strapping pins on the C6, but only for SDIO timing, unused here.)
// Connect FC TX → ESP32 RX_PIN, FC RX → ESP32 TX_PIN.
#define FC_UART_RX_PIN        5   // GPIO5 — receives data FROM the FC
#define FC_UART_TX_PIN        4   // GPIO4 — sends data TO the FC

// UART baud rate — must match Betaflight serial port config.
// Betaflight default MSP baud is 115200.
#define FC_UART_BAUD          115200

// How recently a Web Serial bench command must have arrived over Serial1
// (the FC UART, i.e. a Betaflight serial passthrough session) for
// serialConfigFcUartActive() to report the channel as an active bench
// session rather than a live FC link.
//
//
//
// Must comfortably exceed the Configurator's worst-case request cycle,
// not just its steady-state poll interval: docs/app.js polls status every
// 1000ms but gives each request up to a 4000ms timeout before giving up
// (sendCommand()'s default timeoutMs), and requests are serialized, so a
// single dropped/garbled reply can leave a ~4-5s gap between successfully
// parsed lines. If this idle window were shorter than that gap (it used to
// be 3000ms), the very first hiccup would let mspPollRC()/fcStatusUpdate()
// resume, spray raw MSP bytes onto Serial1, corrupt the *next* reply too,
// and repeat forever — a self-sustaining failure loop that looks like the
// Configurator never working, rather than one bad poll. 8000ms gives that
// retry room to succeed cleanly while still resuming normal FC polling
// reasonably promptly once a bench session actually ends.
#define FC_UART_BENCH_IDLE_MS 8000

// Raw bytes per OTA firmware chunk on the Web Serial bench protocol
// (serial_config.cpp's "ota"/"chunk" command). That protocol is line-
// oriented JSON with a 512-byte LineAssembler buffer per port (see
// serial_config.cpp), so firmware bytes travel base64-encoded -- 256 raw
// bytes -> 344 base64 chars, plus ~41 bytes of JSON wrapper, comfortably
// under the 511-byte usable line length with room to spare. Mirrored in
// docs/app.js as OTA_CHUNK_BYTES; keep the two in sync if this changes.
#define OTA_CHUNK_MAX_BYTES 256

// ──────────────────────────────────────────────────────────────────────────────
// Default User Settings (editable at runtime via Web UI / stored in NVS)
// ──────────────────────────────────────────────────────────────────────────────

// Active camera backend: 0 = DJI Osmo Nano, 1 = GoPro HERO8 and newer,
// 2 = DJI Osmo Action 2 (see dji_action_camera.h), 3 = DJI Osmo Action
// 4 / 5 Pro / 6 and Osmo 360 (DJI R SDK, see dji_rsdk_camera.h).
#define DEFAULT_CAMERA_TYPE       CAMERA_DJI_NANO

// Zero-based index of the RC channel used as the "Record" switch.
// In Betaflight, AUX1 = channel 5 (index 4), AUX4 = channel 8 (index 7), etc.
#define DEFAULT_AUX_CHANNEL_INDEX 4     // AUX1 (CH5) — change to match your setup

// Valid range for the record / Wi-Fi switch channels. These are raw indices
// into the MSP_RC payload, which Betaflight sends as Roll, Pitch, Yaw,
// Throttle, AUX1, AUX2, ... — so 0-3 are the sticks and are never accepted.
#define RC_AUX_FIRST_INDEX        4     // AUX1 (CH5)
#define RC_AUX_LAST_INDEX         15    // AUX12 (CH16)

// Threshold (µs) above which the switch is considered ON (record).
#define DEFAULT_RC_THRESHOLD_US   1800

// Debounce duration in milliseconds for the RC switch.
#define DEFAULT_RC_DEBOUNCE_MS    300

// Automatically start recording when the flight controller arms.
#define DEFAULT_RECORD_ON_ARM     true

// When record-on-arm is active, stop recording when the FC disarms.
#define DEFAULT_STOP_ON_DISARM    true

// Configurable Delay (in ms) when disarmed, allowing for a grace period
// when turtling out of a crash.
#define DEFAULT_STOP_ON_DISARM_DELAY_MS 0 // Default is 0 (old behaviour), change this to increase the delay.

// "Show all nearby devices" in the Camera tab.  When false, the BLE
// discovery filter accepts only known DJI Osmo / GoPro signatures
// (rename-proof: MAC OUI, advertised service UUID, mfr data).  When true,
// every advertiser with a valid address is shown so the user can identify
// their camera manually.  Either way the saved-camera registry is only
// written when the user explicitly taps "Pair & Save".
#define DEFAULT_SCAN_ALL          false

// Optional RC channel used as an in-field Wi-Fi on/off toggle. 255 = no AUX
// toggle configured (the master switch below is the only thing gating the
// AP). This is unrelated to whether the AP is allowed to run at all — see
// DEFAULT_WIFI_AP_ENABLED.
#define DEFAULT_WIFI_SWITCH_CH    255

// Master Wi-Fi AP switch (Enabled/Disabled). true = the AP is allowed to
// run — the previous, and only, behaviour: it comes up at boot and,
// optionally, DEFAULT_WIFI_SWITCH_CH can still toggle it in-field. false =
// the AP never starts (full Wi-Fi radio off), regardless of the AUX
// channel above — the AUX toggle cannot override a disabled master. Meant
// for RF-sensitive flights where even the ~200ms/1s SoftAP beacon
// contention with a 2.4GHz ELRS link isn't wanted. Default true preserves
// existing out-of-box behaviour exactly.
#define DEFAULT_WIFI_AP_ENABLED   true

// Default BLE TX power level — Low/Medium/High (BlePowerLevel in
// settings.h). Lower levels reduce BLE range and RF footprint/current
// draw, useful for reducing desense of a co-located ELRS receiver. HIGH
// reproduces the previous hardcoded ESP_PWR_LVL_P9 value exactly, so
// existing installs see no behaviour change until this is lowered.
#define DEFAULT_BLE_POWER         BLE_POWER_HIGH

// Wireless Configurator (configurator_link.h): Betaflight app over Bluetooth
// through this board. Off by default: anyone in range can connect while it's
// on and the FC is disarmed.
#define DEFAULT_CONFIGURATOR_LINK false

#define CFGLINK_TO_FC_BUF            4096    // app -> FC bytes waiting for the UART
#define CFGLINK_UART_RX_BUF          4096    // FC -> app: Serial1 RX buffer (default 256)
#define CFGLINK_NOTIFY_MAX           244     // Largest notification (one BLE data packet)
#define CFGLINK_FLUSH_MS             3       // Send a partial packet after this FC pause
#define CFGLINK_SETTLE_MS            60      // Quiet time before the app gets the UART
#define CFGLINK_WRITE_WAIT_MS        100     // Longest wait for buffer space per write
#define CFGLINK_ADV_RETRY_MS         1000
#define CFGLINK_OSD_RESEND_MS        6000    // FC reboot time before OSD text is resent
#define CFGLINK_SUBSCRIBE_TIMEOUT_MS 15000   // Drop a client that never opens the service
#define CFGLINK_MIN_FREE_MBUFS       4       // BLE buffers always left for the camera
#define CFGLINK_MSP_STATUS_EX        150     // Same leading fields as MSP_STATUS

// SoftAP credentials for the Web UI (password empty = open network).
#define WIFI_AP_DEFAULT_SSID      "FPVShutter"
#define WIFI_AP_DEFAULT_PASS      "fpvshutter"

// Default layout of Betaflight Custom Message slots 1..4, given as the
// classic single-choice presets (OsdSlotContent) — each expands into an
// element list + label via osdSlotFromLegacy() (osd_format.cpp).
#define DEFAULT_OSD_SLOT_1        OSD_SLOT_CAM_STATUS
#define DEFAULT_OSD_SLOT_2        OSD_SLOT_REC_TIME
#define DEFAULT_OSD_SLOT_3        OSD_SLOT_BATTERY
#define DEFAULT_OSD_SLOT_4        OSD_SLOT_LINK

// Maximum characters per custom message (Betaflight MAX_NAME_LENGTH).
#define OSD_MAX_TEXT_LEN          16

// ──────────────────────────────────────────────────────────────────────────────
// MSP Timing
// ──────────────────────────────────────────────────────────────────────────────

// How often to poll the FC for RC channel data (milliseconds).
#define MSP_RC_POLL_INTERVAL_MS     200

// How often to poll MSP_STATUS for arming state (milliseconds).
#define MSP_STATUS_POLL_INTERVAL_MS 250

// How often to poll MSP_ANALOG for battery voltage (milliseconds).
#define MSP_ANALOG_POLL_INTERVAL_MS 1000

// How often to poll MSP_BOXIDS (ARM bit index can change with config).
#define MSP_BOXIDS_POLL_INTERVAL_MS 5000

// Timeout waiting for an MSP response (milliseconds).
#define MSP_RESPONSE_TIMEOUT_MS     500

// ──────────────────────────────────────────────────────────────────────────────
// OSD Configuration
// ──────────────────────────────────────────────────────────────────────────────

// How often to push custom-message text to the FC (milliseconds).
#define OSD_UPDATE_INTERVAL_MS      500

// Text types for MSP2_SET_TEXT (0x3007) — verified against Betaflight master:
//   1 = PILOT_NAME   2 = CRAFT_NAME   3 = PID_PROFILE   4 = RATE_PROFILE
//   7..10 = CUSTOM_MSG_0..3  (i.e. "Custom Message 1..4" in the OSD tab)
#define MSP2TEXT_CUSTOM_MSG_0   7

// ──────────────────────────────────────────────────────────────────────────────
// BLE Configuration (DJI)
// ──────────────────────────────────────────────────────────────────────────────

// Interval between reconnection attempts (milliseconds).
#define BLE_RECONNECT_INTERVAL_MS 5000

// Keep-alive ping interval to the DJI camera (milliseconds).
#define BLE_KEEPALIVE_INTERVAL_MS 15000

// DJI link-liveness watchdog: the camera pushes DUML telemetry constantly;
// if no notification arrives within this window the link is considered
// wedged and a reconnect is forced (milliseconds).
#define DJI_LINK_STALE_MS         15000

// How long an in-place DUML re-auth (see DjiDumlSession::softRecoverOnStale,
// used by the Action 2 backend) may wait for the camera to answer before the
// watchdog falls back to a full BLE disconnect/reconnect (milliseconds).
#define DJI_SOFT_RECOVER_GRACE_MS 5000

// DJI Osmo Action (dji_action_camera.cpp) — polled telemetry.
// Unlike the Osmo Nano, the Action 2 is known (from two independent
// open-source Action 2 projects, see dji_action_camera.cpp) to answer
// explicit DUML queries for recording state (02/70) and battery (0D/02)
// rather than relying on unsolicited pushes. The replies also keep the
// DJI_LINK_STALE_MS watchdog fed.
#define DJI_ACTION_STATUS_POLL_MS   500    // 02/70 record-state query
#define DJI_ACTION_BATTERY_POLL_MS  5000   // 0D/02 battery query
#define DJI_ACTION_REMAIN_POLL_MS   3000   // 02/71 SD card info query (remaining time, standby only)
#define DJI_ACTION_HEARTBEAT_MS     1000   // 00/2B remote heartbeat (see dji_action_camera.cpp)

// Bench aid for DUML cameras (dumlFrameLog() in dji_duml_transport.cpp):
//   0 = off
//   1 = log the first frame of every distinct inbound type (flags/set/id/
//       sender) with a hex dump, once per boot
//   2 = level 1, plus re-log a type whenever its bytes change (ignoring
//       the sequence number and CRC). Noisy, but change a setting on the
//       camera (resolution, fps, mode...) and the frame carrying it shows up.
// Action: off now that the Action 2 is verified; set to 1 when bringing up
// another Action model (3/4/5/6) to see what it sends.
#define DJI_ACTION_FRAME_DISCOVERY  0
// Nano: off — resolution / fps found (02/19 reply, see dji_duml_transport.h).
#define DJI_NANO_FRAME_DISCOVERY    0
// Nano bench aid: 1 = log which 02/80 status-push bytes change from one push
// to the next ("[offset] old->new"). On while hunting for stabilisation.
#define DJI_NANO_STATUS_DIFF        0
// Nano bench aid: 1 = in standby, cycle through every "Get" command in the
// DUML camera set (02/xx, list from dji-firmware-tools) and log each reply,
// then log again only when a reply changes. Change one camera setting and
// the get that carries it shows up as "changed". On while hunting for
// stabilisation. DJI_NANO_GET_PROBE_GAP_MS = delay between two gets.
#define DJI_NANO_GET_PROBE          0
#define DJI_NANO_GET_PROBE_GAP_MS   120
// How often the Nano backend re-asks for resolution / fps (02/19) in
// standby. The Nano never pushes it, so a menu change shows up on the OSD
// within this long. Not polled while recording (it can't change then).
#define DJI_NANO_FORMAT_POLL_MS     3000

// DJI R SDK cameras (dji_rsdk_camera.cpp): Osmo Action 4 / 5 Pro / 6, Osmo 360.
// Values marked "DJI demo" are exactly what DJI's official Osmo GPS
// Controller demo sends; change them only if a camera refuses them.
#define DJI_RSDK_REMOTE_DEVICE_ID   0x12345678UL  // our device_id in the 0019 handshake (DJI demo)
#define DJI_RSDK_CAMERA_DEVICE_ID   0x33FF0000UL  // device_id field of 1D03 record commands (DJI demo, OA4)
// 0019 verify_mode: 0 = camera decides from its pairing history (prompt only
// if it doesn't know us yet), 1 = always show the pairing prompt.
#define DJI_RSDK_VERIFY_MODE        0
#define DJI_RSDK_CONNECT_DELAY_MS   300    // GATT subscribed -> connection request
// After the camera REJECTS pairing, don't auto-reconnect for this long (DJI:
// don't re-ask a camera that said no). A user "Use"/pair click overrides it.
#define DJI_RSDK_REJECT_BACKOFF_MS  60000
// Bring-up aid: log the first frame of every distinct R SDK message type with
// a hex dump. On until the Action 4 backend is hardware-verified.
#define DJI_RSDK_FRAME_DISCOVERY    0

// BLE connection timeout (milliseconds). Connects are asynchronous
// (NimBLE 2.x asyncConnect), so this no longer stalls loop() — it's only how
// long the controller keeps trying to reach an unreachable camera before the
// attempt is reported as failed.
#define BLE_CONNECT_TIMEOUT_MS    10000

// Extra time on top of BLE_CONNECT_TIMEOUT_MS before loop() gives up on a
// connect attempt the stack never reported back on, and cancels it itself.
#define BLE_CONNECT_WATCHDOG_MS   2000

// After the link comes up, how long to wait for the MTU exchange to finish
// before starting GATT discovery anyway. The old blocking connect() waited
// for it too; this keeps discovery from overlapping the exchange.
#define BLE_MTU_WAIT_MS           1000

// GoPro keep-alive interval — Open GoPro spec recommends every ~3 s.
#define GOPRO_KEEPALIVE_INTERVAL_MS 3000

// GoPro status re-query fallback (notifications usually keep values fresh).
#define GOPRO_STATUS_POLL_MS      10000

// ──────────────────────────────────────────────────────────────────────────────
// Status LED (optional, for visual feedback)
// ──────────────────────────────────────────────────────────────────────────────

#if defined(CONFIG_IDF_TARGET_ESP32S3)
// ESP32-S3 Super Mini: WS2812 RGB LED on GPIO48 (clones vary, check yours).
#define BOARD_NAME            "ESP32-S3"
#define STATUS_LED_PIN        48
#define STATUS_LED_RGB        1
#define STATUS_LED_SWAP_RG    1      // 1 if red and green show swapped (LED wired RGB, not GRB)
#elif defined(CONFIG_IDF_TARGET_ESP32C6)
// ESP32-C6 Super Mini: WS2812 RGB LED on GPIO8 (clones vary, check yours).
#define BOARD_NAME            "ESP32-C6"
#define STATUS_LED_PIN        8
#define STATUS_LED_RGB        1
#define STATUS_LED_SWAP_RG    1      // 1 if red and green show swapped (LED wired RGB, not GRB)
#else
// Built-in LED on most ESP32-C3 dev boards (GPIO8, active LOW on DevKitM-1).
#define BOARD_NAME            "ESP32-C3"
#define STATUS_LED_PIN        8
#define STATUS_LED_RGB        0
#define LED_ACTIVE_LOW        true   // Set to false if your LED is active HIGH
#endif

// Colour per state on boards with an RGB LED, as red, green, blue (0-255 each;
// kept low because these LEDs are very bright). The blink patterns are the same
// on every board. If red and green look swapped, flip STATUS_LED_SWAP_RG for
// your board above instead of editing these.
#define LED_RGB_SEARCHING       0, 0, 20     // Blue: disconnected / scanning
#define LED_RGB_CONNECTING      16, 10, 0    // Yellow: connecting / pairing
#define LED_RGB_STANDBY         0, 16, 0     // Green: connected, standby
#define LED_RGB_RECORDING       24, 0, 0     // Red: recording
#define LED_RGB_CONFIGURATOR    16, 0, 16    // Purple: Betaflight app over BLE

// ──────────────────────────────────────────────────────────────────────────────
// Debug
// ──────────────────────────────────────────────────────────────────────────────

// Uncomment to enable verbose serial debug output on Serial (USB CDC).
#define DEBUG_ENABLED

#ifdef DEBUG_ENABLED
    #define DBG(fmt, ...)   log_printf("[%lu] " fmt "\n", millis(), ##__VA_ARGS__)
#else
    #define DBG(fmt, ...)   ((void)0)
#endif

#endif // CONFIG_H
