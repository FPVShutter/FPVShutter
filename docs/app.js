// ============================================================================
// app.js — FPVShutter Configurator (Web Serial)
// ============================================================================
// Talks to the firmware's serial_config.cpp line-oriented JSON protocol,
// reachable over either of two ports:
//   • the C3's own USB port (used for flashing and DBG() logging too),
//     115200 baud — connect() / "Connect over USB".
//   • the FC's USB port, bridged onto the UART wired to the C3 via a
//     Betaflight serial passthrough session we drive ourselves —
//     connectViaFcPassthrough() / "Connect via FC passthrough" below.
// DBG() lines never start with '{', so every line read from the port is
// logged raw, and only '{'-prefixed lines are treated as protocol replies.
//
// Requires a secure context (https:// or http://localhost) — Web Serial is
// unavailable on file:// or plain http://.
// ============================================================================

// Legacy single-choice slot contents -- only used when talking to firmware
// <= v2.3, which has no per-element OSD layout (no "osdCfg" in its status).
const OSD_SLOT_NAMES = [
  "Off",
  "Cam status",
  "Rec time",
  "Battery",
  "Link state",
  "FC battery",
  "Arm state",
];

// ──────────────────────────────────────────────────────────────────────────
// OSD live preview
// ──────────────────────────────────────────────────────────────────────────
// Renders each Custom Message string through the real Betaflight OSD
// character set instead of plain text, so you can see how it'll actually
// look on the goggles before flying -- including glyph quirks a plain-text
// preview can't show, like the lowercase h/m/s bug documented in
// osd_slots.cpp's formatHuman().
//
// Font: betaflight-configurator's resources/osd/2/betaflight.mcm (GPL-3.0,
// https://github.com/betaflight/betaflight-configurator), decoded to a
// 16x16 grid of 12x18px glyphs at assets/osd-font.png. Tile index == ASCII
// code (tile 0x48 is 'H'), which is also how Betaflight itself indexes the
// font when it draws a text OSD element -- so this preview uses the exact
// same mapping real hardware does. NOTE: tiles 0x60-0x7F (the lowercase
// ASCII range) are NOT letters in this font; they're repurposed for
// heading/compass icons (0x60-0x6F) and unit/status icons (0x70-0x7F),
// which is exactly why lowercase text renders wrong on real OSD hardware.
const OSD_MAX_TEXT_LEN = 16; // matches OSD_MAX_TEXT_LEN in src/config.h
const OSD_FONT_COLS = 16;
const OSD_FONT_GLYPH_W = 12;
const OSD_FONT_GLYPH_H = 18;
const OSD_FONT_SCALE = 2;

const osdFontImg = new Image();
let osdFontReady = false;
osdFontImg.onload = () => { osdFontReady = true; redrawOsdPreviews(); };
osdFontImg.onerror = () => logLine("[console] couldn't load OSD preview font (assets/osd-font.png)", "err");
osdFontImg.src = "assets/osd-font.png";

/// Draw `text` into `canvas` using the OSD font, one glyph per fixed-width
/// cell padded to OSD_MAX_TEXT_LEN characters (so every slot's preview is
/// the same width, matching the Custom Message field's actual capacity).
function drawOsdPreview(canvas, text) {
  const ctx = canvas.getContext("2d");
  ctx.imageSmoothingEnabled = false;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  if (!osdFontReady) return;
  const glyphW = OSD_FONT_GLYPH_W * OSD_FONT_SCALE;
  const str = String(text || "").slice(0, OSD_MAX_TEXT_LEN);
  for (let i = 0; i < OSD_MAX_TEXT_LEN; i++) {
    const code = i < str.length ? str.charCodeAt(i) & 0xff : 0x20; // pad with spaces
    const col = code % OSD_FONT_COLS;
    const row = Math.floor(code / OSD_FONT_COLS);
    ctx.drawImage(
      osdFontImg,
      col * OSD_FONT_GLYPH_W, row * OSD_FONT_GLYPH_H, OSD_FONT_GLYPH_W, OSD_FONT_GLYPH_H,
      i * glyphW, 0, glyphW, canvas.height
    );
  }
}

/// Re-render every OSD preview canvas from its current data-text (used once
/// the font image finishes loading, in case slots were already populated).
function redrawOsdPreviews() {
  document.querySelectorAll("canvas.osd-preview").forEach((c) => drawOsdPreview(c, c.dataset.text || ""));
}

let port = null;
let reader = null;
let writer = null;
let readLoopPromise = null;
let connected = false;
let connVia = null; // "usb" | "fc-uart" -- which path finishConnect() came in on

// Serialized command queue — the protocol expects one request in flight at
// a time, so every sendCommand() call is chained onto the previous one.
let cmdChain = Promise.resolve();
let pendingResolve = null;
let pendingReject = null;
let pendingTimer = null;

let statusPollTimer = null;
let formsPopulated = false;
let lastStatus = null; // most recent status reply (renderStatus)

// Which function gets each decoded line from the port. Normally this is
// handleLine() (the JSON protocol dispatcher), but the FC-passthrough
// bootstrap below temporarily redirects it to watch the FC's own CLI text
// (the `serial` listing, the `serialpassthrough` confirmation) before
// switching it back once the bridge is actually up.
let onLine = handleLine;

// ──────────────────────────────────────────────────────────────────────────
// DOM helpers
// ──────────────────────────────────────────────────────────────────────────

const $ = (id) => document.getElementById(id);

function logLine(text, cls) {
  const log = $("rawLog");
  const line = document.createElement("div");
  if (cls) line.className = cls;
  line.textContent = text;
  log.appendChild(line);
  if ($("autoScroll").checked) log.scrollTop = log.scrollHeight;
}

function setConnected(isConnected, via) {
  connected = isConnected;
  $("connDot").classList.toggle("connected", isConnected);
  $("connLabel").textContent = isConnected
    ? (via === "fc-uart" ? "Connected (BF passthrough)" : "Connected")
    : "Not connected";
  $("btnConnect").hidden = isConnected;
  $("btnDisconnect").hidden = !isConnected;
  $("app").setAttribute("aria-disabled", isConnected ? "false" : "true");
  if (!isConnected) {
    formsPopulated = false;
    if (statusPollTimer) { clearInterval(statusPollTimer); statusPollTimer = null; }
  }
}

function sleep(ms) {
  return new Promise((resolve) => setTimeout(resolve, ms));
}

function writeLine(text) {
  return writer.write(new TextEncoder().encode(text.endsWith("\n") ? text : text + "\n"));
}

/// Redirect incoming lines to `collect` for `timeoutMs`, or until `stopWhen`
/// (if given) returns true for a line — whichever comes first. Every line
/// seen is still echoed to the raw log (as CLI chatter, not JSON) so the
/// bootstrap is fully visible/debuggable. Resolves with { matched, lines },
/// never rejects — a timeout with no match is a normal outcome the caller
/// decides how to handle (CLI banners/prompts vary too much across
/// Betaflight versions to treat "didn't see X" as an error by itself).
function collectLines(timeoutMs, stopWhen) {
  return new Promise((resolve) => {
    const lines = [];
    let settled = false;
    const prevOnLine = onLine;
    const finish = (matched) => {
      if (settled) return;
      settled = true;
      clearTimeout(timer);
      onLine = prevOnLine;
      resolve({ matched: matched || null, lines });
    };
    const timer = setTimeout(() => finish(null), timeoutMs);
    onLine = (line) => {
      logLine(line, "log-dbg");
      lines.push(line);
      if (stopWhen && stopWhen(line)) finish(line);
    };
  });
}

// ──────────────────────────────────────────────────────────────────────────
// Web Serial plumbing
// ──────────────────────────────────────────────────────────────────────────

function ensureReadLoop() {
  if (readLoopPromise) return;
  readLoopPromise = readLoop().catch((err) => {
    if (connected) logLine(`[console] read error: ${err.message}`, "err");
  });
}

/// Common tail once `port` is open and `writer` is grabbed, regardless of
/// which path got us there (direct USB, or FC passthrough below).
function finishConnect(via) {
  connVia = via;
  setConnected(true, via);
  logLine(`[console] connected (${via === "fc-uart" ? "FC passthrough" : "direct USB"})`);

  port.addEventListener("disconnect", handleUnexpectedDisconnect);

  onLine = handleLine;
  ensureReadLoop();

  statusPollTimer = setInterval(pollStatus, 1000);

  // Confirm from the firmware's own side which port answered — belt and
  // braces against a passthrough attempt that silently didn't take.
  sendCommand({ path: "ping" })
    .then((r) => logLine(`[console] device confirms via=${r.via || "?"} fw=${r.fw || "?"}`))
    .catch((err) => logLine(`[console] ping failed: ${err.message}`, "err"));

  pollStatus();
}

async function connect() {
  if (!("serial" in navigator)) {
    $("unsupportedNotice").hidden = false;
    return;
  }
  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: 115200 });
  } catch (err) {
    if (err.name !== "NotFoundError") logLine(`[console] connect failed: ${err.message}`, "err");
    return;
  }

  writer = port.writable.getWriter();
  finishConnect("usb");
}

// ──────────────────────────────────────────────────────────────────────────
// Betaflight passthrough bootstrap
// ──────────────────────────────────────────────────────────────────────────
// One click in place of: open Betaflight Configurator → CLI tab →
// `serialpassthrough …` → close Configurator → come back here and
// reconnect to the same COM port. We drive the FC's CLI ourselves over the
// port we just opened and then keep using that SAME connection as the
// FPVShutter JSON channel — no second app, no reconnect.
//
// This is the same technique ExpressLRS's own flashing tool
// (BFinitPassthrough.py) uses to reach a receiver wired to an FC UART:
// plain CLI automation ('#' to force CLI mode, then `serialpassthrough`),
// not a special binary MSP command.
//
// `serialpassthrough`'s own argument syntax has changed between Betaflight
// versions:
//   • 2025.12 and below: a zero-based numeric port id (UART3 -> "2"), and the
//     `serial` command's listing was numeric-only too.
//   • 2026.06: the `serial` command now names each port ("serial UART4 …")
//     and `serialpassthrough` takes that same name directly
//     ("serialpassthrough UART4 115200") — a bare numeric id now fails
//     with "Invalid port1".
//   • 2026.12+ (API 1.49): `serial` with no args lists each port claim as a
//     set command ("set msp_2_uart = UART3"); serialpassthrough still takes
//     the port name.
// Rather than hardcode one scheme (and break on the other), we run `serial`
// ourselves first and read which style this firmware actually prints.
const FC_CLI_SETTLE_MS = 400;
const LS_UART_KEY = "fpvshutter.fcUartNumber";
const LS_BAUD_KEY = "fpvshutter.fcUartBaud";

/// Pick the argument `serialpassthrough` wants for `uartNumber`, based on
/// what the `serial` command actually printed (see block comment above).
///   • 2026.06 style: "serial UART3 1 115200 …"
///   • 2026.12+ (API 1.49) style: `serial` with no args prints each port
///     claim as a set command, e.g. "set msp_2_uart = UART3"
/// Both mean serialpassthrough takes the port NAME. If any line shows named
/// ports at all (even for another UART), use the name: an unclaimed UART
/// simply isn't listed on 2026.12, and the numeric id would be rejected.
function resolvePassthroughTarget(serialLines, uartNumber) {
  const legacyNamedRe = new RegExp(`^serial\\s+(UART${uartNumber})\\b`, "i");
  const featureNamedRe = new RegExp(`^set\\s+\\w+_uart\\s*=\\s*(UART${uartNumber})\\b`, "i");
  const anyFeatureLine = /^set\s+\w+_uart\s*=\s*[A-Z]/i;
  const anyLegacyNamed = /^serial\s+(UART|VCP|SOFTSERIAL|LPUART)\w*\s/i;
  let named = null;
  for (const line of serialLines) {
    if (legacyNamedRe.test(line)) return { target: `UART${uartNumber}`, style: "named (2026.06)" };
    if (featureNamedRe.test(line)) return { target: `UART${uartNumber}`, style: "named (2026.12+)" };
    if (!named && anyFeatureLine.test(line)) named = "named (2026.12+, UART not claimed)";
    if (!named && anyLegacyNamed.test(line)) named = "named (2026.06, UART not listed)";
  }
  if (named) return { target: `UART${uartNumber}`, style: named };
  // No named listing seen (older firmware, or a differently-worded
  // listing) — fall back to the legacy zero-based numeric id.
  return { target: String(uartNumber - 1), style: "numeric id (25.12 and below, guessed)" };
}

async function connectViaFcPassthrough() {
  if (!("serial" in navigator)) {
    $("unsupportedNotice").hidden = false;
    return;
  }

  const uartNumber = Number($("fcUartNumber").value);
  const baud = Number($("fcUartBaud").value) || 115200;
  if (!uartNumber || uartNumber < 1) {
    logLine("[console] enter the Betaflight UART number wired to the C3 first (Ports tab)", "err");
    return;
  }
  try {
    localStorage.setItem(LS_UART_KEY, String(uartNumber));
    localStorage.setItem(LS_BAUD_KEY, String(baud));
  } catch (_) {} // best-effort convenience only

  try {
    port = await navigator.serial.requestPort();
    await port.open({ baudRate: baud });
  } catch (err) {
    if (err.name !== "NotFoundError") logLine(`[console] connect failed: ${err.message}`, "err");
    return;
  }

  writer = port.writable.getWriter();
  logLine(`[console] opened FC port at ${baud} baud, requesting CLI…`);
  onLine = (line) => logLine(line, "log-dbg"); // just echo CLI chatter until the bridge is up
  ensureReadLoop();

  try {
    // Nudge a live MSP connection into CLI mode. Harmless if the FC is
    // already sitting at a CLI prompt (it just reprints it) — banner text
    // varies too much across versions to gate on, so this is just pacing.
    await writeLine("#");
    await sleep(FC_CLI_SETTLE_MS);

    logLine("[console] checking this firmware's serialpassthrough argument style…");
    await writeLine("serial");
    // 2026.12+ prints one "set …_uart = …" line per claim plus baud lines,
    // so allow a little longer than the old one-line-per-port listing.
    const serialResp = await collectLines(800);
    const { target, style } = resolvePassthroughTarget(serialResp.lines, uartNumber);
    logLine(`[console] using ${style} — target "${target}"`);

    // Rejection text differs by version: "Invalid port1" (25.12/26.06) vs
    // "Failed parsing port1 (…)" (2026.12+).
    const rejected = (line) => /invalid port|failed parsing port/i.test(line);
    const tryPassthrough = async (t) => {
      logLine(`[console] entering passthrough on ${t} @ ${baud}…`);
      await writeLine(`serialpassthrough ${t} ${baud}`);
      return collectLines(1200, (line) => /forwarding/i.test(line) || rejected(line));
    };

    let result = await tryPassthrough(target);
    if (result.matched && rejected(result.matched)) {
      // The style guess was wrong (e.g. the `serial` listing didn't arrive
      // in time, or a firmware printed something we don't recognise). The
      // FC stays at the CLI after a rejection, so just try the other form.
      const other = /^UART/i.test(target) ? String(uartNumber - 1) : `UART${uartNumber}`;
      logLine(`[console] FC rejected "${target}" (${result.matched.trim()}), retrying as "${other}"…`, "err");
      result = await tryPassthrough(other);
      if (result.matched && rejected(result.matched)) {
        throw new Error(`FC rejected both "${target}" and "${other}" — ${result.matched.trim()}`);
      }
    }
    if (!result.matched) {
      logLine('[console] no "Forwarding" confirmation seen — continuing anyway, check the raw log above', "err");
    }
  } catch (err) {
    logLine(`[console] failed to enter passthrough: ${err.message}`, "err");
    await teardown();
    return;
  }

  // From here the wire is a transparent pipe straight to the C3 — same
  // JSON protocol, same read loop, as the direct-USB path.
  finishConnect("fc-uart");
  logLine("[console] power-cycle the FC to exit passthrough and fly again when you're done");
}

function restorePassthroughFields() {
  try {
    const uart = localStorage.getItem(LS_UART_KEY);
    const baud = localStorage.getItem(LS_BAUD_KEY);
    if (uart) $("fcUartNumber").value = uart;
    if (baud) $("fcUartBaud").value = baud;
  } catch (_) {} // best-effort convenience only
}

async function handleUnexpectedDisconnect() {
  logLine("[console] device disconnected", "err");
  await teardown();
}

async function disconnect() {
  logLine("[console] disconnecting…");
  await teardown();
}

async function teardown() {
  setConnected(false);
  connVia = null;
  try { if (reader) { await reader.cancel(); reader.releaseLock(); } } catch (_) {}
  try { if (writer) { writer.releaseLock(); } } catch (_) {}
  try { if (port) await port.close(); } catch (_) {}
  reader = null;
  writer = null;
  port = null;
  readLoopPromise = null;
  onLine = handleLine;
  rejectPending(new Error("disconnected"));
}

/// Pumps decoded lines from the port to whatever `onLine` currently points
/// at — handleLine() once fully connected, or a temporary bootstrap
/// collector while connectViaFcPassthrough() is still driving the FC's
/// CLI (see collectLines() above). Only ever one reader on the port at a
/// time, so this — not the bootstrap code — is the sole owner of
/// port.readable; the bootstrap just redirects where lines go.
async function readLoop() {
  const decoder = new TextDecoderStream();
  const inputDone = port.readable.pipeTo(decoder.writable).catch(() => {});
  reader = decoder.readable.getReader();

  let buf = "";
  try {
    while (true) {
      const { value, done } = await reader.read();
      if (done) break;
      buf += value;
      let idx;
      while ((idx = buf.indexOf("\n")) >= 0) {
        const line = buf.slice(0, idx).replace(/\r$/, "");
        buf = buf.slice(idx + 1);
        if (line.length > 0) onLine(line);
      }
    }
  } finally {
    try { reader.releaseLock(); } catch (_) {}
    await inputDone;
  }
}

function handleLine(line) {
  const isJson = line.charAt(0) === "{";
  logLine(line, isJson ? "log-json" : "log-dbg");
  if (!isJson) return;

  let obj;
  try {
    obj = JSON.parse(line);
  } catch (_) {
    return; // partial/garbled JSON — ignore, don't crash the console
  }

  if (pendingResolve) {
    clearTimeout(pendingTimer);
    const resolve = pendingResolve;
    pendingResolve = null;
    pendingReject = null;
    resolve(obj);
  }
}

function rejectPending(err) {
  if (pendingReject) {
    clearTimeout(pendingTimer);
    const reject = pendingReject;
    pendingResolve = null;
    pendingReject = null;
    reject(err);
  }
}

/// Send one JSON command and wait for the next '{'-prefixed reply line.
/// Calls are serialized — the protocol only supports one in-flight request.
function sendCommand(obj, timeoutMs = 4000) {
  const run = () => new Promise((resolve, reject) => {
    if (!connected || !writer) { reject(new Error("not connected")); return; }
    pendingResolve = resolve;
    pendingReject = reject;
    pendingTimer = setTimeout(() => {
      pendingResolve = null;
      pendingReject = null;
      reject(new Error(`timeout waiting for reply to ${obj.path}`));
    }, timeoutMs);

    const line = JSON.stringify(obj) + "\n";
    writer.write(new TextEncoder().encode(line)).catch((err) => {
      clearTimeout(pendingTimer);
      pendingResolve = null;
      pendingReject = null;
      reject(err);
    });
  });

  const result = cmdChain.then(run, run);
  // Swallow so one failed command doesn't wedge the chain for later ones.
  cmdChain = result.catch(() => {});
  return result;
}

// ──────────────────────────────────────────────────────────────────────────
// Status polling + rendering
// ──────────────────────────────────────────────────────────────────────────

function fmtSeconds(total) {
  const s = Math.max(0, total | 0);
  const m = Math.floor(s / 60);
  const r = s % 60;
  return `${m}:${String(r).padStart(2, "0")}`;
}

// Standby remaining-record-time, e.g. "5h40m" / "12m" / "45s" -- same
// format as the Web UI's humanTime() (lowercase is fine here; only the OSD
// needs the uppercase variant, see osd_slots.cpp's formatHuman()).
function fmtHuman(total) {
  const s = Math.max(0, total | 0);
  if (s < 60) return `${s}s`;
  const h = Math.floor(s / 3600), m = Math.floor((s % 3600) / 60);
  if (h > 0) return m > 0 ? `${h}h${m}m` : `${h}h`;
  return `${m}m`;
}

function fmtUptime(total) {
  const s = Math.max(0, total | 0);
  const h = Math.floor(s / 3600);
  const m = Math.floor((s % 3600) / 60);
  return h > 0 ? `${h}h${String(m).padStart(2, "0")}m` : `${m}m`;
}

async function pollStatus() {
  try {
    const st = await sendCommand({ path: "status" });
    renderStatus(st);
  } catch (err) {
    logLine(`[console] status poll failed: ${err.message}`, "err");
  }
}

function renderStatus(st) {
  // "cfgLink" in the status reply is how the firmware says it has the
  // Wireless Configurator; older builds don't send it.
  const link = st.cfgLink;
  $("linkState").textContent = !link ? "not available on this firmware"
    : (LINK_STATES[link.st] || "?") + (link.name ? ` (${link.name})` : "");
  $("configuratorLink").disabled = !link;
  if (document.activeElement !== $("configuratorLink")) $("configuratorLink").checked = !!link?.on;
  lastStatus = st;
  $("stCamState").textContent = st.cam?.stateName ?? "—";
  $("stCamName").textContent = st.cam?.name || "(none)";
  $("stCamBatt").textContent = st.cam?.batt >= 0 ? `${st.cam.batt}%` : "—";
  // recTime = elapsed while the camera records, remaining in standby.
  // cam.recording is the camera's own state (older firmware: use rec.desired).
  const camRec = typeof st.cam?.recording === "boolean" ? st.cam.recording : !!st.rec?.desired;
  $("stRecTime").textContent = st.cam?.valid
    ? (camRec ? fmtSeconds(st.cam.recTime) : `${fmtHuman(st.cam.recTime)} left`)
    : "—";
  {
    const c = st.cam || {};
    const parts = [c.res && c.fps ? `${c.res}${c.ar ? " " + c.ar : ""} ${c.fps}fps` : (c.res || ""),
                   c.mode || "", c.eis ? `EIS ${c.eis}` : "",
                   typeof c.freeMb === "number" && c.freeMb >= 0 ? `${(c.freeMb / 1024).toFixed(1)} GB free` : "",
                   ["", "warm", "TOO HOT", "OVERHEAT"][c.temp] || ""].filter(Boolean);
    $("stVideo").textContent = c.ready && parts.length ? parts.join(" · ") : "—";
  }
  $("stDesired").textContent = st.rec?.desired ? "ON" : "off";
  $("stRcValue").textContent = st.rec
    ? `${st.rec.rcValue} us (${chName(st.rec.auxCh)})${st.rec.roa ? " · ignored, arm mode" : ""}`
    : "—";
  $("stFc").textContent = st.fc?.alive
    ? `${st.fc.armed ? "ARMED" : "disarmed"} · ${(st.fc.vbat10 / 10).toFixed(1)}V · ${st.fc.board || ""}`
    : "no link";
  $("stWifi").textContent = st.wifiOn ? `up (${st.sys?.ip || "?"})` : "off";
  $("stHeap").textContent = st.heap ? `${(st.heap / 1024).toFixed(1)} KB` : "—";
  $("stUptime").textContent = st.sys?.uptime != null ? fmtUptime(st.sys.uptime) : "—";
  $("stVersion").textContent = st.sys?.version || "—";
  $("stLastError").textContent = st.lastError || "none";

  renderCameraLists(st);

  if (!formsPopulated) {
    populateForms(st);
    formsPopulated = true;
  } else {
    syncOsdEditor(st);
  }
}

function renderCameraLists(st) {
  const savedEl = $("savedCamList");
  const cams = st.cams || [];
  savedEl.innerHTML = "";
  if (cams.length === 0) {
    savedEl.innerHTML = '<li class="muted">No saved cameras</li>';
  } else {
    cams.forEach((c, i) => {
      const li = document.createElement("li");
      if (c.a) li.classList.add("active");
      const typeName = camTypeName(c.t);
      li.innerHTML = `
        <span>
          <span class="cam-name">${escapeHtml(c.n)}</span>
          <span class="cam-meta"> · ${typeName} · ${c.m} · ${c.on ? "online" : "offline"}${c.a ? " · active" : ""}</span>
        </span>
        <span class="cam-actions">
          <button class="btn small" data-action="select" data-idx="${i}">Select</button>
          <button class="btn small danger" data-action="remove" data-idx="${i}">Remove</button>
        </span>`;
      savedEl.appendChild(li);
    });
  }

  const pendingEl = $("pendingCamList");
  const pending = st.pending_cams || [];
  $("scanStatus").textContent = st.scanning ? "scanning…" : "";
  pendingEl.innerHTML = "";
  if (pending.length === 0) {
    pendingEl.innerHTML = `<li class="muted">${st.scanning ? "Scanning…" : "No scan results yet"}</li>`;
  } else {
    pending.forEach((p) => {
      const li = document.createElement("li");
      li.innerHTML = `
        <span>
          <span class="cam-name">${escapeHtml(p.n)}</span>
          <span class="cam-meta"> · ${p.t} · ${p.mac} · ${p.r} dBm</span>
        </span>
        <span class="cam-actions">
          <button class="btn small" data-action="pair" data-mac="${p.mac}" data-type="${scanResultType(p)}">Pair &amp; Save</button>
        </span>`;
      pendingEl.appendChild(li);
    });
  }
}

// CameraType: 0 = DJI Osmo Nano, 1 = GoPro, 2 = DJI Osmo Action (2),
// 3 = DJI Osmo Action 4 / 5 Pro / 6 and Osmo 360 (R SDK backend).
const CAM_TYPE_NAMES = { 0: "DJI Osmo Nano", 1: "GoPro", 2: "DJI Osmo Action", 3: "DJI Osmo Action 4+" };
function camTypeName(t) { return CAM_TYPE_NAMES[t] || "DJI"; }
// Numeric type of a scan result. Newer firmware sends "ty"; older firmware
// only the display string "t", where anything but "GoPro" meant DJI (Nano).
function scanResultType(p) {
  return typeof p.ty === "number" ? p.ty : (p.t === "GoPro" ? 1 : 0);
}

function escapeHtml(s) {
  return String(s ?? "").replace(/[&<>"']/g, (c) => (
    { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]
  ));
}

// ──────────────────────────────────────────────────────────────────────────
// OSD layout editor (label + up to 4 elements per Custom Message)
// ──────────────────────────────────────────────────────────────────────────
// Text is rendered client-side by osd-format.js (a mirror of the firmware's
// osd_format.cpp), so the preview follows every edit before it's saved, and
// can use canned sample states instead of the live camera.
const OF = window.OsdFormat;
let osdEdit = null;      // [{e:[4 ids], l:""}] being edited
let osdDirty = false;    // unsaved edits: don't overwrite from status polls
let osdLegacy = false;   // firmware <= v2.3: single-choice slots only
let osdSupKey = "";

function buildOsdEditor(st) {
  const host = $("osdSlots");
  host.innerHTML = "";
  osdLegacy = !Array.isArray(st.osdCfg);
  $("osdSrc").closest("label").hidden = osdLegacy;
  $("btnRevertOsd").hidden = osdLegacy;
  const canvasAttrs = `class="osd-preview" width="${OSD_MAX_TEXT_LEN * OSD_FONT_GLYPH_W * OSD_FONT_SCALE}" height="${OSD_FONT_GLYPH_H * OSD_FONT_SCALE}"`;

  if (osdLegacy) {
    // Older firmware: the original one-dropdown-per-slot form, preview = the
    // text the device last sent.
    const slots = st.slots || [0, 0, 0, 0];
    const osdText = st.osd || ["", "", "", ""];
    slots.forEach((val, i) => {
      const wrap = document.createElement("div");
      wrap.className = "osd-slot";
      const opts = OSD_SLOT_NAMES.map((name, idx) =>
        `<option value="${idx}" ${idx === val ? "selected" : ""}>${name}</option>`).join("");
      wrap.innerHTML = `
        <label>Custom Message ${i + 1}
          <select data-slot="${i}">${opts}</select>
        </label>
        <canvas ${canvasAttrs} data-text="${escapeHtml(osdText[i] || "")}"></canvas>`;
      host.appendChild(wrap);
      drawOsdPreview(wrap.querySelector("canvas"), osdText[i] || "");
    });
    logLine("[console] firmware has no per-element OSD layout -- showing the classic slot picker (update firmware for the new editor)");
    return;
  }

  const src = $("osdSrc");
  if (src.options.length === 1) {
    Object.entries(OF.SAMPLES).forEach(([k, v]) => src.add(new Option(v.name, k)));
    src.addEventListener("change", renderOsdPreview);
  }
  for (let i = 0; i < 4; i++) {
    const wrap = document.createElement("div");
    wrap.className = "osd-slot";
    let els = "";
    for (let k = 0; k < OF.ELEMS_PER_SLOT; k++) {
      els += `<select data-slot="${i}" data-k="${k}" aria-label="Custom Message ${i + 1} element ${k + 1}"></select>`;
    }
    wrap.innerHTML = `
      <div class="osd-head">Custom Message ${i + 1}
        <input type="text" data-label="${i}" maxlength="${OF.LABEL_MAX}" placeholder="label" spellcheck="false" autocomplete="off" aria-label="Custom Message ${i + 1} label">
        <span class="osd-count" data-count="${i}"></span>
      </div>
      <div class="osd-els">${els}</div>
      <canvas ${canvasAttrs} data-preview="${i}"></canvas>
      <div class="osd-warn" data-warn="${i}"></div>`;
    host.appendChild(wrap);
  }
  host.querySelectorAll("input[data-label]").forEach((inp) =>
    inp.addEventListener("input", () => {
      if (!osdEdit) return;
      osdDirty = true;
      osdEdit[+inp.dataset.label].l = inp.value;
      renderOsdPreview();
    }));
  host.querySelectorAll("select[data-k]").forEach((sel) =>
    sel.addEventListener("change", () => {
      if (!osdEdit) return;
      osdDirty = true;
      osdEdit[+sel.dataset.slot].e[+sel.dataset.k] = Number(sel.value);
      renderOsdPreview();
    }));
  osdSupKey = "";
  osdDirty = false;
  syncOsdEditor(st);
}

/// Called on every status reply: refresh "n/a" markers, reload the saved
/// layout unless the user is mid-edit, and re-render the preview.
function syncOsdEditor(st) {
  if (osdLegacy || !Array.isArray(st.osdCfg) || !$("osdSlots").querySelector("select[data-k]")) return;
  const key = `${st.osdSup}/${st.cam?.type}`;
  if (key !== osdSupKey) {
    osdSupKey = key;
    $("osdSlots").querySelectorAll("select[data-k]").forEach((sel) => {
      const v = sel.value;
      sel.innerHTML = "";
      OF.ELEMENTS.forEach((el) => {
        const o = new Option(el.name + (OF.supported(st, el.id) ? "" : " · n/a"), el.id);
        o.title = el.eg || "";
        sel.add(o);
      });
      if (v !== "") sel.value = v;
    });
  }
  if (!osdDirty) {
    osdEdit = st.osdCfg.map((c) => ({ e: [0, 1, 2, 3].map((k) => (c.e && c.e[k]) | 0), l: c.l || "" }));
    osdEdit.forEach((c, i) => {
      const inp = document.querySelector(`#osdSlots input[data-label="${i}"]`);
      if (document.activeElement !== inp) inp.value = c.l;
      c.e.forEach((id, k) => { document.querySelector(`#osdSlots select[data-slot="${i}"][data-k="${k}"]`).value = id; });
    });
  }
  renderOsdPreview();
}

function renderOsdPreview() {
  if (!osdEdit || osdLegacy) return;
  const st = lastStatus;
  const srcKey = $("osdSrc").value;
  const ctx = srcKey === "live" ? OF.ctxFromStatus(st) : OF.SAMPLES[srcKey].ctx;
  const camName = st?.cam?.model || st?.cam?.name || "this camera";
  osdEdit.forEach((cfg, i) => {
    const r = OF.slot(cfg, ctx);
    const canvas = document.querySelector(`#osdSlots canvas[data-preview="${i}"]`);
    canvas.dataset.text = r.text;
    canvas.title = r.text;
    drawOsdPreview(canvas, r.text);
    const cnt = document.querySelector(`#osdSlots [data-count="${i}"]`);
    cnt.textContent = `${r.text.length}/${OF.MAX_LEN}`;
    cnt.classList.toggle("over", r.dropped.length > 0);
    const warn = [];
    if (r.dropped.length) warn.push(`Won't fit: ${r.dropped.map((id) => OF.ELEMENTS[id].name).join(", ")}`);
    const na = cfg.e.filter((id) => id && !OF.supported(st, id));
    if (na.length) warn.push(`${na.map((id) => OF.ELEMENTS[id].name).join(", ")}: not reported by ${camName}`);
    document.querySelector(`#osdSlots [data-warn="${i}"]`).textContent = warn.join(" · ");
  });
}

// Record on arm and the RC switch are exclusive trigger modes: dim whichever
// side is inactive so it's obvious which settings actually apply.
function syncTriggerMode() {
  const roa = $("recordOnArm").checked;
  const sod = $("stopOnDisarm").checked;
  $("switchFields").style.opacity = roa ? 0.55 : 1;
  $("switchIgnored").hidden = !roa;
  $("stopOnDisarm").disabled = !roa;
  $("sodLabel").style.opacity = roa ? 1 : 0.55;
  $("stopOnDisarmDelay").disabled = !(roa && sod);
  $("sodDelayLabel").style.opacity = roa && sod ? 1 : 0.55;
}

function populateForms(st) {
  $("camType").value = String(st.cam?.type ?? 0);

  $("auxChannel").value = st.rec?.auxCh ?? "";
  $("threshold").value = st.rec?.thr ?? "";
  $("debounce").value = st.rec?.deb ?? "";
  $("recordOnArm").checked = !!st.rec?.roa;
  $("stopOnDisarm").checked = !!st.rec?.sod;
  $("stopOnDisarmDelay").value = st.rec?.sodDelay ?? 0;
  syncTriggerMode();

  buildOsdEditor(st);

  $("apSsid").value = "";
  $("apPass").value = "";
  $("wifiSwitch").value = st.wifiSwitch ?? -1;
  $("scanAll").checked = !!st.scanAll;
  $("wifiApEnabled").checked = st.wifiApEnabled !== false;
  $("blePower").value = String(st.blePower ?? 2);
}

// ConfiguratorLinkState in src/configurator_link.h
const LINK_STATES = ["off", "restart needed to turn it on", "waiting for the FC", "ready",
  "app connected", "hidden while armed", "paused (USB passthrough or update running)", "error"];

// ──────────────────────────────────────────────────────────────────────────
// OTA firmware update
// ──────────────────────────────────────────────────────────────────────────
// Flashes new firmware over whichever serial link this console already has
// open -- the direct USB-CDC cable, or a live Betaflight passthrough
// session -- by driving the firmware's own "ota" line-protocol commands
// (serial_config.cpp: begin/chunk/end/abort), which write into the C3's
// inactive OTA partition via the same Update.h mechanism the Wi-Fi
// /api/ota HTTP upload already uses. This is what makes it possible to
// reflash the C3 through an FC-UART passthrough without ever unplugging it
// from the quad -- the same idea ExpressLRS's own configurator uses to
// reflash a receiver wired to an FC UART.
//
// The firmware's line buffer is a fixed 512 bytes (LineAssembler in
// serial_config.cpp), so firmware bytes travel base64-encoded in
// OTA_CHUNK_BYTES-sized pieces, one chunk per request/reply round trip via
// the same serialized sendCommand() used for every other command here.
// Keep OTA_CHUNK_BYTES in sync with OTA_CHUNK_MAX_BYTES in src/config.h.
const OTA_CHUNK_BYTES = 256;

let otaCancelRequested = false;

function bytesToBase64(bytes) {
  let binary = "";
  for (let i = 0; i < bytes.length; i++) binary += String.fromCharCode(bytes[i]);
  return btoa(binary);
}

function setOtaUi({ running, progress = 0, status }) {
  $("otaProgressBar").style.width = `${Math.round(progress * 100)}%`;
  if (status != null) $("otaStatus").textContent = status;
  $("btnOtaFlash").disabled = running || $("otaFile").files.length === 0;
  $("btnOtaCancel").hidden = !running;
  $("otaFile").disabled = running;
}

/// Push `file` (an ArrayBuffer-able .bin) into the device over the current
/// connection. Throws on failure -- the caller (wireStaticActions' click
/// handler) is responsible for surfacing the error.
async function otaFlash(file) {
  if (!connected) throw new Error("not connected");
  otaCancelRequested = false;

  // The 1s status poll shares the same serialized command queue as the OTA
  // chunks below -- left running, it just interleaves extra round trips
  // between every chunk and clutters the log with poll failures once the
  // device starts rebooting. Pause it for the duration of the transfer and
  // resume it only if we're still connected once it's done (a direct-USB
  // reboot tears the connection down on its own, which already stops it).
  if (statusPollTimer) { clearInterval(statusPollTimer); statusPollTimer = null; }

  const buf = new Uint8Array(await file.arrayBuffer());
  const total = buf.length;
  logLine(`[console] OTA: starting flash of "${file.name}" (${total} bytes) via ${connVia}`);
  setOtaUi({ running: true, progress: 0, status: `Starting -- ${total} bytes…` });

  try {
    // Deliberately NOT sending "size" here, even though it's a real byte
    // count we already have in hand: passing a known size makes the
    // firmware's Update.begin() erase the WHOLE required flash region in
    // one upfront blocking call, which for a multi-hundred-KB+ image can
    // block the device's main loop for many seconds -- long enough to blow
    // both this request's own timeout and the FC-UART idle window that
    // keeps MSP polling off the wire during a passthrough session (see
    // serialConfigFcUartActive() in serial_config.cpp). Omitting it makes
    // the firmware fall back to UPDATE_SIZE_UNKNOWN, which erases
    // incrementally as chunks stream in instead -- the same approach the
    // existing Wi-Fi /api/ota upload already uses. Confirmed against real
    // hardware: with a size, "begin" alone can take well over the old 8s
    // timeout on a ~1.2MB image and corrupt the reply with stray MSP bytes.
    const begin = await sendCommand({ path: "ota", action: "begin" }, 15000);
    if (!begin.ok) throw new Error(begin.error || "device rejected OTA begin");

    let sent = 0;
    for (let off = 0; off < total; off += OTA_CHUNK_BYTES) {
      if (otaCancelRequested) throw new Error("cancelled");
      const chunk = buf.subarray(off, Math.min(off + OTA_CHUNK_BYTES, total));
      const r = await sendCommand({ path: "ota", action: "chunk", data: bytesToBase64(chunk) }, 15000);
      if (!r.ok) throw new Error(r.error || "chunk write failed");
      sent += chunk.length;
      setOtaUi({ running: true, progress: sent / total, status: `Flashing… ${sent} / ${total} bytes` });
    }

    setOtaUi({ running: true, progress: 1, status: "Finalizing…" });
    const end = await sendCommand({ path: "ota", action: "end" }, 20000);
    if (!end.ok) throw new Error(end.error || "device rejected OTA end");

    // Success -- the device is now rebooting into the new firmware. Over a
    // direct USB-CDC cable that's a real re-enumeration (this SerialPort
    // will fire "disconnect", same as an unplug), so the user has to press
    // Connect again once it reappears. Over FC passthrough the FC's own USB
    // port never closes -- only the C3 on the far end of the UART reboots
    // -- so once the new firmware's setup() runs, replies just start
    // flowing again on this same connection with no user action needed.
    logLine("[console] OTA: flash succeeded, device rebooting into new firmware");
    setOtaUi({
      running: false, progress: 1,
      status: connVia === "fc-uart"
        ? "Flashed. Device is rebooting into the new firmware -- this console will reconnect automatically once it's back."
        : "Flashed. Device is rebooting and will re-enumerate as a new USB device -- click Connect again once it reappears.",
    });
  } catch (err) {
    // Best-effort: tell the firmware to bail out of the write it's
    // mid-way through so a retry can start clean. If the link itself
    // died (e.g. an actual unplug) this just times out and is swallowed
    // -- there's nothing left on the other end to abort.
    try { await sendCommand({ path: "ota", action: "abort" }, 2000); } catch (_) {}
    setOtaUi({ running: false, progress: 0, status: `Failed: ${err.message}` });
    throw err;
  } finally {
    // Resume normal polling if the connection is still alive -- this is
    // also what makes the FC-passthrough auto-recovery work: once the
    // rebooted firmware starts answering again, the next poll just
    // succeeds on its own. A direct-USB reboot instead fires "disconnect"
    // and setConnected(false) already clears statusPollTimer for us.
    if (connected && !statusPollTimer) statusPollTimer = setInterval(pollStatus, 1000);
  }
}

// ──────────────────────────────────────────────────────────────────────────
// Actions
// ──────────────────────────────────────────────────────────────────────────

async function runAction(btn, fn) {
  const original = btn.textContent;
  btn.disabled = true;
  try {
    await fn();
  } catch (err) {
    logLine(`[console] action failed: ${err.message}`, "err");
  } finally {
    btn.disabled = false;
    btn.textContent = original;
  }
}

// Like runAction(), but for inputs that act on change (checkbox/select):
// only toggles disabled. runAction() restores btn.textContent, which on a
// <select> would wipe out its <option>s.
async function runControlAction(ctrl, fn) {
  ctrl.disabled = true;
  try {
    await fn();
  } catch (err) {
    logLine(`[console] action failed: ${err.message}`, "err");
  } finally {
    ctrl.disabled = false;
  }
}

// Switch channels are raw MSP_RC indices, which Betaflight sends as Roll,
// Pitch, Yaw, Throttle, AUX1... so only 4..15 (AUX1-AUX12 = CH5-CH16) are
// offered; the firmware rejects 0-3 (the sticks).
const chName = (i) => (i >= 4 ? `AUX${i - 3} / CH${i + 1}` : `CH${i + 1} (stick!)`);
function buildChannelSelects() {
  const aux = $("auxChannel"), wifi = $("wifiSwitch");
  if (aux.options.length) return;
  wifi.add(new Option("Not assigned", "-1"));
  for (let i = 4; i <= 15; i++) {
    aux.add(new Option(chName(i), String(i)));
    wifi.add(new Option(chName(i), String(i)));
  }
}

function wireStaticActions() {
  buildChannelSelects();
  $("btnConnect").addEventListener("click", connect);
  $("btnConnectPassthrough").addEventListener("click", (e) => runAction(e.target, connectViaFcPassthrough));
  $("btnDisconnect").addEventListener("click", disconnect);

  $("btnStart").addEventListener("click", (e) =>
    runAction(e.target, () => sendCommand({ path: "command", cmd: "start" })));
  $("btnStop").addEventListener("click", (e) =>
    runAction(e.target, () => sendCommand({ path: "command", cmd: "stop" })));
  $("btnReboot").addEventListener("click", (e) => {
    if (!confirm("Reboot the FPVShutter device?")) return;
    runAction(e.target, () => sendCommand({ path: "command", cmd: "reboot" }));
  });

  // Scan follows the Web UI flow: the chosen model decides which backend
  // runs the scan (and therefore which type results are paired as), so
  // switch the backend first if it differs -- no separate "apply" step.
  $("btnScan").addEventListener("click", (e) =>
    runAction(e.target, async () => {
      const want = Number($("camType").value);
      if (lastStatus?.cam?.type !== want) {
        const s = await sendCommand({ path: "settings", camera: want });
        if (!s.ok) throw new Error(s.error || "failed to switch camera model");
        logLine(`[console] camera model -> ${camTypeName(want)}`);
      }
      const r = await sendCommand({ path: "camera", scan: true });
      if (!r.ok) throw new Error(r.error || "failed");
    }));

  // Radio settings apply as soon as they change, same as the Web UI.
  $("wifiApEnabled").addEventListener("change", (e) => {
    const want = e.target.checked;
    runControlAction(e.target, async () => {
      try {
        const r = await sendCommand({ path: "settings", wifiApEnabled: want });
        if (!r.ok) throw new Error(r.error || "failed");
        logLine(`[console] Wi-Fi access point ${want ? "enabled" : "turned off"}`);
      } catch (err) {
        e.target.checked = !want;
        throw err;
      }
    });
  });

  $("blePower").addEventListener("change", (e) =>
    runControlAction(e.target, async () => {
      const r = await sendCommand({ path: "settings", blePower: Number(e.target.value) });
      if (!r.ok) throw new Error(r.error || "failed");
      logLine(`[console] Bluetooth power -> ${e.target.selectedOptions[0].textContent}`);
    }));

  $("configuratorLink").addEventListener("change", (e) => {
    const want = e.target.checked;
    runControlAction(e.target, async () => {
      try {
        const r = await sendCommand({ path: "settings", configuratorLink: want });
        if (!r.ok) throw new Error(r.error || "failed");
        logLine(`[console] Wireless Configurator ${want ? "on after a restart" : "off"}`);
      } catch (err) {
        e.target.checked = !want;
        throw err;
      }
    });
  });

  $("savedCamList").addEventListener("click", (e) => {
    const btn = e.target.closest("button[data-action]");
    if (!btn) return;
    const idx = Number(btn.dataset.idx);
    const action = btn.dataset.action;
    runAction(btn, async () => {
      const body = { path: "camera" };
      body[action] = idx;
      const r = await sendCommand(body);
      if (!r.ok) throw new Error(r.error || "failed");
      await pollStatus();
    });
  });

  $("pendingCamList").addEventListener("click", (e) => {
    const btn = e.target.closest("button[data-action='pair']");
    if (!btn) return;
    runAction(btn, async () => {
      const r = await sendCommand({
        path: "camera",
        pair: true,
        mac: btn.dataset.mac,
        type: Number(btn.dataset.type),
      });
      if (!r.ok) throw new Error(r.error || "failed");
      await pollStatus();
    });
  });

  $("recordOnArm").addEventListener("change", syncTriggerMode);
  $("stopOnDisarm").addEventListener("change", syncTriggerMode);

  $("btnSaveSwitch").addEventListener("click", (e) =>
    runAction(e.target, async () => {
      const r = await sendCommand({
        path: "settings",
        auxChannel: Number($("auxChannel").value),
        threshold: Number($("threshold").value),
        debounce: Number($("debounce").value),
        recordOnArm: $("recordOnArm").checked,
        stopOnDisarm: $("stopOnDisarm").checked,
        stopOnDisarmDelay: Number($("stopOnDisarmDelay").value),
      });
      if (!r.ok) throw new Error(r.error || "failed");
    }));

  $("btnSaveOsd").addEventListener("click", (e) =>
    runAction(e.target, async () => {
      const body = { path: "settings" };
      if (osdLegacy) {
        document.querySelectorAll("#osdSlots select[data-slot]").forEach((sel) => {
          body[`slot${sel.dataset.slot}`] = Number(sel.value);
        });
      } else {
        if (!osdEdit) throw new Error("no status from the device yet");
        osdEdit.forEach((c, i) => {
          body[`osd${i}`] = c.e.filter((id) => id).join(",");
          body[`lbl${i}`] = OF.sanitizeLabel(c.l);
        });
      }
      const r = await sendCommand(body);
      if (!r.ok) throw new Error(r.error || "failed");
      osdDirty = false;
      logLine("[console] OSD layout saved");
    }));

  $("btnRevertOsd").addEventListener("click", () => {
    osdDirty = false;
    if (lastStatus) syncOsdEditor(lastStatus);
  });

  $("btnSaveWifi").addEventListener("click", (e) =>
    runAction(e.target, async () => {
      const body = {
        path: "settings",
        wifiSwitch: Number($("wifiSwitch").value),
        scanAll: $("scanAll").checked,
      };
      // Credentials only travel when an SSID was typed. Previously a blank
      // password field was always sent as pass:"" -- so saving ANY setting on
      // this card silently turned the AP into an open network.
      const ssid = $("apSsid").value.trim();
      if (ssid) {
        body.ssid = ssid;
        body.pass = $("apPass").value;
      }
      const r = await sendCommand(body);
      if (!r.ok) throw new Error(r.error || "failed");
      if (r.apRestart) logLine("[console] Wi-Fi AP (re)starting");
      if (r.apStop) logLine("[console] Wi-Fi AP turned off (master switch)");
    }));

  $("btnMsp").addEventListener("click", (e) =>
    runAction(e.target, async () => {
      const cmd = Number($("mspCmd").value);
      const r = await sendCommand({ path: "msp", cmd });
      $("mspResult").textContent = JSON.stringify(r, null, 2);
      if (!r.ok) throw new Error(r.error || "failed");
    }));

  $("btnClearLog").addEventListener("click", () => { $("rawLog").innerHTML = ""; });

  $("otaFile").addEventListener("change", () => {
    const f = $("otaFile").files[0];
    $("btnOtaFlash").disabled = !f;
    $("otaStatus").textContent = f ? `${f.name} -- ${f.size} bytes, ready to flash` : "";
    $("otaProgressBar").style.width = "0%";
  });

  $("btnOtaFlash").addEventListener("click", (e) => {
    const f = $("otaFile").files[0];
    if (!f) return;
    if (!confirm(
      `Flash "${f.name}" (${f.size} bytes) to this device now?\n\n` +
      "The device will be unresponsive to normal commands until this finishes, " +
      "then it reboots into the new firmware. Don't disconnect or power off the " +
      "board while this is in progress."
    )) return;
    runAction(e.target, () => otaFlash(f));
  });

  $("btnOtaCancel").addEventListener("click", () => { otaCancelRequested = true; });
}

if (!("serial" in navigator)) {
  $("unsupportedNotice").hidden = false;
}
restorePassthroughFields();
wireStaticActions();
