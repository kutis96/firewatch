/* SPDX-License-Identifier: MIT — FireWatch UI (vanilla JS, no build step) */
"use strict";

const $ = (id) => document.getElementById(id);

// ---------- units & canonical form (DESIGN.md §4.1) ----------
// Wire/API values are canonical uint16 Kelvin x 10. Display conversion is a
// client-side concern only.
let UNIT = localStorage.getItem("fw_unit") || "c"; // c | k | f
const canonToC = (v) => v / 10 - 273.15;
const cToCanon = (c) => Math.round((c + 273.15) * 10);
function fmt(v, digits = 1) {
  const c = canonToC(v);
  if (UNIT === "k") return (v / 10).toFixed(digits) + " K";
  if (UNIT === "f") return ((c * 9) / 5 + 32).toFixed(digits) + " °F";
  return c.toFixed(digits) + " °C";
}

// ---------- palettes (256-entry LUTs from anchor stops) ----------
function makeLut(stops) {
  const lut = new Uint8Array(768);
  for (let i = 0; i < 256; i++) {
    const t = i / 255 * (stops.length - 1);
    const a = Math.min(stops.length - 2, Math.floor(t));
    const f = t - a;
    for (let ch = 0; ch < 3; ch++) lut[i * 3 + ch] = Math.round(stops[a][ch] + (stops[a + 1][ch] - stops[a][ch]) * f);
  }
  return lut;
}
const PALETTES = {
  ironbow: makeLut([[8, 0, 36], [84, 15, 109], [172, 53, 102], [230, 99, 58], [252, 160, 19], [255, 233, 64]]),
  jet: makeLut([[0, 0, 131], [0, 60, 170], [0, 170, 255], [0, 255, 255], [170, 255, 0], [255, 170, 0], [255, 0, 0], [131, 0, 0]]),
  gray: makeLut([[0, 0, 0], [255, 255, 255]]),
};

// ---------- REST helper (token for auth-enabled deployments) ----------
// When the device requires a bearer token, the first 401 prompts for it once;
// the token is remembered in localStorage (per origin) and reused, including
// for the WS connection (?token= fallback).
function apiToken() { return localStorage.getItem("fw_token") || ""; }
let lastPromptAt = 0; // rate-limit the 401 prompt: background pollers must
                      // not spam window.prompt every few seconds
async function api(method, path, body) {
  const send = (token) => {
    const headers = {};
    if (body !== undefined) headers["Content-Type"] = "application/json";
    if (token) headers["Authorization"] = "Bearer " + token;
    return fetch(path, { method, headers, body: body !== undefined ? JSON.stringify(body) : undefined });
  };
  let r = await send(apiToken());
  if (r.status === 401) {
    const now = Date.now();
    if (now - lastPromptAt < 15000) throw new Error("HTTP 401 - authorization required");
    lastPromptAt = now;
    const t = window.prompt("This device requires a bearer token:");
    if (!t) throw new Error("HTTP 401 - authorization required");
    localStorage.setItem("fw_token", t);
    r = await send(t);
    if (r.status === 401) { localStorage.removeItem("fw_token"); throw new Error("HTTP 401 - token rejected"); }
  }
  let data = null;
  try { data = await r.json(); } catch (_) {}
  if (!r.ok) throw new Error((data && data.error) || ("HTTP " + r.status));
  return data;
}

// ---------- tabs ----------
document.querySelectorAll("#tabs button").forEach((b) =>
  b.addEventListener("click", () => {
    document.querySelectorAll("#tabs button").forEach((x) => x.classList.remove("active"));
    document.querySelectorAll(".tab").forEach((x) => x.classList.remove("active"));
    b.classList.add("active");
    $("tab-" + b.dataset.tab).classList.add("active");
  })
);
function showTab(name) { const b = document.querySelector(`#tabs button[data-tab="${name}"]`); if (b) b.click(); }

// ---------- live view: WebSocket binary frames (DESIGN.md §4.2/§4.3) ----------
const view = $("view");
const vctx = view.getContext("2d");
let off = document.createElement("canvas");
let octx = off.getContext("2d");
let prevIdx = -1;
let drops = 0;
let fpsCount = 0, fpsShown = 0, lastFpsT = Date.now();
let rulesCache = []; // rule ROIs drawn as overlays (refreshed by loadRules)

// ---------- display-space interaction: rotation, markers, hover, ROI drag ----------
// Rotation is a DISPLAY-ONLY concern (sensor placement in the real world).
// Markers and drawn ROIs are stored in SENSOR space (normalized 0..1), so
// they survive rotation changes and sensor swaps, and drawn ROIs round-trip
// correctly into the rule engine, which evaluates in sensor coordinates.
const UP = 8; // upscale factor: sensor pixel -> UP×UP canvas block
let rot = parseInt(localStorage.getItem("fw_rot") || "0", 10) % 360;
if (![0, 90, 180, 270].includes(rot)) rot = 0;
let mirror = parseInt(localStorage.getItem("fw_mirror") || "0", 10) & 3; // bit0: horizontal, bit1: vertical
let frameData = { w: 0, h: 0, px: null }; // latest frame, sensor space
let markers = loadMarkers();               // [{x,y}] normalized sensor space
let pendingRoi = null;                     // {x,y,w,h} normalized, drawn while adjusting

function loadMarkers() {
  try { const m = JSON.parse(localStorage.getItem("fw_markers") || "[]"); return Array.isArray(m) ? m.slice(0, 64) : []; }
  catch (_) { return []; }
}
function saveMarkers() { localStorage.setItem("fw_markers", JSON.stringify(markers)); }

// Display-canvas pixel -> sensor pixel (exact inverse of the blit transform).
// Mirror is applied first (display-space flip), then the rotation mapping —
// same composition the blit transform uses, so overlays stay glued to pixels.
function canvasToSensor(mx, my) {
  const W = frameData.w, H = frameData.h;
  if (!W || !frameData.px) return null;
  if (mirror & 1) mx = view.width - 1 - mx;
  if (mirror & 2) my = view.height - 1 - my;
  const cx = Math.floor(mx / UP), cy = Math.floor(my / UP);
  let sx, sy;
  if (rot === 90)       { sx = cy;          sy = H - 1 - cx; }
  else if (rot === 180) { sx = W - 1 - cx; sy = H - 1 - cy; }
  else if (rot === 270) { sx = W - 1 - cy; sy = cx; }
  else                   { sx = cx;          sy = cy; }
  return [Math.min(W - 1, Math.max(0, sx)), Math.min(H - 1, Math.max(0, sy))];
}

// Sensor pixel -> display-canvas pixel (top-left of the UP×UP block).
// Flips are involutions, so applying the same mirror at the end yields the
// exact inverse of canvasToSensor.
function sensorToCanvas(sx, sy) {
  const W = frameData.w, H = frameData.h;
  let dx, dy;
  if (rot === 90)       { dx = (H - 1 - sy) * UP; dy = sx * UP; }
  else if (rot === 180) { dx = (W - 1 - sx) * UP; dy = (H - 1 - sy) * UP; }
  else if (rot === 270) { dx = sy * UP;            dy = (W - 1 - sx) * UP; }
  else                   { dx = sx * UP;            dy = sy * UP; }
  if (mirror & 1) dx = view.width - 1 - dx;
  if (mirror & 2) dy = view.height - 1 - dy;
  return [dx, dy];
}

// Stroke an axis-aligned rect given in sensor-pixel coords (fractions ok);
// rotation maps axis-aligned to axis-aligned, so min/max over the corners.
function strokeSensorRect(x0, y0, x1, y1, color, lw, dash) {
  const c = [sensorToCanvas(x0, y0), sensorToCanvas(x1, y0), sensorToCanvas(x0, y1), sensorToCanvas(x1, y1)];
  let minx = Infinity, miny = Infinity, maxx = -Infinity, maxy = -Infinity;
  for (const pt of c) {
    if (pt[0] < minx) minx = pt[0]; if (pt[0] > maxx) maxx = pt[0];
    if (pt[1] < miny) miny = pt[1]; if (pt[1] > maxy) maxy = pt[1];
  }
  vctx.strokeStyle = color; vctx.lineWidth = lw; vctx.setLineDash(dash);
  vctx.strokeRect(minx + 0.5, miny + 0.5, Math.max(1, maxx - minx - 1), Math.max(1, maxy - miny - 1));
}

// Overlays, drawn after the (rotated) blit: rule ROI outlines (dashed white /
// solid red in alarm), the pending drawn ROI (yellow), and persistent markers
// (crosshair + live temperature label).
function drawOverlays() {
  const W = frameData.w, H = frameData.h;
  if (!W) return;
  vctx.save();
  for (const r of rulesCache) {
    const roi = r.roi || { x: 0, y: 0, w: 1, h: 1 };
    if (roi.x <= 0 && roi.y <= 0 && roi.w >= 1 && roi.h >= 1) continue;
    const alarm = r.state === "alarm";
    strokeSensorRect(roi.x * W, roi.y * H, (roi.x + roi.w) * W, (roi.y + roi.h) * H,
                     alarm ? "#ff2222" : "rgba(255, 255, 255, 0.85)", alarm ? 2 : 1, alarm ? [] : [4, 3]);
  }
  if (pendingRoi) {
    strokeSensorRect(pendingRoi.x * W, pendingRoi.y * H,
                     (pendingRoi.x + pendingRoi.w) * W, (pendingRoi.y + pendingRoi.h) * H,
                     "#ffd97e", 2, [6, 4]);
  }
  vctx.setLineDash([]);
  vctx.font = "12px monospace";
  vctx.textBaseline = "top";
  for (const m of markers) {
    const sx = Math.min(W - 1, Math.max(0, Math.round(m.x * W)));
    const sy = Math.min(H - 1, Math.max(0, Math.round(m.y * H)));
    const pt = sensorToCanvas(sx, sy);
    const cx = pt[0] + UP / 2, cy = pt[1] + UP / 2;
    vctx.strokeStyle = "#00e5ff"; vctx.lineWidth = 1.5;
    vctx.beginPath();
    vctx.moveTo(cx - UP, cy); vctx.lineTo(cx + UP, cy);
    vctx.moveTo(cx, cy - UP); vctx.lineTo(cx, cy + UP);
    vctx.stroke();
    vctx.beginPath(); vctx.arc(cx, cy, UP * 0.9, 0, Math.PI * 2); vctx.stroke();
    if (frameData.px) {
      const label = fmt(frameData.px[sy * W + sx]);
      const tx = Math.min(view.width - 76, Math.max(2, cx + UP));
      const ty = Math.min(view.height - 16, Math.max(2, cy - UP));
      vctx.lineWidth = 3; vctx.strokeStyle = "rgba(0, 0, 0, 0.85)";
      vctx.strokeText(label, tx, ty);
      vctx.fillStyle = "#00e5ff"; vctx.fillText(label, tx, ty);
    }
  }
  vctx.restore();
}

function renderFrame(w, h, px) {
  frameData = { w, h, px };
  if (off.width !== w || off.height !== h) { off.width = w; off.height = h; }
  // Display canvas follows rotation: 90/270 swap the axes.
  const dw = (rot % 180) ? h * UP : w * UP;
  const dh = (rot % 180) ? w * UP : h * UP;
  if (view.width !== dw) view.width = dw;
  if (view.height !== dh) view.height = dh;
  const lut = PALETTES[$("palette").value] || PALETTES.ironbow;
  let lo, hi;
  if ($("rangemode").value === "fixed") {
    lo = cToCanon(parseFloat($("rmin").value) || 20);
    hi = cToCanon(parseFloat($("rmax").value) || 150);
  } else {
    // auto range from the frame itself (scan is cheap at this resolution)
    lo = px[0]; hi = px[0];
    for (let i = 1; i < px.length; i++) { if (px[i] < lo) lo = px[i]; if (px[i] > hi) hi = px[i]; }
    if (hi - lo < 4) hi = lo + 4; // avoid divide-by-tiny / banding on uniform frames
  }
  const img = octx.createImageData(w, h);
  for (let i = 0; i < px.length; i++) {
    let t = ((px[i] - lo) * 255) / (hi - lo);
    if (t < 0) t = 0; else if (t > 255) t = 255;
    const li = (t | 0) * 3, di = i * 4;
    img.data[di] = lut[li]; img.data[di + 1] = lut[li + 1]; img.data[di + 2] = lut[li + 2]; img.data[di + 3] = 255;
  }
  octx.putImageData(img, 0, 0);
  vctx.imageSmoothingEnabled = false; // honest nearest-neighbor upscale
  // Rotation via transform: keeps the blit hardware-fast and exactly aligned
  // with sensorToCanvas()/canvasToSensor() used for overlays and hit-testing.
  let a = UP, b = 0, c = 0, d = UP, e = 0, f = 0;
  if (rot === 90)       { a = 0; b = UP; c = -UP; d = 0; e = dw; }
  else if (rot === 180) { a = -UP; d = -UP; e = dw; f = dh; }
  else if (rot === 270) { b = -UP; c = UP; f = dh; }
  // Mirror = display-space flip composed onto the rotation transform:
  // negate the affected axis coefficient and fold the offset accordingly.
  if (mirror & 1) { a = -a; c = -c; e = dw - e; }
  if (mirror & 2) { b = -b; d = -d; f = dh - f; }
  vctx.setTransform(a, b, c, d, e, f);
  vctx.drawImage(off, 0, 0);
  vctx.setTransform(1, 0, 0, 1, 0, 0);
  drawOverlays();
}

// ---------- pointer interaction: hover temperature, markers, ROI drag ----------
const tooltip = $("tooltip");
let dragStart = null; // [mx,my] display-canvas coords
let dragging = false;

function evtToCanvas(e) {
  const r = view.getBoundingClientRect();
  return [(e.clientX - r.left) * (view.width / r.width), (e.clientY - r.top) * (view.height / r.height)];
}

function updatePendingRoi(mx, my) {
  const a = canvasToSensor(dragStart[0], dragStart[1]);
  const b = canvasToSensor(mx, my);
  if (!a || !b) return;
  const W = frameData.w, H = frameData.h;
  const x0 = Math.min(a[0], b[0]), x1 = Math.max(a[0], b[0]);
  const y0 = Math.min(a[1], b[1]), y1 = Math.max(a[1], b[1]);
  pendingRoi = { x: x0 / W, y: y0 / H, w: (x1 - x0 + 1) / W, h: (y1 - y0 + 1) / H };
}

// A finished drag fills the rule form's ROI fields — the numbers you'd otherwise
// guess. Works for both the New-rule form and an Edit in progress.
function finalizePendingRoi() {
  if (!pendingRoi) return;
  $("rf-roix").value = Math.round(pendingRoi.x * 100);
  $("rf-roiy").value = Math.round(pendingRoi.y * 100);
  $("rf-roiw").value = Math.max(1, Math.round(pendingRoi.w * 100));
  $("rf-roih").value = Math.max(1, Math.round(pendingRoi.h * 100));
  $("livehint").innerHTML = `ROI drawn: <b>${$("rf-roix").value},${$("rf-roiy").value} ${$("rf-roiw").value}×${$("rf-roih").value}%</b> — filled into the Rules form; finish and save there.`;
}

function toggleMarkerAt(mx, my) {
  const s = canvasToSensor(mx, my);
  if (!s) return;
  const W = frameData.w, H = frameData.h;
  const HIT = UP * 1.75; // generous click radius, display pixels
  for (let i = 0; i < markers.length; i++) {
    const msx = Math.round(markers[i].x * W), msy = Math.round(markers[i].y * H);
    const pt = sensorToCanvas(msx, msy);
    if (Math.hypot(pt[0] + UP / 2 - mx, pt[1] + UP / 2 - my) <= HIT) {
      markers.splice(i, 1); saveMarkers(); return;
    }
  }
  markers.push({ x: +(s[0] / W).toFixed(4), y: +(s[1] / H).toFixed(4) });
  if (markers.length > 64) markers.shift();
  saveMarkers();
}

function updateTooltip(e) {
  const pt = evtToCanvas(e);
  const s = frameData.px ? canvasToSensor(pt[0], pt[1]) : null;
  if (!s) { tooltip.style.display = "none"; return; }
  tooltip.innerHTML = `<b>${fmt(frameData.px[s[1] * frameData.w + s[0]])}</b> <span class="dim">sensor ${s[0]},${s[1]}</span>`;
  tooltip.style.display = "block";
  const pad = 14;
  const r = tooltip.getBoundingClientRect();
  let x = e.clientX + pad, y = e.clientY + pad;
  if (x + r.width > window.innerWidth - 4) x = e.clientX - r.width - pad;
  if (y + r.height > window.innerHeight - 4) y = e.clientY - r.height - pad;
  tooltip.style.left = x + "px"; tooltip.style.top = y + "px";
}

view.addEventListener("mousedown", (e) => {
  e.preventDefault();
  dragStart = evtToCanvas(e);
  dragging = false;
});
window.addEventListener("mousemove", (e) => {
  if (!dragStart) return;
  const pt = evtToCanvas(e);
  if (!dragging && Math.hypot(pt[0] - dragStart[0], pt[1] - dragStart[1]) > UP * 1.5) dragging = true;
  if (dragging) { updatePendingRoi(pt[0], pt[1]); tooltip.style.display = "none"; }
});
window.addEventListener("mouseup", (e) => {
  if (!dragStart) return;
  const pt = evtToCanvas(e);
  if (dragging) {
    updatePendingRoi(pt[0], pt[1]);
    finalizePendingRoi();
  } else {
    toggleMarkerAt(pt[0], pt[1]);
  }
  dragStart = null; dragging = false;
});
view.addEventListener("mouseleave", () => { tooltip.style.display = "none"; });
view.addEventListener("mousemove", updateTooltip);

$("rot").value = String(rot);
$("rot").onchange = () => {
  rot = parseInt($("rot").value, 10) % 360;
  localStorage.setItem("fw_rot", String(rot));
};
$("mirror").value = String(mirror);
$("mirror").onchange = () => {
  mirror = parseInt($("mirror").value, 10) & 3;
  localStorage.setItem("fw_mirror", String(mirror));
};
$("clr-markers").onclick = () => { markers = []; saveMarkers(); };

function onWsMessage(ev) {
  // binaryType="arraybuffer" means ev.data IS the ArrayBuffer (it has no
  // .buffer property — that's a TypedArray thing). Be robust anyway:
  // accept ArrayBuffer or Blob, ignore any stray text frame.
  if (typeof ev.data === "string") return;
  const handle = (buf) => {
    const dv = new DataView(buf);
    if (dv.getUint16(0, true) !== 0x4657) return; // magic "WF"
    const w = dv.getUint16(4, true), h = dv.getUint16(6, true);
    const idx = dv.getUint16(8, true);
    const maxR = dv.getUint16(14, true), minR = dv.getUint16(16, true), meanR = dv.getUint16(18, true);

    // circular-counter drop accounting (DESIGN.md §4.3): never compare directly
    if (prevIdx >= 0) { const diff = (idx - prevIdx) & 0xffff; if (diff > 1) drops += diff - 1; }
    prevIdx = idx;

    renderFrame(w, h, new Uint16Array(buf, 24, w * h));
    fpsCount++;
    const now = Date.now();
    if (now - lastFpsT >= 1000) { fpsShown = Math.round((fpsCount * 1000) / (now - lastFpsT)); fpsCount = 0; lastFpsT = now; }

    $("st-max").textContent = fmt(maxR);
    $("st-min").textContent = fmt(minR);
    $("st-mean").textContent = fmt(meanR);
    $("st-fps").textContent = fpsShown;
    $("st-drops").textContent = drops;
  };
  if (ev.data instanceof Blob) ev.data.arrayBuffer().then(handle);
  else handle(ev.data);
}

function connectWs() {
  const proto = location.protocol === "https:" ? "wss://" : "ws://";
  let url = proto + location.host + "/ws/live";
  const t = apiToken(); if (t) url += "?token=" + encodeURIComponent(t);
  const ws = new WebSocket(url);
  ws.binaryType = "arraybuffer";
  ws.onmessage = onWsMessage;
  ws.onclose = () => setTimeout(connectWs, 1500); // reconnect with backoff-ish delay
  ws.onerror = () => ws.close();
}

// ---------- rules (DESIGN.md §5) ----------
let editingId = null;
async function loadRules() {
  const rules = await api("GET", "/api/rules");
  rulesCache = rules; // keep the live-view ROI overlays in sync
  updateAlarmBanner();
  const ul = $("rulelist");
  ul.innerHTML = "";
  for (const r of rules) {
    const li = document.createElement("li");
    li.className = "rule";
    const stateCls = r.state === "alarm" ? " alarm" : "";
    li.innerHTML = `<span class="rname">${esc(r.name)} <em>(${esc(r.id)})</em></span>` +
      `<span class="rmeta">${r.metric} ${fmt(r.threshold_hi, 1)} / resolve ${fmt(r.threshold_lo, 1)} · dwell ${r.dwell_ms} ms${stateCls ? " · <b>ALARM</b>" : ""}</span>` +
      `<button data-act="edit">Edit</button><button data-act="test">Test</button><button data-act="del" class="danger">Delete</button>`;
    li.querySelector('[data-act="edit"]').onclick = () => editRule(r);
    li.querySelector('[data-act="test"]').onclick = async () => { await api("POST", `/api/rules/test?id=${encodeURIComponent(r.id)}`); showTab("events"); refreshEvents(); };
    li.querySelector('[data-act="del"]').onclick = async () => { if (confirm(`Delete rule "${r.name}"?`)) { await api("DELETE", `/api/rules?id=${encodeURIComponent(r.id)}`); loadRules(); } };
    ul.appendChild(li);
  }
}
function esc(s) { const d = document.createElement("div"); d.textContent = s; return d.innerHTML; }

function editRule(r) {
  editingId = r.id;
  $("rf-id").value = r.id;
  $("ruleform-title").textContent = "Edit rule: " + r.name;
  $("rf-name").value = r.name;
  $("rf-metric").value = r.metric;
  const roi = r.roi || { x: 0, y: 0, w: 1, h: 1 };
  $("rf-roix").value = Math.round(roi.x * 100); $("rf-roiy").value = Math.round(roi.y * 100);
  $("rf-roiw").value = Math.round(roi.w * 100); $("rf-roih").value = Math.round(roi.h * 100);
  $("rf-hi").value = canonToC(r.threshold_hi).toFixed(1);
  $("rf-lo").value = canonToC(r.threshold_lo).toFixed(1);
  $("rf-dwell").value = r.dwell_ms;
  $("rf-cool").value = Math.round(r.cooldown_ms / 1000);
  $("rf-resolve").checked = !!r.fire_on_resolve;
  const wh = r.webhook || {};
  $("rf-url").value = wh.url || "";
  $("rf-method").value = (wh.method || "POST").toUpperCase();
  $("rf-body").value = wh.body_template || "";
  $("rf-headers").value = (wh.headers || []).map((h) => `${h.name}: ${h.value}`).join("\n");
  $("rf-cancel").classList.remove("hidden");
}

$("ruleform").addEventListener("submit", async (e) => {
  e.preventDefault();
  const rule = {
    name: $("rf-name").value,
    metric: $("rf-metric").value,
    roi: { x: +$("rf-roix").value / 100, y: +$("rf-roiy").value / 100, w: +$("rf-roiw").value / 100, h: +$("rf-roih").value / 100 },
    threshold_hi: cToCanon(parseFloat($("rf-hi").value)),
    threshold_lo: cToCanon(parseFloat($("rf-lo").value)),
    dwell_ms: +$("rf-dwell").value,
    cooldown_ms: Math.round(+$("rf-cool").value * 1000),
    fire_on_resolve: $("rf-resolve").checked,
    webhook: {
      url: $("rf-url").value.trim(),
      method: $("rf-method").value,
      body_template: $("rf-body").value,
      headers: $("rf-headers").value.split("\n").map((l) => l.split(":")).filter((p) => p.length === 2 && p[0].trim())
        .map(([name, value]) => ({ name: name.trim(), value: value.trim() })),
    },
  };
  try {
    if (editingId) await api("PUT", `/api/rules?id=${encodeURIComponent(editingId)}`, rule);
    else {
      const id = $("rf-name").value.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-|-$/g, "").slice(0, 24) || "rule";
      await api("POST", "/api/rules", Object.assign({ id }, rule));
    }
    resetRuleForm();
    loadRules();
  } catch (err) { alert(err.message); }
});
function resetRuleForm() {
  editingId = null;
  $("ruleform").reset();
  $("rf-id").value = "";
  $("ruleform-title").textContent = "New rule";
  $("rf-cancel").classList.add("hidden");
}
$("rf-cancel").onclick = resetRuleForm;
$("rf-test").onclick = async () => {
  if (!editingId) return alert("Save the rule first, then use Test on its row.");
  await api("POST", `/api/rules/test?id=${encodeURIComponent(editingId)}`);
  showTab("events"); refreshEvents();
};

// ---------- config (DESIGN.md §8) ----------
async function loadConfig() {
  const c = await api("GET", "/api/config");
  // Tab title carries the device name: multiple FireWatch instances in
  // different tabs stay distinguishable.
  document.title = `FireWatch — ${c.system.hostname}`;
  $("cf-host").value = c.system.hostname;
  $("cf-fps").value = c.system.fps_target;
  $("cf-chk").value = c.system.check_interval_ms;
  $("cf-emis").value = c.system.emissivity;
  $("cf-off").value = c.system.offset_corr_c;
  $("cf-ledgpio").value = c.system.led_gpio;
  $("cf-ledlow").checked = !!c.system.led_active_low;
  $("cf-authen").checked = !!c.system.auth_enabled;
  const fl = c.filters || {};
  $("cf-ftemp").checked = !!fl.temporal_enable;
  $("cf-tstr").value = fl.temporal_strength != null ? fl.temporal_strength : 50;
  $("cf-ravg").checked = !!fl.rollavg_enable;
  $("cf-ravgn").value = fl.rollavg_frames != null ? fl.rollavg_frames : 4;
  $("cf-med").value = fl.median_enable ? (fl.median_kernel ? "5" : "3") : "off";
  // MLX90640 tuning: persisted on every build, but the fieldset is only shown
  // when that backend is actually running.
  $("cf-mlxpat").value = String(c.system.mlx_read_pattern != null ? c.system.mlx_read_pattern : -1);
  $("cf-mlx-dpc").checked = c.system.mlx_dpc_enabled !== false;
  $("cf-mlx-tr").value = c.system.mlx_tr_offset_c != null ? c.system.mlx_tr_offset_c : -8;
  try {
    const cam = await api("GET", "/api/cameras");
    $("mlx-tuning").classList.toggle("hidden", cam.name !== "mlx90640");
  } catch (_) { $("mlx-tuning").classList.add("hidden"); }
  $("wf-ssid").value = c.wifi.ssid || "";
  // A stored SSID with no stored password means the saved network IS open:
  // surface that as the checkbox state so Apply is a no-op away from it.
  $("wf-open").checked = !!c.wifi.ssid && !c.wifi.pass_set;
  $("wf-pass").disabled = $("wf-open").checked;
  const modeBtn = $("modebtn");
  modeBtn.textContent = c.wifi.ap_mode ? "Switch to STA (router) mode" : "Switch to AP (self-hosted) mode";
}

$("sysform").addEventListener("submit", async (e) => {
  e.preventDefault();
  const med = $("cf-med").value;
  const body = { system: {
    hostname: $("cf-host").value, fps_target: +$("cf-fps").value, check_interval_ms: +$("cf-chk").value,
    emissivity: +$("cf-emis").value, offset_corr_c: +$("cf-off").value,
    led_gpio: +$("cf-ledgpio").value, led_active_low: $("cf-ledlow").checked,
    auth_enabled: $("cf-authen").checked, token: $("cf-token").value,
    mlx_read_pattern: +$("cf-mlxpat").value,
    mlx_dpc_enabled: $("cf-mlx-dpc").checked,
    mlx_tr_offset_c: +$("cf-mlx-tr").value || 0,
  }, filters: {
    temporal_enable: $("cf-ftemp").checked,
    temporal_strength: Math.max(0, Math.min(65535, +$("cf-tstr").value || 0)),
    rollavg_enable: $("cf-ravg").checked,
    rollavg_frames: Math.max(1, Math.min(255, +$("cf-ravgn").value || 1)),
    median_enable: med !== "off",
    median_kernel: med === "5" ? 1 : 0,
  }};
  try { await api("PUT", "/api/config", body); $("sysmsg").textContent = "saved ✓"; setTimeout(() => ($("sysmsg").textContent = ""), 2500); }
  catch (err) { $("sysmsg").textContent = err.message; }
});

$("wf-open").addEventListener("change", () => {
  $("wf-pass").disabled = $("wf-open").checked;
});

$("wifiform").addEventListener("submit", async (e) => {
  e.preventDefault();
  const ssid = $("wf-ssid").value.trim();
  if (!ssid) return alert("Enter an SSID");
  const open = $("wf-open").checked;
  const pass = open ? "" : $("wf-pass").value;
  try {
    await api("PUT", "/api/config", { wifi: { ssid, pass, open } });
    $("wifimsg").textContent = "applying… (reverts automatically on failure)";
    setTimeout(refreshNet, 12000);
  } catch (err) { $("wifimsg").textContent = err.message; }
});

$("modebtn").onclick = async () => {
  try {
    const c = await api("GET", "/api/config");
    await api("PUT", "/api/config", { wifi: { ap_mode: !c.wifi.ap_mode } });
    setTimeout(refreshNet, 2000);
  } catch (err) { alert(err.message); }
};

// ---------- events log ----------
async function refreshEvents() {
  try {
    const evs = await api("GET", "/api/events?limit=64");
    const tb = $("eventtable").querySelector("tbody");
    tb.innerHTML = "";
    for (const e of evs) {
      const tr = document.createElement("tr");
      tr.innerHTML = `<td>${Math.round(e.ts_uptime_ms / 1000)} s</td><td>${esc(e.rule_id)}</td><td>${esc(e.event)}</td>` +
        `<td class="${e.ok ? "ok" : "bad"}">${e.ok ? "✓" : "✗"}</td><td>${esc(e.detail || "")}</td>`;
      tb.appendChild(tr);
    }
  } catch (_) {}
}
$("ev-refresh").onclick = refreshEvents;

// Rule state (NORMAL/ALARM) lives on the device; refresh just the overlay
// cache on a tick — no DOM churn while the user edits the rules form. The
// 3 s cadence keeps the global alarm banner near-live (mirrors the LED).
async function refreshRuleStates() {
  try { rulesCache = await api("GET", "/api/rules"); } catch (_) {}
  updateAlarmBanner();
}

// Global alarm banner (sticky header => visible on EVERY page): shown while
// ANY rule is in ALARM, same semantics as the device's LED doublet. Clicking
// it jumps to the events log.
function updateAlarmBanner() {
  const n = rulesCache.filter((r) => r.state === "alarm").length;
  const b = $("alarmbanner");
  b.classList.toggle("hidden", n === 0);
  b.textContent = n > 1 ? `⚠ ALARM ×${n}` : "⚠ ALARM";
}
$("alarmbanner").onclick = () => showTab("events");

// ---------- network badge / setup banner ----------
async function refreshNet() {
  try {
    const s = await api("GET", "/api/status");
    const st = (s.net && s.net.state) || "?";
    $("netstate").textContent = `State: ${st}${s.net.last_error ? " · last error: " + s.net.last_error : ""}`;
    const b = s.build || {};
    $("fwinfo").textContent = `Firmware v${s.fw_version} · ${b.commit || "?"}${b.tag ? " · tag " + b.tag : ""}${b.branch ? " · branch " + b.branch : ""} · built ${b.time || "?"}`;
    if (st !== "sta_ok") showTab("config"); // setup flow: surface the config page first
  } catch (_) {}
}

// ---------- boot ----------
$("rangemode").onchange = () => $("fixedrange").classList.toggle("hidden", $("rangemode").value !== "fixed");
(async function init() {
  await Promise.allSettled([loadRules(), loadConfig(), refreshEvents(), refreshNet()]);
  connectWs();
  setInterval(refreshNet, 15000);
  setInterval(refreshRuleStates, 3000); // alarm banner + ROI overlay freshness
})();
