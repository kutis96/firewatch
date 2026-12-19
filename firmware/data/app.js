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
function apiToken() { return localStorage.getItem("fw_token") || ""; }
async function api(method, path, body) {
  const opt = { method, headers: {} };
  if (body !== undefined) { opt.headers["Content-Type"] = "application/json"; opt.body = JSON.stringify(body); }
  const t = apiToken();
  if (t) opt.headers["Authorization"] = "Bearer " + t;
  const r = await fetch(path, opt);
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

// ROI outlines live on the display canvas, after the nearest-neighbor blit:
// crisp 1-2 px lines regardless of sensor resolution. Dashed white = normal,
// solid red = rule is in ALARM. Full-frame ROIs are skipped (they would just
// trace the canvas edge).
function drawRoiOverlays() {
  if (!rulesCache.length) return;
  const W = view.width, H = view.height;
  vctx.save();
  for (const r of rulesCache) {
    const roi = r.roi || { x: 0, y: 0, w: 1, h: 1 };
    if (roi.x <= 0 && roi.y <= 0 && roi.w >= 1 && roi.h >= 1) continue;
    const alarm = r.state === "alarm";
    vctx.strokeStyle = alarm ? "#ff2222" : "rgba(255, 255, 255, 0.85)";
    vctx.lineWidth = alarm ? 2 : 1;
    vctx.setLineDash(alarm ? [] : [4, 3]);
    vctx.strokeRect(roi.x * W + 0.5, roi.y * H + 0.5, roi.w * W - 1, roi.h * H - 1);
  }
  vctx.restore();
}

function renderFrame(w, h, px) {
  if (off.width !== w || off.height !== h) { off.width = w; off.height = h; }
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
  vctx.drawImage(off, 0, 0, view.width, view.height);
  drawRoiOverlays();
}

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
  $("wf-ssid").value = c.wifi.ssid || "";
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

$("wifiform").addEventListener("submit", async (e) => {
  e.preventDefault();
  const ssid = $("wf-ssid").value.trim();
  if (!ssid) return alert("Enter an SSID");
  try {
    await api("PUT", "/api/config", { wifi: { ssid, pass: $("wf-pass").value } });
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
// cache on a slow tick — no DOM churn while the user edits the rules form.
async function refreshRuleStates() {
  try { rulesCache = await api("GET", "/api/rules"); } catch (_) {}
}

// ---------- network badge / setup banner ----------
async function refreshNet() {
  try {
    const s = await api("GET", "/api/status");
    const st = (s.net && s.net.state) || "?";
    $("netstate").textContent = `State: ${st}${s.net.last_error ? " · last error: " + s.net.last_error : ""}`;
    if (st !== "sta_ok") showTab("config"); // setup flow: surface the config page first
  } catch (_) {}
}

// ---------- boot ----------
$("rangemode").onchange = () => $("fixedrange").classList.toggle("hidden", $("rangemode").value !== "fixed");
(async function init() {
  await Promise.allSettled([loadRules(), loadConfig(), refreshEvents(), refreshNet()]);
  connectWs();
  setInterval(() => { refreshNet(); refreshRuleStates(); }, 15000);
})();
