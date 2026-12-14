#!/usr/bin/env python3
"""Live debug page for the HS2 ICBM daemon, served from the comma to a phone.

The daemon (run with `--live-state PATH`) rewrites PATH a few times a second with what it sees and why it
acts. GET / (the page) and GET /state (that file) are read-only.

The one write path is optional and off unless BOTH `--control FILE` and `--pin-file FILE` are given:
POST /control with {"pin", "paused"?, "features"?} writes a single numbered request to FILE. The server
checks the PIN and the feature names only; whether a request is allowed (off any time, on only with cruise
off or stopped) is decided by the daemon (RuntimeControl), which reports the result in /state. Five wrong
PINs lock the endpoint for 60 s. Nothing here sends CAN or touches the daemon process.

Run on the device (stdlib only, any python3):

  /usr/local/venv/bin/python /data/hs2_icbm_dash.py --state /dev/shm/hs2_icbm_state.json --port 8099 \
      [--control /dev/shm/hs2_icbm_control.json --pin-file /data/hs2_icbm_dash.pin]

Then on a phone on the same network (e.g. the phone's own hotspot): http://<device-ip>:8099/

Host test with a fake state file:

  python3 tools/device/hs2_icbm_dash.py --state /tmp/state.json --bind localhost
"""

from __future__ import annotations

import argparse
import hmac
import http.server
import json
import os
import socket
import threading
import time

STALE_S = 2.0
# Must match hs2_icbm_daemon.RUNTIME_FEATURES (a host test checks this).
CONTROL_FEATURES = ("leadPrebrake", "antiSurge", "vtsc", "mtsc", "sla", "alphaHint", "autoResume",
                    "savedRestore", "dynamicGap")
MAX_BODY = 4096
PIN_MAX_FAILS = 5
PIN_LOCK_S = 60.0

PAGE = r"""<!doctype html>
<html lang="en"><head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,viewport-fit=cover,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>ICBM live</title>
<style>
  :root { color-scheme: dark; --bg:#0b0d10; --card:#161a20; --line:#232a33; --mut:#8b95a3; --fg:#eef2f6;
          --ok:#3ecf8e; --warn:#f5b84a; --bad:#ff5d5d; --act:#5aa9ff; --gap:8px; }
  * { box-sizing:border-box; margin:0; }
  html, body { height:100%; overflow:hidden; overscroll-behavior:none; }
  body { background:var(--bg); color:var(--fg); font:15px/1.25 -apple-system,system-ui,sans-serif;
         display:flex; flex-direction:column; height:100dvh;
         padding:env(safe-area-inset-top) 10px max(8px, env(safe-area-inset-bottom)); }
  .num { font-variant-numeric:tabular-nums; }

  /* Top bar: connection state on the left, view switch on the right. Fixed height, never pushes layout. */
  header { flex:0 0 46px; display:flex; align-items:center; justify-content:space-between; gap:8px; }
  #conn { display:flex; align-items:center; gap:7px; font-weight:700; font-size:14px; white-space:nowrap; }
  #dot { width:11px; height:11px; border-radius:50%; background:var(--mut); }
  #conn.live #dot { background:var(--ok); } #conn.live { color:var(--ok); }
  #conn.down #dot { background:var(--bad); animation:blink 1s infinite; } #conn.down { color:var(--bad); }
  @keyframes blink { 50% { opacity:.25; } }
  .seg { display:flex; background:var(--card); border-radius:10px; padding:3px; }
  .seg button { appearance:none; border:0; background:none; color:var(--mut); font:600 14px -apple-system,system-ui;
                padding:7px 11px; border-radius:8px; }
  .seg button.on { background:#2a323d; color:var(--fg); }

  main { flex:1 1 auto; min-height:0; position:relative; }
  main.stale .view { opacity:.3; filter:grayscale(1); }
  .view { position:absolute; inset:0; display:none; gap:var(--gap); transition:opacity .2s; }
  .view.on { display:grid; }
  .card { background:var(--card); border-radius:14px; padding:10px; min-height:0; overflow:hidden; }
  .k { color:var(--mut); font-size:12px; text-transform:uppercase; letter-spacing:.05em; }
  .s { color:var(--mut); font-size:13px; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; max-width:100%; }
  .warn { color:var(--warn); } .bad { color:var(--bad); } .on-c { color:var(--ok); }

  /* DRIVE: one glance. Action strip, three big numbers, then lead / TTC / you. Rows share the height. */
  #drive { grid-template-rows:minmax(0,.9fr) minmax(0,1.25fr) minmax(0,1fr); }
  #now { border-left:6px solid var(--line); display:flex; flex-direction:column; justify-content:center; }
  #now.act { border-left-color:var(--act); }
  #nowmain { font-size:clamp(20px, 6.6vw, 32px); font-weight:800; line-height:1.1;
             display:-webkit-box; -webkit-line-clamp:2; -webkit-box-orient:vertical; overflow:hidden; }
  #nowsub { margin-top:6px; }
  .trio { display:grid; grid-template-columns:repeat(3,minmax(0,1fr)); gap:var(--gap); min-height:0; }
  .trio .card { display:flex; flex-direction:column; align-items:center; justify-content:center; text-align:center; }
  .big { font-size:clamp(34px, 12.5vw, 66px); font-weight:800; line-height:1; margin:6px 0 4px; }
  .mid { font-size:clamp(26px, 9vw, 48px); font-weight:800; line-height:1; margin:6px 0 4px; }

  /* SENSE: what the comma perceives. Bird's-eye road on top, three verdicts, then an accel gauge. */
  #sense { grid-template-rows:minmax(0,1fr) auto auto; }
  #road { padding:0; position:relative; }
  #road svg { position:absolute; inset:0; width:100%; height:100%; }
  .verd { font-size:clamp(17px, 5.4vw, 26px); font-weight:800; line-height:1.1; margin:4px 0 2px; white-space:nowrap; }
  #gauge { padding:8px 10px 10px; }
  #gbar { position:relative; height:22px; margin-top:6px; border-radius:6px;
          background:linear-gradient(90deg,#4a1d1d 0%,#2a2f37 60%,#1d3a2c 100%); }
  #gzero { position:absolute; left:60%; top:-3px; bottom:-3px; width:2px; background:var(--mut); }
  .gm { position:absolute; top:-4px; bottom:-4px; width:5px; margin-left:-2px; border-radius:3px; display:none; }
  #gm-model { background:var(--act); } #gm-truck { background:var(--fg); } #gm-pre { background:var(--warn); }
  #glegend { display:flex; justify-content:space-between; gap:6px; margin-top:7px; font-size:12px; color:var(--mut); }
  #glegend i { display:inline-block; width:9px; height:9px; border-radius:2px; margin-right:4px; vertical-align:-1px; }

  /* FEATURES: big pause, then one row per feature with a switch. The daemon's state is the truth. */
  #features { grid-template-rows:auto minmax(0,1fr) auto; }
  .pbtn { width:100%; appearance:none; border:2px solid #3a434f; background:var(--card); color:var(--fg);
          font:800 18px -apple-system,system-ui; padding:12px; border-radius:14px; }
  #now.quiet { border-color:var(--bad); background:#3a1717; } #now.quiet #nowmain { color:#ffd0d0; }
  .dcnote { color:var(--bad); font-weight:700; font-size:13px; text-align:center; }
  .pbtn.paused { background:#4a1d1d; border-color:var(--bad); color:#ffd0d0; }
  .pbtn:disabled { opacity:.6; }
  #ft-warn { color:var(--warn); font-weight:700; font-size:13px; text-align:center; min-height:0; }
  #ft-list { display:flex; flex-direction:column; justify-content:space-between; padding:4px 12px; }
  .fr { display:flex; align-items:center; justify-content:space-between; gap:10px; padding:3px 0;
        border-bottom:1px solid var(--line); flex:1; min-height:0; }
  .fr:last-child { border-bottom:0; }
  .fl { display:flex; flex-direction:column; min-width:0; }
  .fl b { font-size:15px; } .fd { color:var(--mut); font-size:12px; white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
  .fr.lock .fd { color:var(--warn); }
  .chg { color:var(--warn); font-size:11px; vertical-align:2px; }
  .sw { flex:0 0 auto; appearance:none; border:0; width:50px; height:30px; border-radius:15px; background:#3a434f;
        position:relative; padding:0; }
  .sw i { position:absolute; top:3px; left:3px; width:24px; height:24px; border-radius:50%; background:#cfd6de;
          transition:left .15s; }
  .sw.on { background:var(--ok); } .sw.on i { left:23px; background:#fff; }
  .sw:disabled { opacity:.35; }
  #ft-foot { padding:8px 12px; }
  @media (max-height:600px) { .fd { display:none; } .fl b { font-size:14px; } .sw { height:26px; } .sw i { width:20px; height:20px; } .sw.on i { left:27px; } }

  /* DETAIL: compact presses list on top, state grid below. Rows clip, never scroll. */
  #detail { grid-template-rows:minmax(0,1fr) auto; }
  #presses { display:flex; flex-direction:column; }
  #recent { flex:1; min-height:0; overflow:hidden; margin-top:6px; }
  .pr { display:grid; grid-template-columns:3.3em 2.9em 4.6em minmax(0,1fr); gap:6px; align-items:baseline;
        padding:6px 0; border-bottom:1px solid var(--line); font-size:14px; }
  .pr:last-child { border-bottom:0; }
  .pr b { font-weight:800; }
  .pr .why { overflow:hidden; display:-webkit-box; -webkit-line-clamp:2; -webkit-box-orient:vertical;
             overflow-wrap:anywhere; }
  .pr .why span { color:var(--mut); }
  #state { display:grid; grid-template-columns:auto minmax(0,1fr); column-gap:12px; row-gap:5px; font-size:14px; }
  #state .v { white-space:nowrap; overflow:hidden; text-overflow:ellipsis; }
  #foot { display:flex; justify-content:space-between; align-items:center; margin-top:8px; }
  #wake { appearance:none; background:none; border:1px solid var(--line); color:var(--mut); border-radius:8px;
          padding:4px 8px; font-size:12px; }
</style></head><body>
<header>
  <div id="conn"><span id="dot"></span><span id="conntxt">connecting…</span></div>
  <div class="seg" role="tablist">
    <button id="b-drive" onclick="show('drive')">Drive</button>
    <button id="b-sense" onclick="show('sense')">Sense</button>
    <button id="b-detail" onclick="show('detail')">Detail</button>
    <button id="b-features" onclick="show('features')" aria-label="Features">⚙︎</button>
  </div>
</header>
<main id="main" class="stale">
  <section class="view" id="drive">
    <div class="card" id="now"><div id="nowmain">waiting for data…</div><div class="s" id="nowsub"></div></div>
    <div class="trio">
      <div class="card"><div class="k">Speed</div><div class="big num" id="v">-</div><div class="s" id="vs"></div></div>
      <div class="card"><div class="k">Set</div><div class="big num" id="clu">-</div><div class="s" id="clus"></div></div>
      <div class="card"><div class="k">Wanted</div><div class="big num" id="tgt">-</div><div class="s" id="tgts"></div></div>
    </div>
    <div class="trio">
      <div class="card"><div class="k">Lead</div><div class="mid num" id="ld">-</div><div class="s" id="lds"></div></div>
      <div class="card"><div class="k">TTC</div><div class="mid num" id="ttc">-</div><div class="s" id="ttcs"></div></div>
      <div class="card"><div class="k">You</div><div class="mid" id="drv">-</div><div class="s" id="drvs"></div></div>
    </div>
  </section>
  <section class="view" id="sense">
    <div class="card" id="road"><svg id="svg" preserveAspectRatio="none"></svg></div>
    <div class="trio">
      <div class="card"><div class="k">Car ahead</div><div class="verd" id="sv-car">-</div><div class="s" id="sv-cars"></div></div>
      <div class="card"><div class="k">Curve</div><div class="verd" id="sv-crv">-</div><div class="s" id="sv-crvs"></div></div>
      <div class="card"><div class="k">Model wants</div><div class="verd" id="sv-acc">-</div><div class="s" id="sv-accs"></div></div>
    </div>
    <div class="card" id="gauge">
      <div class="k">Accel m/s² <span id="gnums" class="num" style="float:right;text-transform:none"></span></div>
      <div id="gbar"><div id="gzero"></div><div class="gm" id="gm-pre"></div><div class="gm" id="gm-truck"></div><div class="gm" id="gm-model"></div></div>
      <div id="glegend"><span>−3 brake</span><span><i style="background:var(--act)"></i>model</span>
        <span><i style="background:var(--fg)"></i>truck</span><span><i style="background:var(--warn)"></i>ICBM need</span><span>+2</span></div>
    </div>
  </section>
  <section class="view" id="features">
    <div><button class="pbtn" id="ft-pause">Pause ICBM</button><div id="ft-warn"></div></div>
    <div class="card" id="ft-list"></div>
    <div class="card" id="ft-foot"><div class="s" id="ft-msg">changes need the PIN once per phone</div>
      <div class="s" id="ft-off" style="display:none">Feature control is off on this device (no PIN file).</div></div>
  </section>
  <section class="view" id="detail">
    <div class="card" id="presses"><div class="k">Last presses</div><div id="recent"></div></div>
    <div class="card">
      <div id="state"></div>
      <div id="foot"><span class="s num" id="meta"></span><button id="wake" onclick="keepAwake()">keep screen on</button></div>
    </div>
  </section>
</main>
<script>
const $ = id => document.getElementById(id);
const BTN = {set_dec:"Set−", set_inc:"Set+", res:"Res", gap_toggle:"Gap"};
// Plain words for the daemon's rule names, for a glance from the driver's seat.
const SRC = {cruise:"your set speed", leadPrebrake:"slowing for lead", antiSurge:"lane-change cap",
             autoResume:"auto-resume", dynamicGap:"follow gap", sccMap:"map curve", sccVision:"vision curve",
             sla:"speed limit", alphaHint:"model hint"};
const src = x => SRC[x] || x || "";
const fmt = (x, d=0) => (x === null || x === undefined) ? "-" : Number(x).toFixed(d);
const esc = x => String(x ?? "").replace(/[&<>"]/g, c => ({"&":"&amp;","<":"&lt;",">":"&gt;",'"':"&quot;"}[c]));

function show(v) {
  for (const n of ["drive", "sense", "detail", "features"]) {
    $(n).classList.toggle("on", n === v); $("b-" + n).classList.toggle("on", n === v);
  }
  try { localStorage.setItem("icbm-view", v); } catch (e) {}
  view = v;
}
let view = "drive";
show((() => { try { return localStorage.getItem("icbm-view"); } catch (e) { return null; } })() || "drive");

function setConn(cls, txt) { $("conn").className = cls; $("conntxt").textContent = txt; $("main").classList.toggle("stale", cls !== "live"); }

function render(r) {
  const s = r.state, age = r.age_s;
  if (!s) { setConn("down", "no daemon data"); return; }
  if (age > r.stale_s) setConn("down", `stale ${age < 99 ? age.toFixed(0) + " s" : ""}`);
  else setConn("live", s.mode === "live-tx" ? "live" : s.mode);
  if (view === "sense") renderSense(s);
  if (view === "features") renderFeatures(s, r.control_ok);

  // DRIVE
  $("v").textContent = fmt(s.v_mph);
  $("vs").innerHTML = s.engaged ? '<span class="on-c">ACC on</span>' : (s.available ? "ACC ready" : "ACC off");
  $("clu").textContent = s.cluster_mph || "-";
  $("clus").textContent = s.saved_mph && s.saved_mph !== s.cluster_mph ? `yours ${s.saved_mph}` : "";
  $("tgt").textContent = s.target_mph || "-";
  $("tgt").className = "big num" + (s.target_mph && s.target_mph < s.saved_mph ? " warn" : "");
  $("tgts").textContent = src(s.source);

  if (s.lead) { $("ld").textContent = fmt(s.lead.d_m) + "m"; $("lds").textContent = `${fmt(s.lead.v_mph)} mph`; }
  else { $("ld").textContent = "-"; $("lds").textContent = "no lead"; }
  const ttc = s.decision && s.decision.ttc_s, hasTtc = ttc && ttc > 0 && ttc < 99;
  $("ttc").textContent = hasTtc ? fmt(ttc, 1) : "-";
  $("ttc").className = "mid num" + (hasTtc && ttc < 4 ? " bad" : hasTtc && ttc < 8 ? " warn" : "");
  const vr = s.decision && s.decision.v_rel_ms;
  $("ttcs").textContent = vr ? `closing ${fmt(vr * 2.237, 1)}` : "";

  const drv = [];
  if (s.blinker) drv.push(s.blinker === "L" ? "◀" : "▶");
  if (s.brake) drv.push("BRK"); if (s.gas) drv.push("GAS");
  $("drv").textContent = drv.length ? drv.join(" ") : "-";
  $("drv").className = "mid" + (s.brake || s.gas ? " warn" : s.blinker ? " on-c" : "");
  $("drvs").textContent = (s.driver_buttons || []).join(",") ||
                          (s.driver_yield_s > 0 ? `yield ${fmt(s.driver_yield_s, 1)}s` : "");

  const recent = s.recent || [], last = recent[0];
  if (last) {
    const ago = Math.max(0, s.t - last.t);
    $("now").className = "card" + (ago < 3 ? " act" : "");
    $("nowmain").textContent = `${BTN[last.button] || last.button} → ${last.target_mph} · ${src(last.source)}`;
    $("nowsub").textContent = `${ago.toFixed(1)} s ago · ${last.ok ? last.reason : "NOT SENT (" + last.info + ")"}`;
  } else {
    $("now").className = "card";
    $("nowmain").textContent = "no presses yet";
    $("nowsub").textContent = s.reason || "";
  }
  // Quiet states win over the last press: the driver must see at a glance that ICBM is sending nothing.
  const c = s.control;
  if (c && (c.dashcam || c.paused)) {
    $("now").className = "card quiet";
    $("nowmain").textContent = c.dashcam ? "DASHCAM MODE · ICBM off" : "ICBM PAUSED";
    $("nowsub").textContent = c.dashcam
      ? (c.dashcam_waiting ? "switch is back on · resumes with cruise off or stopped" : "“enable sunnypilot” is off")
      : "from the Features page";
  } else if (c && c.dashcam_waiting) {
    $("nowsub").textContent = "dashcam switch is off · ICBM stops with cruise off or stopped";
  }

  // DETAIL
  $("recent").innerHTML = recent.map(p =>
    `<div class="pr num"><span>${fmt(Math.max(0, s.t - p.t), 1)}s</span><b>${esc(BTN[p.button] || p.button)}</b>` +
    `<span>${esc(p.cluster_mph)}→${esc(p.target_mph)}</span>` +
    `<span class="why ${p.ok ? "" : "bad"}">${esc(src(p.source))} <span>${esc(p.ok ? p.reason : p.info)}</span></span></div>`
  ).join("") || '<div class="s" style="padding-top:6px">none yet</div>';

  const feats = Object.entries(s.features || {}).filter(([, v]) => v).map(([k]) => k).join(" ");
  const rows = [
    ["reason", s.reason],
    ["hold", s.hold_target_mph ? `${s.hold_target_mph} (${s.hold_source})` : "-"],
    ["pending", `−${s.pending_dec} / +${s.pending_inc}` + (s.ack_stalled ? " ACK STALLED" : "")],
    ["decision", s.decision ? `${s.decision.target_mph} ${s.decision.source} ${s.decision.reason || ""}` : "-"],
    ["set src", s.saved_src],
    ["gap", s.gap_bars ? `${s.gap_bars} bars → ${s.gap_desired || "-"}` : "-"],
    ["lat accel", fmt(s.lat_accel, 2)],
    ["features", feats],
  ];
  $("state").innerHTML = rows.map(([k, v]) => `<div class="k">${k}</div><div class="v num">${esc(v)}</div>`).join("");
  $("meta").textContent = `t=${fmt(s.t, 1)}s · tx=${s.tx_count} · read-only`;
}

// ---- SENSE ------------------------------------------------------------------------------------------
// Bird's-eye, openpilot model frame: x forward (m), y RIGHT (m) -- verified on run 11, t 4615: wheel -15.3 deg
// (a right turn) with the model path at +y. Forward uses a square-root scale so the near road
// gets room (like perspective); lateral is linear over ±W m. Ego sits at the bottom.
const X0 = -6, X1 = 100, W = 9;
function sense_xy(x, y, w, h) {
  const f = Math.sqrt(Math.max(0, x - X0) / (X1 - X0));
  return [w / 2 + (y / W) * (w / 2), h - f * h];
}
function pathY(path, x) {
  if (!path || path.length < 2) return 0;
  for (let i = 1; i < path.length; i++) if (path[i][0] >= x) {
    const [x0, y0] = path[i - 1], [x1, y1] = path[i];
    return y0 + (y1 - y0) * ((x - x0) / Math.max(1e-3, x1 - x0));
  }
  return path[path.length - 1][1];
}
function poly(pts, w, h) { return pts.map(([x, y]) => sense_xy(x, y, w, h).map(v => v.toFixed(1)).join(",")).join(" "); }
function carRect(x, y, w, h, attrs) {
  const [ax, ay] = sense_xy(x + 4.5, y + 0.95, w, h), [bx, by] = sense_xy(x, y - 0.95, w, h);
  return `<rect x="${Math.min(ax, bx)}" y="${ay}" width="${Math.abs(bx - ax)}" height="${Math.max(6, by - ay)}" rx="3" ${attrs}/>`;
}
function renderSense(s) {
  const svg = $("svg"), w = svg.clientWidth || 300, h = svg.clientHeight || 300, m = s.model;
  svg.setAttribute("viewBox", `0 0 ${w} ${h}`);
  let g = "";
  for (const d of [10, 25, 50, 100]) {                 // distance rings
    const [, yy] = sense_xy(d, 0, w, h);
    g += `<line x1="0" x2="${w}" y1="${yy}" y2="${yy}" stroke="#232a33"/><text x="6" y="${yy + 13}" fill="#5d6673" font-size="11">${d} m</text>`;
  }
  if (m) {
    if (m.edges && m.edges.length === 2 && m.edges[0].length > 1 && m.edges[1].length > 1)
      g += `<polygon points="${poly(m.edges[0], w, h)} ${poly([...m.edges[1]].reverse(), w, h)}" fill="#1b2027"/>`;
    for (const e of m.edges || []) if (e.length > 1)
      g += `<polyline points="${poly(e, w, h)}" fill="none" stroke="#c0392b" stroke-width="2" opacity=".7"/>`;
    for (const l of m.lanes || []) if (l.pts.length > 1)
      g += `<polyline points="${poly(l.pts, w, h)}" fill="none" stroke="#fff" stroke-width="3" opacity="${Math.max(.08, l.p).toFixed(2)}"/>`;
    if (m.path && m.path.length > 1)
      g += `<polyline points="${poly(m.path, w, h)}" fill="none" stroke="#5aa9ff" stroke-width="${(1.8 / W * w / 2).toFixed(1)}" stroke-linecap="round" opacity=".28"/>`;
    const cl = (m.leads || [])[0];                     // camera (model) lead: dashed outline
    if (cl && cl.p > 0.5 && cl.d_m < X1)
      g += carRect(cl.d_m, pathY(m.path, cl.d_m), w, h, 'fill="none" stroke="#5aa9ff" stroke-width="2" stroke-dasharray="4 3"');
  }
  if (s.lead && s.lead.d_m < X1) {                     // radar lead: solid, coloured by TTC
    const ttc = s.decision && s.decision.ttc_s, col = ttc > 0 && ttc < 4 ? "#ff5d5d" : ttc > 0 && ttc < 8 ? "#f5b84a" : "#3ecf8e";
    const ly = pathY(m && m.path, s.lead.d_m);
    g += carRect(s.lead.d_m, ly, w, h, `fill="${col}"`);
    const [tx, ty] = sense_xy(s.lead.d_m + 2, ly + 1.6, w, h);
    g += `<text x="${tx}" y="${ty}" fill="${col}" font-size="13" font-weight="700">${fmt(s.lead.d_m)} m · ${fmt(s.lead.v_mph)} mph</text>`;
  }
  g += carRect(-4.5, 0, w, h, 'fill="#eef2f6"');       // ego
  if (s.blinker) {
    const [bx, by] = sense_xy(-2, s.blinker === "L" ? -2.6 : 2.6, w, h);
    g += `<text x="${bx}" y="${by}" fill="#3ecf8e" font-size="22" text-anchor="middle">${s.blinker === "L" ? "◀" : "▶"}</text>`;
  }
  svg.innerHTML = g;

  // Car ahead: radar (what ICBM uses) vs camera (model)
  const cam = m && (m.leads || [])[0], camOn = cam && cam.p > 0.5;
  $("sv-car").textContent = s.lead ? `${fmt(s.lead.d_m)} m` : (camOn ? "camera only" : "clear");
  $("sv-car").className = "verd" + (s.lead ? " on-c" : "");
  $("sv-cars").textContent = `radar ${s.lead ? "✓" : "–"} · cam ${camOn ? "✓" : "–"}`;

  // Curve: the model's own plan over the next 6 s, plus BluePilot's curve-speed targets
  const cv = m ? m.curve_lat : null, a = Math.abs(cv || 0);
  const word = cv === null ? "-" : a < 0.5 ? "straight" : a < 1.5 ? "gentle" : a < 2.5 ? "curve" : "sharp";
  // curve_lat follows the model frame: negative = left, positive = right.
  $("sv-crv").textContent = (a >= 0.5 && cv < 0 ? "← " : "") + word + (a >= 0.5 && cv > 0 ? " →" : "");
  $("sv-crv").className = "verd" + (a >= 2.5 ? " bad" : a >= 1.5 ? " warn" : "");
  const c = s.curve || {};
  $("sv-crvs").textContent = c.vision_active && c.vision_mph ? `vision slows to ${fmt(c.vision_mph)}` :
                             c.map_active && c.map_mph ? `map slows to ${fmt(c.map_mph)}` :
                             `ahead ${fmt(a, 1)} m/s²`;

  // What the model wants (openpilot does not drive the pedals on TRON; the Ford ACC does)
  const da = m ? m.desired_accel : null;
  const wword = da === null ? "-" : da < -1.5 ? "BRAKE" : da < -0.5 ? "slow" : da > 0.3 ? "speed up" : "hold";
  $("sv-acc").textContent = wword;
  $("sv-acc").className = "verd" + (da !== null && da < -1.5 ? " bad" : da !== null && da < -0.5 ? " warn" : "");
  $("sv-accs").textContent = `${fmt(da, 1)} m/s²`;

  const pos = v => `${Math.min(100, Math.max(0, (v + 3) / 5 * 100))}%`;
  const put = (id, v) => { const el = $(id), on = v !== null && v !== undefined; el.style.display = on ? "block" : "none"; if (on) el.style.left = pos(v); };
  const need = s.prebrake && !s.prebrake.suppressed ? -s.prebrake.a_req : null;
  put("gm-model", da); put("gm-truck", s.a_ego); put("gm-pre", need);
  $("gnums").textContent = `model ${fmt(da, 2)} · truck ${fmt(s.a_ego, 2)}` + (need !== null ? ` · need ${fmt(need, 2)}` : "");
}

// ---- FEATURES -----------------------------------------------------------------------------------------
// The page only asks; the daemon decides (off any time, on only with cruise off or stopped) and reports
// back in /state. Toggles always show what the daemon is actually running, never what was asked.
const FEAT = [
  ["leadPrebrake", "Lead prebrake", "slow early for a closing car"],
  ["antiSurge", "Anti-surge", "cap the surge after a lane change"],
  ["vtsc", "Vision curves", "slow for curves the camera sees"],
  ["mtsc", "Map curves", "slow for curves on the map"],
  ["autoResume", "Auto-resume", "go again when the car ahead leaves"],
  ["savedRestore", "Saved restore", "Res climbs back after you brake"],
  ["dynamicGap", "Dynamic gap", "follow distance by speed and rain"],
  ["alphaHint", "Model hint", "1–2 mph early slowdowns"],
  ["sla", "Speed limit", "follow the speed-limit target"],
];
let sending = null, lastFtHtml = "";
function renderFeatures(s, controlOk) {
  const c = s.control;
  const en = !!(c && c.enabled && controlOk);
  for (const id of ["ft-pause", "ft-list", "ft-msg"]) $(id).style.display = en ? "" : "none";
  $("ft-off").style.display = en ? "none" : "block";
  if (!en) return;
  const moving = (s.v_mph || 0) > 1;
  $("ft-warn").innerHTML = c.dashcam ? '<span class="dcnote">Dashcam mode: ICBM is off (comma Settings → Toggles)</span>'
    : moving ? "Moving: passenger only" : "";
  const pb = $("ft-pause");
  pb.className = "pbtn" + (c.paused ? " paused" : "");
  pb.textContent = c.paused ? "ICBM PAUSED · tap to resume" : "Pause ICBM";
  pb.disabled = c.paused && !c.can_enable;
  pb.onclick = () => sendControl({paused: !c.paused}, c.paused ? "resume" : "pause");
  const html = FEAT.map(([k, label, desc]) => {
    const f = c.features[k]; if (!f) return "";
    const lockOn = !f.on && (!c.can_enable || !f.available);
    const why = !f.available && !f.on ? "needs restart" : lockOn ? "cruise off to turn on" : "";
    return `<div class="fr${lockOn ? " lock" : ""}"><div class="fl"><b>${label}${f.on !== f.boot ?
      ' <span class="chg" title="changed from boot">●</span>' : ""}</b><span class="fd">${why || desc}</span></div>` +
      `<button class="sw${f.on ? " on" : ""}" role="switch" aria-checked="${f.on}" aria-label="${label}" ` +
      `${lockOn ? "disabled" : ""} onclick="toggleFeat('${k}', ${!f.on})"><i></i></button></div>`;
  }).join("");
  // Rebuild only on change: replacing buttons 4x/s would swallow taps that span a rebuild.
  if (html !== lastFtHtml) { $("ft-list").innerHTML = html; lastFtHtml = html; }
  let msg = "changes ask for the PIN once per phone";
  if (sending && (!c.last || c.last.seq < sending.seq)) msg = `sending ${sending.label}…`;
  else if (c.last) {
    const ok = c.last.accepted.map(x => "✓ " + x).join("  ");
    const no = c.last.rejected.map(r => `✗ ${r.name}: ${r.why}`).join("  ");
    msg = [ok, no].filter(Boolean).join("  ");
    if (sending && c.last.seq >= sending.seq) sending = null;
  }
  $("ft-msg").textContent = msg;
  $("ft-msg").className = "s" + (c.last && c.last.rejected.length && !sending ? " bad" : "");
}
function toggleFeat(k, on) { sendControl({features: {[k]: on}}, `${k} ${on ? "on" : "off"}`); }
async function sendControl(body, label) {
  let pin = null;
  try { pin = localStorage.getItem("icbm-pin"); } catch (e) {}
  if (!pin) { pin = prompt("PIN for feature control"); if (!pin) return; }
  try {
    const r = await fetch("/control", {method: "POST", headers: {"Content-Type": "application/json"},
                                       body: JSON.stringify({...body, pin})});
    const out = await r.json().catch(() => ({}));
    if (r.status === 202) {
      try { localStorage.setItem("icbm-pin", pin); } catch (e) {}
      sending = {seq: out.seq, label};
      $("ft-msg").textContent = `sending ${label}…`; $("ft-msg").className = "s";
    } else {
      if (r.status === 403 && out.error === "wrong PIN") { try { localStorage.removeItem("icbm-pin"); } catch (e) {} }
      $("ft-msg").textContent = `✗ ${out.error || r.status}`; $("ft-msg").className = "s bad";
    }
  } catch (e) { $("ft-msg").textContent = "✗ no connection"; $("ft-msg").className = "s bad"; }
}

async function poll() {
  try {
    const ctl = new AbortController(), to = setTimeout(() => ctl.abort(), 1500);
    const r = await fetch("/state", {cache: "no-store", signal: ctl.signal});
    clearTimeout(to);
    render(await r.json());
  } catch (e) {
        setConn("down", "offline");
  }
  setTimeout(poll, 250);
}
async function keepAwake() {
  try { await navigator.wakeLock.request("screen"); $("wake").textContent = "screen stays on"; }
  catch (e) { $("wake").textContent = "not supported"; }
}
poll();
</script></body></html>
"""


def read_state(path: str) -> dict:
    """Return {"state": dict|None, "age_s": float, "stale_s": float}; never raises."""
    try:
        st = os.stat(path)
        with open(path, encoding="utf-8") as fp:
            state = json.load(fp)
        age = max(0.0, time.time() - st.st_mtime)
    except (OSError, ValueError):
        state, age = None, 1e9
    return {"state": state, "age_s": round(age, 2), "stale_s": STALE_S}


class ControlGate:
    """PIN check, lockout and request writing for POST /control. The daemon decides what is allowed."""

    def __init__(self, control_path: str, pin_path: str):
        self.control_path = control_path
        self.pin_path = pin_path
        self.fails = 0
        self.locked_until = 0.0
        self.seq = 0
        self.lock = threading.Lock()

    def _pin(self) -> str | None:
        try:
            with open(self.pin_path, encoding="utf-8") as fp:
                pin = fp.read().strip()
            return pin or None
        except OSError:
            return None

    def handle(self, body: bytes) -> tuple[int, dict]:
        with self.lock:
            now = time.monotonic()
            if now < self.locked_until:
                return 429, {"error": f"locked for {self.locked_until - now:.0f} s after wrong PINs"}
            pin = self._pin()
            if pin is None:
                return 403, {"error": "control is off on this device (no PIN file)"}
            try:
                req = json.loads(body.decode("utf-8"))
                assert isinstance(req, dict)
            except Exception:  # noqa: BLE001
                return 400, {"error": "bad JSON"}
            if not hmac.compare_digest(str(req.get("pin", "")).encode(), pin.encode()):
                self.fails += 1
                if self.fails >= PIN_MAX_FAILS:
                    self.fails = 0
                    self.locked_until = now + PIN_LOCK_S
                return 403, {"error": "wrong PIN"}
            self.fails = 0
            out: dict = {}
            if "paused" in req:
                if not isinstance(req["paused"], bool):
                    return 400, {"error": "paused must be true or false"}
                out["paused"] = req["paused"]
            feats = req.get("features", {})
            if not isinstance(feats, dict) or any(k not in CONTROL_FEATURES or not isinstance(v, bool)
                                                  for k, v in feats.items()):
                return 400, {"error": "unknown feature or non-boolean value"}
            if feats:
                out["features"] = feats
            if not out:
                return 400, {"error": "nothing to change"}
            self.seq = max(self.seq + 1, int(time.time() * 1000))
            out["seq"] = self.seq
            tmp = f"{self.control_path}.tmp"
            try:
                with open(tmp, "w", encoding="utf-8") as fp:
                    json.dump(out, fp)
                os.replace(tmp, self.control_path)
            except OSError as exc:
                return 500, {"error": f"could not write request: {exc.strerror}"}
            return 202, {"seq": self.seq}


def make_handler(state_path: str, gate: ControlGate | None = None):
    class Handler(http.server.BaseHTTPRequestHandler):
        server_version = "icbm-dash"

        def _send(self, code: int, body: bytes, ctype: str) -> None:
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self) -> None:  # noqa: N802
            path = self.path.split("?", 1)[0]
            if path in ("/", "/index.html"):
                self._send(200, PAGE.encode(), "text/html; charset=utf-8")
            elif path == "/state":
                r = read_state(state_path)
                r["control_ok"] = gate is not None and gate._pin() is not None
                self._send(200, json.dumps(r).encode(), "application/json")
            else:
                self._send(404, b"not found\n", "text/plain")

        def _refuse(self) -> None:
            self._send(405, b"read-only\n", "text/plain")

        def do_POST(self) -> None:  # noqa: N802
            if gate is None or self.path.split("?", 1)[0] != "/control":
                self._refuse()
                return
            n = int(self.headers.get("Content-Length") or 0)
            if n <= 0 or n > MAX_BODY:
                self._send(413 if n > MAX_BODY else 400, b'{"error":"bad body size"}', "application/json")
                return
            code, out = gate.handle(self.rfile.read(n))
            self._send(code, json.dumps(out).encode(), "application/json")

        do_PUT = do_DELETE = do_PATCH = _refuse  # noqa: N815

        def log_message(self, *_a) -> None:  # quiet: 4 requests/s would flood the log
            pass

    return Handler


class DualStackServer(http.server.ThreadingHTTPServer):
    """Listens on IPv6 and IPv4 at once when bound to "::", so a client that reaches the comma over either works.
    (Not the cause of the 2026-12-13 Mac timeouts: the `.local` name had no IPv6 address; those were
    intermittent name lookups.)"""
    daemon_threads = True

    def server_bind(self) -> None:
        if self.address_family == socket.AF_INET6:
            self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        super().server_bind()


def make_server(bind: str, port: int, handler) -> http.server.ThreadingHTTPServer:
    cls = type("Srv", (DualStackServer,), {"address_family": socket.AF_INET6 if ":" in bind else socket.AF_INET})
    return cls((bind, port), handler)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--state", default="/dev/shm/hs2_icbm_state.json", help="daemon --live-state file")
    p.add_argument("--bind", default="::", help="address to listen on (default: all, IPv6 and IPv4)")
    p.add_argument("--port", type=int, default=8099)
    p.add_argument("--control", default=None, help="request file the daemon reads (--control); off when unset")
    p.add_argument("--pin-file", default=None, help="file holding the PIN for POST /control")
    a = p.parse_args()
    gate = ControlGate(a.control, a.pin_file) if a.control and a.pin_file else None
    srv = make_server(a.bind, a.port, make_handler(a.state, gate))
    mode = f"control via {a.control}" if gate else "read-only"
    print(f"[icbm-dash] serving {a.state} on http://{a.bind}:{a.port}/ ({mode})", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
